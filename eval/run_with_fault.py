# Sends the simulated robot on an inspection, with something bad on the way if asked for

# Writes staged.json into the folder of the recording with what was done and when
# Faults: push, wall_in, crowd, load. Exits 1 if there was no run, or the fault did not work

# Usage from the repo root, with the workspace sourced and everything running (see run_faults.sh):
#   python3 eval/run_with_fault.py eval/runs/faults/push_1 --fault push --shelves shelf_B4

import argparse
import json
import math
import multiprocessing
import pathlib
import subprocess
import time

from action_msgs.msg import GoalStatus
from inspector_interfaces.action import InspectShelves
from inspector_recorder.room import HALF_BODY_M
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from run_deliveries import gz, WORLD

ROBOT = 'turtlebot3_waffle'
# The robot is on its way once it drove straight on for this long at this speed (s, m/s, rad/s)
STRAIGHT_S = 3.0
STRAIGHT_M_S = 0.15
STRAIGHT_RAD_S = 0.15
PATIENCE_S = 300.0
# Something puts the robot back by this much and turns it, which its wheels do not notice (m, rad)
PUSH_M = 1.0
PUSH_RAD = math.radians(30)
HALF_LENGTH_M, HALF_WIDTH_M = HALF_BODY_M
WALL_M = 0.05
# Higher than the laser
HEIGHT_M = 0.5
# How long Gazebo takes to add something, in which the robot drives on (s)
ADDING_S = 1.0
# How long it may take at most (s)
ADDING_TIMEOUT_S = 30.0
# Room on each side of a robot that is walled in, so that it can neither turn nor get out (m)
WALLED_IN_M = 0.12
# Room between the robot and a crate that it drives along (m), and the length of the crate
CROWDED_M = 0.015
CROWD_LENGTH_M = 1.0
LOAD_S = 20.0
REPLY_TIMEOUT_S = 30.0
# A robot is called off after this long, or after a fault, as it often cannot get on then
RUN_TIMEOUT_S = 900.0
AFTER_FAULT_S = 90.0
# The recording goes on for 3 s after the run
TAIL_S = 5.0


# robot (x, y, yaw) and a place as seen from it, ahead and to the left -> x, y in the world
def seen_from(robot: tuple, ahead: float, left: float) -> tuple:
    x, y, yaw = robot
    return (x + math.cos(yaw) * ahead - math.sin(yaw) * left,
            y + math.sin(yaw) * ahead + math.cos(yaw) * left)


# boxes (centre ahead, centre to the left, length, width) -> model of them for Gazebo
def boxes_sdf(name: str, boxes: list) -> str:
    parts = ''
    for i, (ahead, left, length, width) in enumerate(boxes):
        shape = f'<geometry><box><size>{length} {width} {HEIGHT_M}</size></box></geometry>'
        parts += (f"<collision name='c{i}'><pose>{ahead} {left} 0 0 0 0</pose>{shape}</collision>"
                  f"<visual name='v{i}'><pose>{ahead} {left} 0 0 0 0</pose>{shape}</visual>")
    return (f"<sdf version='1.9'><model name='{name}'><static>true</static>"
            f"<link name='link'>{parts}</link></model></sdf>")


# room on every side of the robot (m) -> four walls around it
def walls(room: float) -> list:
    ahead, side = HALF_LENGTH_M + room + WALL_M / 2, HALF_WIDTH_M + room + WALL_M / 2
    return [(ahead, 0, WALL_M, 2 * side + WALL_M), (-ahead, 0, WALL_M, 2 * side + WALL_M),
            (0, side, 2 * ahead + WALL_M, WALL_M), (0, -side, 2 * ahead + WALL_M, WALL_M)]


class Robot:

    def __init__(self):
        self.node = rclpy.create_node('run_with_fault')
        self.client = ActionClient(self.node, InspectShelves, '/inspect_shelves')
        self.node.create_subscription(Odometry, '/ground_truth', self._on_odometry, 10)
        self.place = None
        self.speed_m_s = 0.0
        self._straight_since = None
        self._now = 0.0

    def _on_odometry(self, message):
        place, turn = message.pose.pose.position, message.pose.pose.orientation
        yaw = math.atan2(2 * (turn.w * turn.z + turn.x * turn.y),
                         1 - 2 * (turn.y * turn.y + turn.z * turn.z))
        self.place = (place.x, place.y, yaw)
        self.speed_m_s = message.twist.twist.linear.x
        self._now = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        turning = abs(message.twist.twist.angular.z) > STRAIGHT_RAD_S
        if self.speed_m_s < STRAIGHT_M_S or turning:
            self._straight_since = None
        elif self._straight_since is None:
            self._straight_since = self._now

    # returns once the robot has driven straight on for a while, raises RuntimeError if it does not
    def wait_until_on_its_way(self):
        deadline = time.monotonic() + PATIENCE_S
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.5)
            if self._straight_since is not None and self._now - self._straight_since >= STRAIGHT_S:
                return
        raise RuntimeError('the robot did not drive straight on')

    # future -> its result, raises RuntimeError if there is none in time
    def wait(self, future, timeout_s: float):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout_s)
        if not future.done():
            raise RuntimeError('the robot did not answer')
        return future.result()

    # shelves, all of them if empty -> goal that the robot is on
    def start(self, shelves: list):
        if not self.client.wait_for_server(REPLY_TIMEOUT_S):
            raise RuntimeError('no /inspect_shelves server, is inspection.launch.py running?')
        goal = self.wait(self.client.send_goal_async(
            InspectShelves.Goal(shelves=shelves, laps=1)), REPLY_TIMEOUT_S)
        if not goal.accepted:
            raise RuntimeError('the robot did not take the run')
        return goal

    # goal -> how it ended, called off if it takes too long
    def finish(self, goal, timeout_s: float) -> int:
        result = goal.get_result_async()
        try:
            return self.wait(result, timeout_s).status
        except RuntimeError:
            self.wait(goal.cancel_goal_async(), REPLY_TIMEOUT_S)
            return self.wait(result, REPLY_TIMEOUT_S).status


# name and boxes -> in the world around the place where the robot will be once they are there
# Raises RuntimeError if Gazebo does not take them
def add_boxes(robot: Robot, name: str, boxes: list):
    x, y = seen_from(robot.place, robot.speed_m_s * ADDING_S, 0)
    deadline = time.monotonic() + ADDING_TIMEOUT_S
    try:
        subprocess.run(
            ['ros2', 'run', 'ros_gz_sim', 'create', '-world', WORLD,
             '-string', boxes_sdf(name, boxes), '-x', str(x), '-y', str(y),
             '-z', str(HEIGHT_M / 2), '-Y', str(robot.place[2])],
            capture_output=True, text=True, timeout=ADDING_TIMEOUT_S, check=True)
    except subprocess.TimeoutExpired as e:
        raise RuntimeError(f'Gazebo did not add the {name} in {ADDING_TIMEOUT_S} s') from e
    except subprocess.CalledProcessError as e:
        raise RuntimeError(f'Gazebo did not add the {name}: {e.stderr}') from e
    # The command also succeeds when Gazebo then drops the model
    while f'- {name}\n' not in gz('model', '--list') + '\n':
        if time.monotonic() > deadline:
            raise RuntimeError(f'Gazebo dropped the {name}')
        time.sleep(0.5)


# Raises RuntimeError if Gazebo does not move the robot
def push(robot: Robot):
    x, y = seen_from(robot.place, -PUSH_M, 0)
    yaw = robot.place[2] + PUSH_RAD
    pose = (f'name: "{ROBOT}", position: {{x: {x}, y: {y}, z: 0.01}}, '
            f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    reply = gz('service', '-s', f'/world/{WORLD}/set_pose', '--reqtype', 'gz.msgs.Pose',
               '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', pose)
    if 'true' not in reply:
        raise RuntimeError('Gazebo did not move the robot')


def wall_in(robot: Robot):
    add_boxes(robot, 'walls', walls(WALLED_IN_M))


def crowd(robot: Robot):
    left = HALF_WIDTH_M + CROWDED_M + WALL_M / 2
    add_boxes(robot, 'crate', [(0, left, CROWD_LENGTH_M, WALL_M)])


def _keep_busy(seconds: float):
    until = time.monotonic() + seconds
    while time.monotonic() < until:
        pass


# Twice as many programs as cores, all of them busy
def load(_: Robot):
    programs = [multiprocessing.Process(target=_keep_busy, args=(LOAD_S,))
                for _ in range(2 * multiprocessing.cpu_count())]
    for program in programs:
        program.start()
    for program in programs:
        program.join()


FAULTS = {'push': push, 'wall_in': wall_in, 'crowd': crowd, 'load': load}


def main():
    parser = argparse.ArgumentParser(description='Send the simulated robot on an inspection')
    parser.add_argument('folder', type=pathlib.Path)
    parser.add_argument('--fault', choices=FAULTS)
    parser.add_argument('--shelves', nargs='*', default=[])
    args = parser.parse_args()
    # Ctrl+C then ends this script at once, and run_faults.sh stops the robot
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        robot = Robot()
        goal = robot.start(args.shelves)
        if args.fault:
            robot.wait_until_on_its_way()
            # In the time of the recording, which is that of the computer
            staged = {'fault': args.fault, 'unix_s': time.time()}
            FAULTS[args.fault](robot)
            (args.folder / 'staged.json').write_text(json.dumps(staged) + '\n')
        status = robot.finish(goal, AFTER_FAULT_S if args.fault else RUN_TIMEOUT_S)
        time.sleep(TAIL_S)
    except RuntimeError as error:
        raise SystemExit(f'{args.fault or "run"}: {error}') from error
    finally:
        rclpy.shutdown()
    print('the run succeeded' if status == GoalStatus.STATUS_SUCCEEDED else 'the run failed')


if __name__ == '__main__':
    main()
