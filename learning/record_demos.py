# Sends the robot to random places and records what it senses next to what Nav2 commands

# Needs navigation.launch.py running, and writes learning/demos/<run-id>.npz
# With controller:=policy the network drives, and the record shows what Nav2 would have done there

# Usage from the repo root:
#   python3 learning/record_demos.py --run-id demo_01 --drives 30 --seed 1

import argparse
import math
import random
import signal
import time

from action_msgs.msg import GoalStatus
import cv2
from demo_files import CONFIG_DIR, DEMOS_DIR, FIELDS, MAP_FILE, POLICY_CONFIG, run_name
from geometry_msgs.msg import PoseStamped, Twist
from inspector_learning.nav_inputs import NavInputs
from nav2_msgs.action import NavigateToPose
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
import yaml

RATE_HZ = 10.0
# The controller sends 20 commands a second, so an older one belongs to an earlier moment (s)
MAX_COMMAND_AGE_S = 0.15
# Share of the goals that are inspection waypoints, the rest are anywhere with enough room
WAYPOINT_SHARE = 0.6
# Room around a goal, enough for the 0.22 m robot to turn beside a shelf (m)
CLEARANCE_M = 0.35
# Longest drive before it is cancelled, and longest wait for any other answer (wall time)
DRIVE_TIMEOUT_S = 240.0
REPLY_TIMEOUT_S = 5.0
CANCEL_TIMEOUT_S = 20.0
WAIT_STEP_S = 0.5
# Times a goal is sent before giving up on an answer
SENDS = 3


# map yaml -> x, y of every free cell the robot can stand on and get to from the map's origin (m)
# Raises FileNotFoundError if the map image is missing
def free_places(map_file, clearance_m: float) -> np.ndarray:
    info = yaml.safe_load(map_file.read_text())
    image = cv2.imread(str(map_file.parent / info['image']), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise FileNotFoundError(f"no map image {info['image']}")
    free = (image >= 255 * (1 - info['free_thresh'])).astype(np.uint8)
    room = cv2.distanceTransform(free, cv2.DIST_L2, 5) * info['resolution'] >= clearance_m
    _, areas = cv2.connectedComponents(room.astype(np.uint8))
    x0, y0 = info['origin'][:2]
    height = image.shape[0]
    start = areas[height - 1 - int(-y0 / info['resolution']), int(-x0 / info['resolution'])]
    if start == 0:
        raise ValueError('the start of the robot is not free in the map')
    rows, cols = np.nonzero(areas == start)
    return np.stack([x0 + (cols + 0.5) * info['resolution'],
                     y0 + (height - rows - 0.5) * info['resolution']], axis=1)


# -> count goals as (x, y, yaw) in the map, the same ones for the same seed
def draw_goals(count: int, seed: int) -> list:
    rng = random.Random(seed)
    waypoints = yaml.safe_load((CONFIG_DIR / 'inspection_waypoints.yaml').read_text())['waypoints']
    places = free_places(MAP_FILE, CLEARANCE_M)
    goals = []
    side = 'wall'
    for _ in range(count):
        if rng.random() < WAYPOINT_SHARE:
            # The other side than last time, because the narrow gaps in between are the hard part
            side = 'wall' if side == 'aisle' else 'aisle'
            w = rng.choice([w for w in waypoints if w['side'] == side])
            goals.append((w['x'], w['y'], w['yaw']))
        else:
            x, y = places[rng.randrange(len(places))]
            goals.append((float(x), float(y), rng.uniform(-math.pi, math.pi)))
    return goals


class DemoRecorder(Node):

    def __init__(self):
        super().__init__('demo_recorder', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        # What the network would refuse to drive on is not recorded either
        settings = yaml.safe_load(POLICY_CONFIG.read_text())['policy_node']['ros__parameters']
        self._inputs = NavInputs(self, settings['max_input_age_s'])
        self._command = None
        self._drive = 0
        self.rows = {name: [] for name in FIELDS}
        self.create_subscription(Twist, '/cmd_vel_nav', self._on_command, 10)
        self.create_timer(1.0 / RATE_HZ, self._record)
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        if not self._client.wait_for_server(timeout_sec=20.0):
            raise RuntimeError('no navigate_to_pose server, is navigation.launch.py running?')

    def _on_command(self, msg: Twist):
        self._command = (self.get_clock().now(), (msg.linear.x, msg.angular.z))

    def _record(self):
        if not self._inputs.following or self._command is None:
            return
        now = self.get_clock().now()
        stamp, command = self._command
        if (now - stamp).nanoseconds * 1e-9 > MAX_COMMAND_AGE_S:
            return
        try:
            inputs = self._inputs.read()
        except ValueError as e:
            inputs = str(e)
        if isinstance(inputs, str):
            self.get_logger().warn(f'Not recording: {inputs}', throttle_duration_sec=5.0)
            return
        row = (now.nanoseconds * 1e-9, self._drive, *inputs, command)
        for name, value in zip(FIELDS, row, strict=True):
            self.rows[name].append(value)

    # future -> its result, or None if there is none in time
    def _wait(self, future, timeout_s: float):
        deadline = time.monotonic() + timeout_s
        # In short steps, because Ctrl+C only shows between them if Nav2 has gone silent
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_until_future_complete(self, future, timeout_sec=WAIT_STEP_S)
        return future.result() if future.done() else None

    # Cancels goals, even if Nav2 only accepts them now, so that the robot does not drive on alone
    def _call_off(self, sent: list):
        confirmed = True
        # The last one first, because that is the one the robot drives to
        for future in reversed(sent):
            handle = self._wait(future, REPLY_TIMEOUT_S)
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
                handle = self._wait(handle.get_result_async(), CANCEL_TIMEOUT_S)
            confirmed &= handle is not None
        if not confirmed:
            print('Nav2 did not confirm the stop, so the robot may still be moving', flush=True)

    # goal (x, y, yaw) in the map -> True if the robot got there
    # Raises RuntimeError if Nav2 refuses the goal or never answers
    def drive_to(self, number: int, goal: tuple) -> bool:
        self._drive = number
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x, pose.pose.position.y = goal[:2]
        pose.pose.orientation.z = math.sin(goal[2] / 2)
        pose.pose.orientation.w = math.cos(goal[2] / 2)
        message = NavigateToPose.Goal(pose=pose)
        sent = []
        try:
            # Right after start-up an answer can get lost, and sending again replaces the goal
            handle = None
            while handle is None and len(sent) < SENDS:
                sent.append(self._client.send_goal_async(message))
                handle = self._wait(sent[-1], REPLY_TIMEOUT_S)
            accepted = handle is not None and handle.accepted
            reply = accepted and self._wait(handle.get_result_async(), DRIVE_TIMEOUT_S)
        except KeyboardInterrupt:
            print('cancelling the drive', flush=True)
            self._call_off(sent)
            raise
        if not reply:
            self._call_off(sent)
        if not accepted:
            problem = 'did not answer' if handle is None else 'refused the goal'
            raise RuntimeError(f'Nav2 {problem}')
        return bool(reply) and reply.status == GoalStatus.STATUS_SUCCEEDED

    def save(self, path):
        path.parent.mkdir(parents=True, exist_ok=True)
        types = {'stamp': np.float64, 'drive': np.int32}
        # Replaced in one go, so stopping halfway through never leaves a broken file
        unfinished = path.with_suffix('.tmp.npz')
        try:
            np.savez_compressed(unfinished, **{
                name: np.array(values, dtype=types.get(name, np.float32))
                for name, values in self.rows.items()})
            unfinished.replace(path)
        finally:
            unfinished.unlink(missing_ok=True)


# Drives to every goal and saves after each one, a drive that fails is the last one
# Raises RuntimeError after a failed drive, without any samples, or if Nav2 does not answer
def record(recorder: DemoRecorder, goals: list, path):
    for i, goal in enumerate(goals):
        arrived = recorder.drive_to(i, goal)
        print(f'{i + 1} to ({goal[0]:.2f}, {goal[1]:.2f}): '
              f"{'arrived' if arrived else 'did not arrive'}, "
              f"{len(recorder.rows['stamp'])} samples", flush=True)
        # A failed drive is kept too, because where the network gets stuck it has most to learn
        if recorder.rows['stamp']:
            recorder.save(path)
        if not arrived:
            raise RuntimeError(f'stopped after {i} of {len(goals)} drives, '
                               'because the robot may still be stuck')
    if not recorder.rows['stamp']:
        raise RuntimeError('nothing was recorded, because Nav2 sent no commands along a path')


def main():
    parser = argparse.ArgumentParser(description='Record Nav2 driving to random places')
    parser.add_argument('--run-id', type=run_name, required=True,
                        help='letters, digits, _, - and . (not first)')
    parser.add_argument('--drives', type=int, default=30)
    parser.add_argument('--seed', type=int, required=True,
                        help='draws the goals, so take a new one for every recording')
    args = parser.parse_args()
    if args.drives < 1:
        parser.error('--drives must be at least 1')
    path = DEMOS_DIR / f'{args.run_id}.npz'
    if path.exists():
        parser.error(f'there is already a record called {args.run_id}')

    # Ctrl+C must not close the connection that the running drive is cancelled over
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    # Being told to end is the same as Ctrl+C
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        record(DemoRecorder(), draw_goals(args.drives, args.seed), path)
    except RuntimeError as e:
        raise SystemExit(str(e)) from e
    except KeyboardInterrupt:
        raise SystemExit('stopped, the finished drives are kept') from None
    finally:
        rclpy.shutdown()
    print(f'all {args.drives} drives arrived')


if __name__ == '__main__':
    main()
