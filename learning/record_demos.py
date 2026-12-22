# Sends the robot to random places and records what it senses next to what Nav2 commands

# Needs navigation.launch.py running, and writes learning/demos/<run-id>.npz
# With controller:=policy the network drives, and the record shows what Nav2 would have done there

# Usage from the repo root:
#   python3 learning/record_demos.py --run-id demo_01 --drives 60 --seed 1

import argparse
import math
import random

from action_msgs.msg import GoalStatus
from common import CONFIG_DIR, DEMOS_DIR, FIELDS, MAP_FILE
import cv2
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
# Older sensor data than this is not recorded, the same limit as in policy.yaml (s)
MAX_AGE_S = 0.5
# Share of the goals that are inspection waypoints, the rest are anywhere with enough room
WAYPOINT_SHARE = 0.6
# Room around a goal, enough for the 0.22 m robot to turn beside a shelf (m)
CLEARANCE_M = 0.35
# Give up on a drive after this long (s, wall clock)
DRIVE_TIMEOUT_S = 240.0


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
        self._inputs = NavInputs(self, MAX_AGE_S)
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
        # The controller sends 20 a second, so an older one belongs to an earlier moment
        if (now - stamp).nanoseconds > 0.15e9:
            return
        inputs = self._inputs.read()
        if isinstance(inputs, str):
            self.get_logger().warn(f'Not recording: {inputs}', throttle_duration_sec=5.0)
            return
        row = (now.nanoseconds * 1e-9, self._drive, *inputs, command)
        for name, value in zip(FIELDS, row, strict=True):
            self.rows[name].append(value)

    # goal message -> handle of the accepted goal
    # Raises RuntimeError if Nav2 refuses it or never answers
    def _send(self, goal: NavigateToPose.Goal):
        # Right after start-up an answer can get lost, and the same goal again replaces the first
        for _ in range(3):
            sent = self._client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, sent, timeout_sec=5.0)
            if sent.done():
                break
        if not sent.done() or not sent.result().accepted:
            raise RuntimeError('Nav2 did not take the goal')
        return sent.result()

    # goal (x, y, yaw) in the map -> True if the robot got there
    def drive_to(self, number: int, goal: tuple) -> bool:
        self._drive = number
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x, pose.pose.position.y = goal[:2]
        pose.pose.orientation.z = math.sin(goal[2] / 2)
        pose.pose.orientation.w = math.cos(goal[2] / 2)
        handle = self._send(NavigateToPose.Goal(pose=pose))
        done = handle.get_result_async()
        rclpy.spin_until_future_complete(self, done, timeout_sec=DRIVE_TIMEOUT_S)
        if not done.done():
            canceled = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, canceled, timeout_sec=20.0)
            rclpy.spin_until_future_complete(self, done, timeout_sec=20.0)
            return False
        return done.result().status == GoalStatus.STATUS_SUCCEEDED

    def save(self, path):
        path.parent.mkdir(parents=True, exist_ok=True)
        types = {'stamp': np.float64, 'drive': np.int32}
        # Replaced in one go, so stopping halfway through never leaves a broken file
        unfinished = path.with_suffix('.tmp.npz')
        np.savez_compressed(unfinished, **{
            name: np.array(values, dtype=types.get(name, np.float32))
            for name, values in self.rows.items()})
        unfinished.replace(path)


def main():
    parser = argparse.ArgumentParser(description='Record Nav2 driving to random places')
    parser.add_argument('--run-id', required=True)
    parser.add_argument('--drives', type=int, default=60)
    parser.add_argument('--seed', type=int, default=1)
    args = parser.parse_args()
    if args.drives < 1:
        parser.error('--drives must be at least 1')
    path = DEMOS_DIR / f'{args.run_id}.npz'
    if path.exists():
        parser.error(f'there is already a record called {args.run_id}')

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    recorder = DemoRecorder()
    arrived = 0
    try:
        for i, goal in enumerate(draw_goals(args.drives, args.seed)):
            ok = recorder.drive_to(i, goal)
            arrived += ok
            print(f'{i + 1} to ({goal[0]:.2f}, {goal[1]:.2f}): '
                  f"{'arrived' if ok else 'did not arrive'}, "
                  f"{len(recorder.rows['stamp'])} samples", flush=True)
            if recorder.rows['stamp']:
                recorder.save(path)
            if not ok:
                # The robot may have lost its position, and would then fail every drive after it
                print('stopping after the failed drive')
                break
    except KeyboardInterrupt:
        print('stopped early, keeping the finished drives')
    finally:
        recorder.destroy_node()
        rclpy.try_shutdown()
    print(f'{arrived} of {args.drives} drives arrived')


if __name__ == '__main__':
    main()
