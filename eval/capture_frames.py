# Teleport the robot around every inspection pose in Gazebo and save the camera frames it would see

# Moves the robot, so run it with only the sim up (no Nav2), from the repo root:
#   ros2 launch inspector_bringup warehouse.launch.py headless:=true
#   python3 eval/capture_frames.py
# Output: eval/runs/frames/<shelf>_<side>_<marker_id>_<sample>.png, read by eval/focus_vs_blur.py

import argparse
import math
import random
import shutil
import subprocess
import time

from common import load_spawn_pose, load_waypoints, rel, RUNS_DIR, stamp_s
import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

WORLD = 'warehouse'
ROBOT = 'turtlebot3_waffle'
CAMERA_TOPIC = '/inspection_camera/image_raw'

# Nav2 may stop 0.05 m and 0.25 rad off the goal, and AMCL adds a few cm on top
XY_JITTER_M = 0.10
YAW_JITTER_RAD = 0.25

# Sim time for the robot to drop onto its wheels, and for frames from before the move to pass
SETTLE_S = 1.0
TIMEOUT_S = 30.0

# A busy simulation sometimes misses one service call
TELEPORT_TRIES = 3


# map pose and spawn pose -> world pose (x, y, yaw), since the map frame starts at the spawn pose
def map_to_world(x: float, y: float, yaw: float, spawn: dict) -> tuple:
    c, s = math.cos(spawn['yaw']), math.sin(spawn['yaw'])
    return (spawn['x'] + c * x - s * y, spawn['y'] + s * x + c * y, yaw + spawn['yaw'])


# world pose (m, rad) -> robot moved there through the Gazebo set_pose service
# Raises RuntimeError if the service call keeps failing
def teleport(x: float, y: float, yaw: float):
    req = (f'name: "{ROBOT}", position: {{x: {x}, y: {y}, z: 0.01}}, '
           f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    for _ in range(TELEPORT_TRIES):
        out = subprocess.run(
            ['gz', 'service', '-s', f'/world/{WORLD}/set_pose', '--reqtype', 'gz.msgs.Pose',
             '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req],
            capture_output=True, text=True, check=False)
        if out.returncode == 0 and 'data: true' in out.stdout:
            return
    raise RuntimeError(f'set_pose failed: {out.stdout.strip()} {out.stderr.strip()}')


# waypoint and sample number -> file name that eval/focus_vs_blur.py reads the marker id from
def frame_name(waypoint: dict, sample: int) -> str:
    return f"{waypoint['shelf']}_{waypoint['side']}_{waypoint['marker_id']}_{sample}.png"


class FrameGrabber(Node):

    def __init__(self):
        super().__init__('eval_frame_grabber')
        self._bridge = CvBridge()
        self._latest = None
        # Depth 1, so at most one frame from before a teleport can wait in the queue
        self.create_subscription(Image, CAMERA_TOPIC, self._on_image, 1)

    def _on_image(self, msg):
        self._latest = msg

    # minimum image stamp in sim s -> first frame at or after it
    # Raises TimeoutError if none arrives within TIMEOUT_S of wall time
    def frame_from(self, min_stamp_s: float) -> Image:
        deadline = time.monotonic() + TIMEOUT_S
        self._latest = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self._latest is not None and stamp_s(self._latest.header) >= min_stamp_s:
                return self._latest
        raise TimeoutError(f'no frame on {CAMERA_TOPIC}, is the simulation running?')

    # world pose -> BGR image taken once the robot has settled there
    def capture_at(self, x: float, y: float, yaw: float):
        teleport(x, y, yaw)
        # Empties the queue, so the next frame tells the sim time to settle from
        rclpy.spin_once(self, timeout_sec=0.0)
        arrived_s = stamp_s(self.frame_from(0.0).header)
        return self._bridge.imgmsg_to_cv2(self.frame_from(arrived_s + SETTLE_S), 'bgr8')


def main():
    parser = argparse.ArgumentParser(description='Save camera frames around each inspection pose')
    parser.add_argument('--samples', type=int, default=6,
                        help='frames per pose, the first exactly on it and the rest offset')
    parser.add_argument('--seed', type=int, default=0, help='seed for the pose offsets')
    args = parser.parse_args()
    if args.samples < 1:
        parser.error('--samples must be at least 1')

    # Replaces the last capture only once every new frame is saved
    out_dir = RUNS_DIR / 'frames'
    new_dir = RUNS_DIR / 'frames_unfinished'
    shutil.rmtree(new_dir, ignore_errors=True)
    new_dir.mkdir(parents=True)

    rng = random.Random(args.seed)
    spawn = load_spawn_pose()
    rclpy.init()
    node = FrameGrabber()
    try:
        for wp in load_waypoints():
            for sample in range(args.samples):
                x, y, yaw = wp['x'], wp['y'], wp['yaw']
                if sample > 0:
                    x += rng.uniform(-XY_JITTER_M, XY_JITTER_M)
                    y += rng.uniform(-XY_JITTER_M, XY_JITTER_M)
                    yaw += rng.uniform(-YAW_JITTER_RAD, YAW_JITTER_RAD)
                image = node.capture_at(*map_to_world(x, y, yaw, spawn))
                name = frame_name(wp, sample)
                if not cv2.imwrite(str(new_dir / name), image):
                    raise OSError(f'cannot write {name}')
            print(f"captured {wp['shelf']} {wp['side']}")
    finally:
        node.destroy_node()
        # Ctrl-C has shut rclpy down already, and doing it twice would skip the move back
        if rclpy.ok():
            rclpy.shutdown()
        try:
            teleport(spawn['x'], spawn['y'], spawn['yaw'])
        except RuntimeError as e:
            print(f'robot not moved back to its spawn pose: {e}')
    shutil.rmtree(out_dir, ignore_errors=True)
    new_dir.rename(out_dir)
    print(f'wrote {rel(out_dir)}')


if __name__ == '__main__':
    main()
