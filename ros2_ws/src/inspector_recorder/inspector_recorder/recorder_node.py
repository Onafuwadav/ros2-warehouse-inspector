# ROS 2 node: records each run to a file of its own, from a few seconds before it until after it

# Subscribes: what TOPICS and STATUS list, the laser scan and the cameras
# Writes: <folder>/<start>_<kind>_<run>/, which ros2 bag and backend/import_recording.py read
# It also holds what no topic has: which run it is, the room around the robot, pictures as JPEG
# and how busy the computer is

import collections
import dataclasses
import datetime as dt
import functools
import json
import pathlib
import re
import shutil
import time
import uuid

from action_msgs.msg import GoalStatusArray
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from inspector_bridge.bridge_node import ACTIONS, ENDS, WATCHED
from inspector_bridge.cameras import encode, TOPICS as CAMERAS
from inspector_interfaces.msg import FocusScore, InspectionResult, RunEvent
from inspector_recorder.room import room_around
from nav_msgs.msg import Odometry
import psutil
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.exceptions import ParameterException
from rclpy.executors import ExternalShutdownException
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.serialization import deserialize_message, serialize_message
import rosbag2_py
from sensor_msgs.msg import CompressedImage, Image, LaserScan
from std_msgs.msg import Float32, String

# Topic -> its type, and how many messages a second are enough
TOPICS = {
    '/odom': (Odometry, 10.0),
    '/odometry/filtered': (Odometry, 10.0),
    '/cmd_vel': (Twist, 10.0),
    '/amcl_pose': (PoseWithCovarianceStamped, None),
    '/focus_score': (FocusScore, None),
    '/inspection_results': (InspectionResult, None),
    '/run_events': (RunEvent, None),
}
RUN_TOPIC = '/recorder/run'
ROOM_TOPIC = '/recorder/room_m'
LOAD_TOPIC = '/recorder/cpu_percent'
PICTURE_TOPIC = '/recorder/{camera}/compressed'
# Actions whose status shows what Nav2 does: drives, recoveries and docking
STATUS = (
    *('/navigate_to_pose', '/spin', '/backup', '/drive_on_heading', '/wait'),
    *('/dock_robot', '/undock_robot', '/inspect_shelves', '/move_box'))
# Also hears the last one from before, and does not miss any of several at once
STATUS_QOS = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# What is kept from before a run, and how long it goes on after one (s)
BEFORE_S = 10.0
AFTER_S = 3.0
LOAD_PERIOD_S = 1.0
FOLDER_NAME = re.compile(r'\d{8}-\d{6}_[a-z_]+_[0-9a-f]{8}')


@dataclasses.dataclass
class Run:
    run_id: str
    kind: str
    # When to stop, on the clock of time.monotonic, None while it goes on
    stop_at: float | None = None

    @property
    def name(self) -> str:
        return f'{self.kind}_{self.run_id[:8]}'


# Messages of the last seconds, and the file of the run that is on
class Tape:

    def __init__(self, folder: pathlib.Path):
        self._folder = folder
        # (when it came in ns since 1970, topic, serialised message)
        self._recent: collections.deque[tuple[int, str, bytes]] = collections.deque()
        self._writer: rosbag2_py.SequentialWriter | None = None
        self._types: dict[str, str] = {}
        self._known: set[str] = set()

    def add(self, topic: str, type_name: str, message: bytes):
        self._types[topic] = type_name
        now = time.time_ns()
        if self._writer is not None:
            self._write(now, topic, message)
        self._recent.append((now, topic, message))
        while self._recent[0][0] < now - BEFORE_S * 1e9:
            self._recent.popleft()

    # Opens a file with this name that begins with the last seconds
    # Raises RuntimeError or OSError if it cannot be written
    def start(self, name: str):
        self._folder.mkdir(parents=True, exist_ok=True)
        writer = rosbag2_py.SequentialWriter()
        writer.open(
            rosbag2_py.StorageOptions(
                uri=str(self._folder / name), storage_id='mcap',
                storage_preset_profile='zstd_fast'),
            rosbag2_py.ConverterOptions('cdr', 'cdr'))
        self._writer, self._known = writer, set()
        for item in self._recent:
            self._write(*item)

    def stop(self):
        if self._writer is not None:
            self._writer.close()
            self._writer = None

    def _write(self, stamp: int, topic: str, message: bytes):
        if topic not in self._known:
            self._known.add(topic)
            self._writer.create_topic(rosbag2_py.TopicMetadata(
                id=len(self._known), name=topic, type=self._types[topic],
                serialization_format='cdr'))
        self._writer.write(topic, message, stamp)


class RecorderNode(Node):

    # Raises ValueError if a setting is wrong
    def __init__(self, **kwargs):
        super().__init__('recorder_node', **kwargs)
        folder = self.declare_parameter('folder', 'recordings').value
        camera_rate_hz = self.declare_parameter('camera_rate_hz', 2.0).value
        self._keep = self.declare_parameter('keep', 50).value
        if not (folder and camera_rate_hz > 0.0 and self._keep > 0):
            raise ValueError('folder must not be empty, camera_rate_hz and keep must be above 0')
        self._folder = pathlib.Path(folder)
        self._tape = Tape(self._folder)
        self._run: Run | None = None
        # Folder of the recording that is on
        self._place = self._folder
        # Goals that are no new runs: earlier ones, and the drives of a patrol
        self._old: collections.deque[str] = collections.deque(maxlen=100)
        self._due: dict[str, float] = {}
        self._bridge = CvBridge()

        for topic, (message_type, rate_hz) in TOPICS.items():
            self._listen(topic, message_type, rate_hz)
        for topic in STATUS:
            self._listen(topic + '/_action/status', GoalStatusArray, None, STATUS_QOS)
        self.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data, raw=True)
        for camera, topic in CAMERAS.items():
            self.create_subscription(
                Image, topic, functools.partial(self._on_image, camera, camera_rate_hz),
                qos_profile_sensor_data)
        for kind, (_, name) in ACTIONS.items():
            self.create_subscription(
                GoalStatusArray, name + '/_action/status',
                functools.partial(self._on_status, kind), STATUS_QOS)
        # The clock of the simulation stands still when it is paused
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(LOAD_PERIOD_S, self._add_load, clock=steady)
        self.create_timer(0.1, self._stop_when_due, clock=steady)

    def close(self):
        self._stop()

    def _listen(self, topic, message_type, rate_hz, qos=qos_profile_sensor_data):
        def on_message(message: bytes):
            if self._is_due(topic, rate_hz):
                self._tape.add(topic, _name_of(message_type), message)
        self.create_subscription(message_type, topic, on_message, qos, raw=True)

    # Whether enough time has gone by since this was last true
    def _is_due(self, topic: str, rate_hz: float | None) -> bool:
        if rate_hz is None:
            return True
        now, due = time.monotonic(), self._due.get(topic, 0.0)
        if now < due:
            return False
        # Counted from when it was due, so that one that is late does not make all others late
        self._due[topic] = due + 1.0 / rate_hz
        if self._due[topic] <= now:
            self._due[topic] = now + 1.0 / rate_hz
        return True

    def _add(self, topic: str, message):
        self._tape.add(topic, _name_of(type(message)), serialize_message(message))

    def _on_scan(self, raw: bytes):
        self._tape.add('/scan', _name_of(LaserScan), raw)
        scan = deserialize_message(raw, LaserScan)
        room_m = room_around(scan.ranges, scan.angle_min, scan.angle_increment)
        self._add(ROOM_TOPIC, Float32(data=room_m))

    def _on_image(self, camera: str, rate_hz: float, msg: Image):
        topic = PICTURE_TOPIC.format(camera=camera)
        if not self._is_due(topic, rate_hz):
            return
        try:
            jpeg = encode(self._bridge.imgmsg_to_cv2(msg, 'bgr8'))
        except (TypeError, ValueError) as e:
            # TypeError if there is too little data, CvBridgeError is one too
            self.get_logger().error(
                f'Cannot record this picture of the {camera} camera: {e}',
                throttle_duration_sec=30.0)
            return
        self._add(topic, CompressedImage(header=msg.header, format='jpeg', data=jpeg))

    # Since the last call
    def _add_load(self):
        self._add(LOAD_TOPIC, Float32(data=psutil.cpu_percent()))

    # Status of every goal that an action server knows
    def _on_status(self, kind: str, msg: GoalStatusArray):
        for goal in msg.status_list:
            goal_id = str(uuid.UUID(bytes=bytes(goal.goal_info.goal_id.uuid)))
            run = self._run
            if run is not None and run.run_id == goal_id:
                if goal.status in ENDS and run.stop_at is None:
                    run.stop_at = time.monotonic() + AFTER_S
            elif goal.status not in ENDS and goal_id not in self._old:
                self._on_new_goal(kind, goal_id)

    def _on_new_goal(self, kind: str, goal_id: str):
        run = self._run
        self._old.append(goal_id)
        if run is not None and run.stop_at is None:
            if run.kind in WATCHED and kind not in WATCHED:
                # One of the drives of a patrol
                return
            if run.kind not in WATCHED and kind in WATCHED:
                # The first drive of a patrol can show before the patrol itself does
                run.run_id, run.kind = goal_id, kind
                self._add_run()
                return
        self._stop()
        self._start(Run(goal_id, kind))

    def _start(self, run: Run):
        name = f'{dt.datetime.now(dt.UTC):%Y%m%d-%H%M%S}_{run.name}'
        self._make_room()
        try:
            self._tape.start(name)
        except (OSError, RuntimeError) as e:
            self.get_logger().error(f'Cannot record this run: {e}')
            return
        self._run, self._place = run, self._folder / name
        self._add_run()
        self.get_logger().info(f'Recording {name}')

    # The last one in a recording says which run it is
    def _add_run(self):
        self._add(RUN_TOPIC, String(data=json.dumps(
            {'run_id': self._run.run_id, 'kind': self._run.kind})))

    def _stop_when_due(self):
        if self._run is not None and self._run.stop_at is not None:
            if time.monotonic() >= self._run.stop_at:
                self._stop()

    def _stop(self):
        if self._run is None:
            return
        self._tape.stop()
        start, _, name = self._place.name.partition('_')
        if name != self._run.name:
            self._place = self._place.rename(self._place.with_name(f'{start}_{self._run.name}'))
        self._run = None
        self.get_logger().info(f'Recorded {self._place.name}')

    # Deletes the oldest recordings, so that a new one is not more than there may be
    def _make_room(self):
        if not self._folder.is_dir():
            return
        recordings = sorted(
            place for place in self._folder.iterdir() if FOLDER_NAME.fullmatch(place.name))
        for place in recordings[:max(0, len(recordings) - self._keep + 1)]:
            shutil.rmtree(place)
            self.get_logger().info(f'Deleted {place.name}, only the newest {self._keep} are kept')


# message type -> its name as recordings have it
def _name_of(message_type: type) -> str:
    package, folder, _ = message_type.__module__.split('.', 2)
    return f'{package}/{folder}/{message_type.__name__}'


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RecorderNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ValueError, ParameterException) as e:
        # Only start-up may fail like this, later an error must show where it is
        if node is not None:
            raise
        get_logger('recorder_node').fatal(str(e))
        raise SystemExit(1) from None
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
