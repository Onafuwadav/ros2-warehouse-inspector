# Tests of recorder_node: what the robot publishes -> recordings, read back from their files

import json
import os
import pathlib
import time
import uuid

from action_msgs.msg import GoalInfo, GoalStatus, GoalStatusArray
import domain_coordinator
from geometry_msgs.msg import Twist
from inspector_bridge.bridge_node import ACTIONS
from inspector_bridge.cameras import TOPICS as CAMERAS
from inspector_interfaces.msg import RunEvent
from inspector_recorder import recorder_node
from inspector_recorder.recorder_node import RecorderNode
import pytest
from rcl_interfaces.msg import Log
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import (
    DurabilityPolicy, qos_profile_action_status_default, qos_profile_sensor_data, QoSProfile)
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import Image, LaserScan
from unique_identifier_msgs.msg import UUID

RUNNING, DONE = GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_SUCCEEDED
# Long enough for a message to arrive, also on a busy computer (s)
TIMEOUT_S = 20.0


# The rest of the robot, and the recorder beside it
class Robot:

    def __init__(self, place: pathlib.Path, **settings):
        self.folder = place
        self.node = rclpy.create_node('rest_of_the_robot')
        self.status = {
            kind: self.node.create_publisher(
                GoalStatusArray, name + '/_action/status', qos_profile_action_status_default)
            for kind, (_, name) in ACTIONS.items()}
        self.events = self.node.create_publisher(RunEvent, '/run_events', 10)
        self.commands = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.scans = self.node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.pictures = self.node.create_publisher(
            Image, CAMERAS['front'], qos_profile_sensor_data)
        self.log = []
        self.node.create_subscription(
            Log, '/rosout', lambda msg: self.log.append(msg.msg),
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self.recorder = None
        self._settings = {'folder': str(place), 'camera_rate_hz': 1000.0, **settings}

    def start(self):
        self.recorder = RecorderNode(
            parameter_overrides=[Parameter(name, value=v) for name, v in self._settings.items()])
        self._executor.add_node(self.recorder)
        publishers = [
            *self.status.values(), self.events, self.commands, self.scans, self.pictures]
        self.wait_for(lambda: all(p.get_subscription_count() for p in publishers))

    # Lets both nodes work until this is true
    def wait_for(self, is_done):
        deadline = time.monotonic() + TIMEOUT_S
        while not is_done():
            assert time.monotonic() < deadline, 'it did not happen in time'
            self._executor.spin_once(timeout_sec=0.05)

    def heard(self, text: str) -> int:
        return sum(text in line for line in self.log)

    # Publishes the goals that an action server knows, as (id, status)
    def say(self, kind: str, *goals):
        self.status[kind].publish(GoalStatusArray(status_list=[
            GoalStatus(goal_info=GoalInfo(goal_id=UUID(uuid=list(goal.bytes))), status=status)
            for goal, status in goals]))

    def say_event(self, code: str):
        self.events.publish(RunEvent(code=code))

    def recordings(self) -> list[pathlib.Path]:
        return sorted(self.folder.iterdir()) if self.folder.exists() else []

    def close(self):
        if self.recorder is not None:
            self.recorder.close()
            self.recorder.destroy_node()
        self.node.destroy_node()
        self._executor.shutdown()


# folder of a recording -> its messages in order, as (topic, message)
def read(place: pathlib.Path) -> list[tuple]:
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(place), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()}
    messages = []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        messages.append((topic, deserialize_message(data, types[topic])))
    return messages


def codes(messages: list[tuple]) -> list[str]:
    return [message.code for topic, message in messages if topic == '/run_events']


def named(messages: list[tuple]) -> dict:
    return [json.loads(message.data) for topic, message in messages
            if topic == recorder_node.RUN_TOPIC][-1]


@pytest.fixture(scope='module', autouse=True)
def ros():
    with domain_coordinator.domain_id() as domain_id:
        rclpy.init(domain_id=domain_id)
        yield
        rclpy.shutdown()


@pytest.fixture
def make_robot(tmp_path, monkeypatch):
    monkeypatch.setattr(recorder_node, 'AFTER_S', 0.3)
    robots = []

    def make(**settings):
        robots.append(Robot(tmp_path / 'recordings', **settings))
        return robots[-1]
    yield make
    for robot in robots:
        robot.close()


@pytest.fixture
def robot(make_robot):
    robot = make_robot()
    robot.start()
    return robot


# Runs one goal from start to end, with an event in the middle
def do_run(robot, kind, goal, code='MIDDLE'):
    before = robot.heard('Recorded ')
    recording = robot.heard('Recording ')
    robot.say(kind, (goal, RUNNING))
    robot.wait_for(lambda: robot.heard('Recording ') > recording)
    robot.say_event(code)
    robot.say(kind, (goal, DONE))
    robot.wait_for(lambda: robot.heard('Recorded ') > before)


def test_a_patrol_is_recorded_from_before_until_after_it(robot):
    patrol, drive = uuid.uuid4(), uuid.uuid4()
    kept = robot.recorder._tape._recent
    robot.say_event('BEFORE')
    robot.wait_for(lambda: any(topic == '/run_events' for _, topic, _ in kept))
    robot.say('inspect', (patrol, RUNNING))
    robot.wait_for(lambda: robot.heard('Recording '))
    robot.say('drive', (drive, RUNNING))
    robot.say_event('DURING')
    robot.wait_for(lambda: sum(topic == '/run_events' for _, topic, _ in kept) == 2)
    drives = '/navigate_to_pose/_action/status'
    robot.wait_for(lambda: any(topic == drives for _, topic, _ in kept))
    robot.say('drive', (drive, DONE))
    robot.wait_for(lambda: sum(topic == drives for _, topic, _ in kept) == 2)
    robot.say('inspect', (patrol, DONE))
    robot.wait_for(lambda: robot.recorder._run.stop_at is not None)
    robot.say_event('AFTER')
    robot.wait_for(lambda: robot.heard('Recorded '))
    robot.say_event('MUCH LATER')
    place, = robot.recordings()
    assert recorder_node.FOLDER_NAME.fullmatch(place.name)
    assert place.name.endswith(f'_inspect_{str(patrol)[:8]}')
    messages = read(place)
    assert codes(messages) == ['BEFORE', 'DURING', 'AFTER']
    assert named(messages) == {'run_id': str(patrol), 'kind': 'inspect'}
    statuses = [topic for topic, _ in messages if topic.endswith('/_action/status')]
    assert statuses.count(drives) == 2
    assert statuses.count('/inspect_shelves/_action/status') == 2


def test_what_was_long_before_is_left_out(robot, monkeypatch):
    monkeypatch.setattr(recorder_node, 'BEFORE_S', 0.2)
    robot.say_event('LONG BEFORE')
    robot.wait_for(lambda: robot.recorder._tape._recent)
    now_ns = time.time_ns()
    robot.wait_for(lambda: time.time_ns() > now_ns + 0.4e9)
    do_run(robot, 'move_box', uuid.uuid4())
    assert codes(read(robot.recordings()[0])) == ['MIDDLE']


def test_what_no_topic_has_is_recorded_too(robot):
    goal = uuid.uuid4()
    robot.say('drive', (goal, RUNNING))
    robot.wait_for(lambda: robot.heard('Recording '))
    robot.scans.publish(LaserScan(
        angle_min=0.0, angle_increment=1.0, ranges=[0.5325, float('inf')]))
    robot.pictures.publish(Image(
        height=48, width=64, step=192, encoding='rgb8', data=bytes(48 * 192)))
    # Too little data for its size
    robot.pictures.publish(Image(height=48, width=64, step=192, encoding='rgb8'))
    kept = robot.recorder._tape._recent
    wanted = {'/scan', recorder_node.ROOM_TOPIC, recorder_node.LOAD_TOPIC,
              '/recorder/front/compressed'}
    robot.wait_for(lambda: wanted <= {topic for _, topic, _ in kept})
    robot.wait_for(lambda: robot.heard('Cannot record this picture of the front camera'))
    robot.say('drive', (goal, DONE))
    robot.wait_for(lambda: robot.heard('Recorded '))
    found = dict(read(robot.recordings()[0]))
    assert found[recorder_node.ROOM_TOPIC].data == pytest.approx(0.4)
    assert 0.0 <= found[recorder_node.LOAD_TOPIC].data <= 100.0
    picture = found['/recorder/front/compressed']
    assert picture.format == 'jpeg' and bytes(picture.data[:2]) == b'\xff\xd8'


def test_fast_topics_are_thinned_out(robot, monkeypatch):
    now = [100.0]
    monkeypatch.setattr(recorder_node.time, 'monotonic', lambda: now[0])
    passed = 0
    # 64 a second for 2 s, of which 8 a second are wanted
    for step in range(128):
        now[0] = 100.0 + step / 64
        passed += robot.recorder._is_due('/odom', 8.0)
    assert passed == 16
    # Nothing for 5 s does not make it catch up
    now[0] += 5.0
    assert [robot.recorder._is_due('/odom', 8.0) for _ in range(2)] == [True, False]
    assert all(robot.recorder._is_due('/run_events', None) for _ in range(3))


def test_a_patrol_that_shows_after_its_first_drive_gives_the_recording_its_name(robot):
    patrol, drive = uuid.uuid4(), uuid.uuid4()
    robot.say('drive', (drive, RUNNING))
    robot.wait_for(lambda: robot.heard('Recording '))
    robot.say('inspect', (patrol, RUNNING))
    robot.wait_for(lambda: robot.recorder._run.kind == 'inspect')
    robot.say('drive', (drive, DONE))
    robot.say('inspect', (patrol, DONE))
    robot.wait_for(lambda: robot.heard('Recorded '))
    place, = robot.recordings()
    assert place.name.endswith(f'_inspect_{str(patrol)[:8]}')
    assert named(read(place)) == {'run_id': str(patrol), 'kind': 'inspect'}


def test_each_run_has_a_recording_of_its_own(robot):
    first, second, third = uuid.uuid4(), uuid.uuid4(), uuid.uuid4()
    do_run(robot, 'inspect', first, 'FIRST')
    robot.say('inspect', (first, DONE), (second, RUNNING))
    robot.wait_for(lambda: robot.heard('Recording ') == 2)
    robot.say('inspect', (second, DONE))
    robot.wait_for(lambda: robot.recorder._run.stop_at is not None)
    # Before the recording of the second one has ended
    robot.say('move_box', (third, RUNNING))
    robot.wait_for(lambda: robot.heard('Recording ') == 3)
    # Its server goes away without telling the end, and the next patrol starts
    robot.say('inspect', (first, RUNNING), (uuid.uuid4(), RUNNING))
    robot.wait_for(lambda: robot.heard('Recording ') == 4)
    runs = [named(read(place))['run_id'] for place in robot.recordings()
            if (place / 'metadata.yaml').exists()]
    assert sorted(runs) == sorted(map(str, [first, second, third]))


# An action server tells everyone who comes later about its last goals
def test_runs_that_ended_before_are_not_recorded(make_robot):
    robot = make_robot()
    robot.say('inspect', (uuid.uuid4(), DONE), (uuid.uuid4(), GoalStatus.STATUS_ABORTED))
    robot.start()
    do_run(robot, 'move_box', uuid.uuid4())
    assert len(robot.recordings()) == 1
    assert '_move_box_' in robot.recordings()[0].name


def test_a_run_that_is_on_already_is_recorded(make_robot):
    robot = make_robot()
    robot.say('inspect', (uuid.uuid4(), RUNNING))
    robot.start()
    robot.wait_for(lambda: robot.heard('Recording '))


def test_only_the_newest_recordings_are_kept(make_robot):
    robot = make_robot(keep=2)
    old = [robot.folder / f'2026010{day}-120000_inspect_0123abcd' for day in range(1, 5)]
    mine = [robot.folder / 'notes', robot.folder / '20260101-120000_inspect_0123abcd_copy']
    for place in old + mine:
        place.mkdir(parents=True)
    robot.start()
    do_run(robot, 'inspect', uuid.uuid4())
    left = robot.recordings()
    assert set(mine) | {old[-1]} < set(left)
    assert len(left) == 4


def test_a_folder_that_cannot_be_written_does_not_stop_the_robot(make_robot, tmp_path):
    (tmp_path / 'recordings').write_text('a file')
    robot = make_robot()
    robot.start()
    robot.say('inspect', (uuid.uuid4(), RUNNING))
    robot.wait_for(lambda: robot.heard('Cannot record this run'))
    robot.say_event('LATER')
    kept = robot.recorder._tape._recent
    robot.wait_for(lambda: any(topic == '/run_events' for _, topic, _ in kept))


@pytest.mark.parametrize('settings', [{'folder': ''}, {'camera_rate_hz': 0.0}, {'keep': 0}])
def test_wrong_settings_are_refused(make_robot, settings):
    with pytest.raises(ValueError):
        make_robot(**settings).start()


def test_closing_ends_the_recording(make_robot):
    robot = make_robot()
    robot.start()
    robot.say('inspect', (uuid.uuid4(), RUNNING))
    robot.wait_for(lambda: robot.heard('Recording '))
    robot.recorder.close()
    place, = robot.recordings()
    assert os.path.exists(place / 'metadata.yaml')
    assert named(read(place))['kind'] == 'inspect'
