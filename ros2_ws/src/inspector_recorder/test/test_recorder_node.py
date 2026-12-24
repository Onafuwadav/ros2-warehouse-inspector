# Tests of recorder_node: what the robot publishes -> recordings, read back from their files

import json
import os
import pathlib
import shutil
import time
import types
import uuid

from action_msgs.msg import GoalInfo, GoalStatus, GoalStatusArray
import domain_coordinator
from geometry_msgs.msg import Twist
from inspector_bridge.bridge_node import ACTIONS
from inspector_bridge.cameras import TOPICS as CAMERAS
from inspector_interfaces.msg import RunEvent
from inspector_recorder import recorder_node
from inspector_recorder.recorder_node import RecorderNode, Tape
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


def open_recording(place: pathlib.Path) -> rosbag2_py.SequentialReader:
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(place), storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    return reader


# folder of a recording -> its messages in order, as (topic, message)
def read(place: pathlib.Path) -> list[tuple]:
    reader = open_recording(place)
    types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()}
    messages = []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        messages.append((topic, deserialize_message(data, types[topic])))
    return messages


def codes(messages: list[tuple]) -> list[str]:
    return [message.code for topic, message in messages if topic == '/run_events']


# messages -> what they say about which run they are of
def names(messages: list[tuple]) -> list[dict]:
    return [json.loads(message.data) for topic, message in messages
            if topic == recorder_node.RUN_TOPIC]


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
    assert names(messages) == [{'run_id': str(patrol), 'kind': 'inspect'}]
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
    said = names(read(place))
    assert said == [{'run_id': str(drive), 'kind': 'drive'},
                    {'run_id': str(patrol), 'kind': 'inspect'}]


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
    # Each was on within the last seconds that the next one has too
    runs = [[said['run_id'] for said in names(read(place))] for place in robot.recordings()
            if (place / 'metadata.yaml').exists()]
    assert sorted(runs) == sorted([str(run)] for run in (first, second, third))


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
        (place / 'run_0.mcap').touch()
    # Named like recordings, but one is empty and the other is only a link to a recording
    mine += [robot.folder / f'2026010{day}-110000_inspect_0123abcd' for day in (1, 2)]
    mine[-2].mkdir()
    mine[-1].symlink_to(mine[0])
    robot.start()
    do_run(robot, 'inspect', uuid.uuid4())
    left = robot.recordings()
    assert set(mine) | {old[-1]} < set(left)
    assert len(left) == 6
    assert (mine[0] / 'run_0.mcap').exists()


def test_a_recording_that_cannot_be_deleted_stays(make_robot, monkeypatch):
    robot = make_robot(keep=1)
    old = [robot.folder / f'2026010{day}-120000_inspect_0123abcd' for day in (1, 2)]
    for place in old:
        place.mkdir(parents=True)
        (place / 'run_0.mcap').touch()
    remove = shutil.rmtree

    def refuse_first(place, **options):
        if place == old[0]:
            raise PermissionError(1, 'Not yours')
        remove(place, **options)
    monkeypatch.setattr(recorder_node.shutil, 'rmtree', refuse_first)
    robot.start()
    do_run(robot, 'inspect', uuid.uuid4())
    assert robot.heard('Cannot delete 20260101-120000_inspect_0123abcd: Not yours') == 1
    assert len(robot.recordings()) == 2 and old[0] in robot.recordings()


def test_a_run_is_recorded_once_that_is_possible(make_robot, tmp_path, monkeypatch):
    monkeypatch.setattr(recorder_node, 'RETRY_S', 0.2)
    (tmp_path / 'recordings').write_text('a file')
    robot = make_robot()
    robot.start()
    patrol = uuid.uuid4()
    robot.say('inspect', (patrol, RUNNING))
    robot.wait_for(lambda: robot.heard('Cannot record this run now') > 1)
    # One of its drives is still no run of its own
    robot.say('drive', (uuid.uuid4(), RUNNING))
    robot.say_event('LATER')
    kept = robot.recorder._tape._recent
    robot.wait_for(lambda: any(topic == '/run_events' for _, topic, _ in kept))
    (tmp_path / 'recordings').unlink()
    robot.wait_for(lambda: robot.heard('Recording '))
    robot.say('inspect', (patrol, DONE))
    robot.wait_for(lambda: robot.heard('Recorded '))
    place, = robot.recordings()
    assert place.name.endswith(f'_inspect_{str(patrol)[:8]}')
    messages = read(place)
    assert [said['run_id'] for said in names(messages)] == [str(patrol)]
    # The run began when it was accepted, and not when it could be recorded
    topics = [topic for topic, _ in messages]
    assert topics.index(recorder_node.RUN_TOPIC) < topics.index('/run_events')


# A disk that fails, now or while the last seconds are written
def fail_after(monkeypatch, count):
    write = Tape._write

    def fail(tape, *item):
        nonlocal count
        count -= 1
        if count < 0:
            raise RuntimeError('no more room')
        write(tape, *item)
    monkeypatch.setattr(Tape, '_write', fail)


def test_nothing_is_left_of_a_recording_that_could_not_begin(robot, monkeypatch):
    kept = robot.recorder._tape._recent
    robot.say_event('BEFORE')
    robot.wait_for(lambda: any(topic == '/run_events' for _, topic, _ in kept))
    with monkeypatch.context() as patch:
        fail_after(patch, 1)
        robot.say('inspect', (uuid.uuid4(), RUNNING))
        robot.wait_for(lambda: robot.heard('Cannot record this run now: no more room'))
    assert robot.recordings() == []
    do_run(robot, 'move_box', uuid.uuid4())
    assert codes(read(robot.recordings()[0])) == ['BEFORE', 'MIDDLE']


def test_a_recording_that_cannot_go_on_is_closed(robot, monkeypatch):
    patrol = uuid.uuid4()
    robot.say('inspect', (patrol, RUNNING))
    robot.wait_for(lambda: robot.heard('Recording '))
    with monkeypatch.context() as patch:
        fail_after(patch, 0)
        robot.wait_for(lambda: robot.heard('it cannot be written: no more room'))
    robot.wait_for(lambda: robot.heard('Recorded '))
    assert names(read(robot.recordings()[0]))[-1]['run_id'] == str(patrol)
    robot.say('inspect', (patrol, DONE))
    robot.wait_for(lambda: robot.recorder._run is None)
    do_run(robot, 'move_box', uuid.uuid4())
    assert len(robot.recordings()) == 2


def test_the_disk_is_never_filled(robot, monkeypatch):
    free = [recorder_node.LEAST_FREE_BYTES]
    monkeypatch.setattr(
        recorder_node.shutil, 'disk_usage', lambda _: types.SimpleNamespace(free=free[0]))
    robot.say('inspect', (uuid.uuid4(), RUNNING))
    robot.wait_for(lambda: robot.heard('Recording '))
    free[0] -= 1
    robot.wait_for(lambda: robot.heard('ends here: the disk is nearly full'))
    robot.wait_for(lambda: robot.heard('Recorded '))
    robot.say('move_box', (uuid.uuid4(), RUNNING))
    robot.wait_for(lambda: robot.heard('Cannot record this run now: the disk is nearly full'))
    assert len(robot.recordings()) == 1


# If the robot is switched off, all but the last part is in the file already
def test_recordings_are_written_in_small_parts(robot):
    robot.say('inspect', (uuid.uuid4(), RUNNING))
    robot.wait_for(lambda: robot.heard('Recording '))
    for _ in range(3):
        # Text that cannot be packed any smaller
        robot.events.publish(RunEvent(message=os.urandom(50_000).hex()))
    size = 100_000
    robot.wait_for(lambda: next(robot.recordings()[0].glob('*.mcap')).stat().st_size > size)


def test_a_run_ends_when_its_server_goes_away(robot, monkeypatch):
    monkeypatch.setattr(recorder_node, 'SERVER_TIMEOUT_S', 0.3)
    robot.say('inspect', (uuid.uuid4(), RUNNING))
    robot.wait_for(lambda: robot.heard('Recording '))
    robot.wait_for(lambda: robot.recorder._run.servers)
    # Another one, which was started in its place
    monkeypatch.setattr(recorder_node, 'status_publishers', lambda *_: {b'new'})
    robot.wait_for(lambda: robot.heard('Recorded '))
    assert robot.heard('/inspect_shelves went away') == 1


def test_a_patrol_during_another_drive_has_a_recording_of_its_own(robot, monkeypatch):
    monkeypatch.setattr(recorder_node, 'TOGETHER_S', 0.0)
    drive, patrol = uuid.uuid4(), uuid.uuid4()
    robot.say('drive', (drive, RUNNING))
    robot.wait_for(lambda: robot.heard('Recording '))
    robot.say('inspect', (patrol, RUNNING))
    robot.wait_for(lambda: robot.heard('Recording ') == 2)
    robot.recorder.close()
    kinds = [[said['kind'] for said in names(read(place))] for place in robot.recordings()]
    assert sorted(kinds) == [['drive'], ['inspect']]


# Someone sets the clock of the computer, which must not mix up the order
def test_the_real_clock_only_counts_at_the_start(robot, monkeypatch):
    now = [time.time_ns()]
    monkeypatch.setattr(recorder_node.time, 'time_ns', lambda: now[0])
    kept = robot.recorder._tape._recent
    robot.say_event('BEFORE')
    robot.wait_for(lambda: any(topic == '/run_events' for _, topic, _ in kept))
    robot.say('inspect', (uuid.uuid4(), RUNNING))
    robot.wait_for(lambda: robot.heard('Recording '))
    now[0] -= 3600 * 10**9
    robot.say_event('AFTER')
    robot.wait_for(lambda: sum(topic == '/run_events' for _, topic, _ in kept) == 2)
    robot.recorder.close()
    reader = open_recording(robot.recordings()[0])
    stamps = []
    while reader.has_next():
        stamps.append(reader.read_next()[2])
    assert stamps == sorted(stamps)
    assert abs(stamps[-1] - now[0] - 3600 * 10**9) < TIMEOUT_S * 1e9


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
    assert [said['kind'] for said in names(read(place))] == ['inspect']
