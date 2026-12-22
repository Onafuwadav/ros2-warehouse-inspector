# Unit tests for recording drives: the goals, the samples, and stopping the robot

# Start from root with the workspace sourced:
#   python3 -m pytest learning/tests/test_record_demos.py

import math
import types

from action_msgs.msg import GoalStatus
import cv2
from demo_files import load_demos, MAP_FILE, run_name
from geometry_msgs.msg import Twist
from inspector_learning.nav_inputs import Inputs
import numpy as np
import pytest
import rclpy
from rclpy.task import Future
import record_demos
import yaml


# 2 x 2 m map with 0.1 m cells and a wall across it at x = 1.0 to 1.2 m, start at x0, y0 = -0.5
@pytest.fixture
def walled_map(tmp_path):
    image = np.full((20, 20), 254, dtype=np.uint8)
    image[:, 10:12] = 0
    cv2.imwrite(str(tmp_path / 'map.pgm'), image)
    path = tmp_path / 'map.yaml'
    path.write_text(yaml.safe_dump({
        'image': 'map.pgm', 'resolution': 0.1, 'origin': [-0.5, -0.5, 0], 'free_thresh': 0.25}))
    return path


def test_free_places_are_clear_of_the_wall_and_on_the_robots_side(walled_map):
    places = record_demos.free_places(walled_map, 0.3)
    # The wall starts 0.5 m right of the map's origin, and the robot cannot get past it
    assert places[:, 0].min() == pytest.approx(-0.45)
    assert 0.1 < places[:, 0].max() <= 0.25
    assert places[:, 1].min() == pytest.approx(-0.45)
    assert places[:, 1].max() == pytest.approx(1.45)


def test_map_problems_are_reported(walled_map):
    with pytest.raises(ValueError, match='start'):
        record_demos.free_places(walled_map, 5.0)
    (walled_map.parent / 'map.pgm').unlink()
    with pytest.raises(FileNotFoundError, match='map.pgm'):
        record_demos.free_places(walled_map, 0.3)


def test_goals_repeat_with_the_seed_and_have_room():
    goals = record_demos.draw_goals(40, 3)
    assert goals == record_demos.draw_goals(40, 3)
    assert goals != record_demos.draw_goals(40, 4)
    places = record_demos.free_places(MAP_FILE, 0.22)
    for x, y, yaw in goals:
        assert np.hypot(places[:, 0] - x, places[:, 1] - y).min() < 0.05
        assert -math.pi <= yaw <= math.pi


# value -> future that already has it, or never gets one without a value
def answered(value=None):
    future = Future()
    if value is not None:
        future.set_result(value)
    return future


# Nav2 that ends each goal the way the test lists it, and counts what it is asked
class FakeNav2:

    def __init__(self, *endings):
        self.endings = list(endings)
        self.sent = self.cancelled = 0

    def wait_for_server(self, timeout_sec):
        return True

    # Endings: no answer, refused, silent until cancelled, or the status that the drive ends with
    def send_goal_async(self, goal):
        self.sent += 1
        ending = self.endings.pop(0)
        if ending == 'no answer':
            return answered()
        result = answered() if ending in ('silent', 'refused') else answered(
            types.SimpleNamespace(status=ending))

        def cancel():
            self.cancelled += 1
            result.set_result(types.SimpleNamespace(status=GoalStatus.STATUS_CANCELED))
        return answered(types.SimpleNamespace(
            accepted=ending != 'refused', get_result_async=lambda: result,
            cancel_goal_async=cancel))


ARRIVED = GoalStatus.STATUS_SUCCEEDED
FAILED = GoalStatus.STATUS_ABORTED


# function: endings -> recorder that talks to a FakeNav2 and gives up quickly
@pytest.fixture
def recorder_with(monkeypatch):
    for name in ('DRIVE_TIMEOUT_S', 'REPLY_TIMEOUT_S', 'CANCEL_TIMEOUT_S', 'WAIT_STEP_S'):
        monkeypatch.setattr(record_demos, name, 0.02)
    rclpy.init()
    recorders = []

    def make(*endings):
        nav2 = FakeNav2(*endings)
        monkeypatch.setattr(record_demos, 'ActionClient', lambda *_: nav2)
        recorders.append(record_demos.DemoRecorder())
        return recorders[0], nav2
    yield make
    for recorder in recorders:
        recorder.destroy_node()
    rclpy.shutdown()


# Makes the recorder take one sample, with Nav2's command this old (s)
def sample(recorder, inputs, command_age_s=0.0):
    now = rclpy.time.Time(nanoseconds=10**10, clock_type=rclpy.clock.ClockType.ROS_TIME)
    recorder.get_clock = lambda: types.SimpleNamespace(now=lambda: now)
    command = Twist()
    command.linear.x, command.angular.z = 0.2, -0.3
    recorder._on_command(command)
    recorder._command = (now - rclpy.duration.Duration(seconds=command_age_s),
                         recorder._command[1])
    recorder._inputs = types.SimpleNamespace(following=True, read=lambda: inputs)
    recorder._record()


SEEN = Inputs(scan=np.full(36, 1.0), path=np.zeros((16, 2)), goal=np.array([1.0, 0.0, 0.5]))


@pytest.mark.parametrize('inputs, command_age_s, recorded', [
    (SEEN, 0.1, 1), (SEEN, 0.2, 0), ('no recent laser scan', 0.0, 0)])
def test_only_samples_of_one_moment_are_recorded(recorder_with, inputs, command_age_s, recorded):
    recorder, _ = recorder_with()
    sample(recorder, inputs, command_age_s)
    assert [len(values) for values in recorder.rows.values()] == [recorded] * 6


def test_recording_is_read_back_by_the_training(recorder_with, tmp_path):
    recorder, _ = recorder_with()
    recorder._drive = 3
    sample(recorder, SEEN)
    path = tmp_path / 'new' / 'demo_01.npz'
    recorder.save(path)
    demos = load_demos([path])
    assert demos['command'][0] == pytest.approx([0.2, -0.3])
    assert demos['goal'][0] == pytest.approx([1.0, 0.0, 0.5])
    assert (demos['stamp'][0], demos['drive'][0]) == (10.0, 3)
    assert [file.name for file in path.parent.iterdir()] == ['demo_01.npz']


@pytest.mark.parametrize('endings, arrived, sent, cancelled', [
    ([ARRIVED], True, 1, 0), ([FAILED], False, 1, 0), (['silent'], False, 1, 1),
    (['no answer', ARRIVED], True, 2, 0), (['no answer', 'no answer', ARRIVED], True, 3, 0)])
def test_drive_ends_with_nav2s_answer(recorder_with, endings, arrived, sent, cancelled):
    recorder, nav2 = recorder_with(*endings)
    assert recorder.drive_to(0, (1.0, 2.0, 0.5)) == arrived
    assert (nav2.sent, nav2.cancelled) == (sent, cancelled)


@pytest.mark.parametrize('endings, reason', [
    (['refused'], 'refused'), (['no answer'] * 3, 'did not answer'),
    (['no answer', 'refused'], 'refused')])
def test_goal_that_nav2_does_not_take_is_an_error(recorder_with, endings, reason):
    recorder, nav2 = recorder_with(*endings)
    with pytest.raises(RuntimeError, match=reason):
        recorder.drive_to(0, (1.0, 2.0, 0.5))
    assert nav2.sent == len(endings)


def test_goal_that_is_only_taken_late_is_cancelled(recorder_with, monkeypatch, capsys):
    recorder, nav2 = recorder_with('no answer', 'refused')
    send = nav2.send_goal_async
    lost = []

    def send_and_answer_the_first_late(goal):
        if lost:
            nav2.endings.insert(0, 'silent')
            lost[0].set_result(send(goal).result())
        future = send(goal)
        lost.append(future)
        return future
    nav2.send_goal_async = send_and_answer_the_first_late
    with pytest.raises(RuntimeError, match='refused'):
        recorder.drive_to(0, (1.0, 2.0, 0.5))
    assert nav2.cancelled == 1
    assert 'still be moving' not in capsys.readouterr().out


def test_goal_that_is_driven_to_is_cancelled_first(recorder_with):
    recorder, nav2 = recorder_with('silent')
    waits = []
    wait = recorder._wait

    def noted(future, timeout_s):
        waits.append(nav2.cancelled)
        return wait(future, timeout_s)
    recorder._wait = noted
    lost = answered()
    recorder._call_off([lost, nav2.send_goal_async(None)])
    # For the answer, for the end of the cancelled drive, and only then for the lost answer
    assert waits == [0, 1, 1]


def test_ctrl_c_stops_the_robot(recorder_with, monkeypatch):
    recorder, nav2 = recorder_with('silent')
    spin = rclpy.spin_until_future_complete

    def interrupted(*args, **kwargs):
        monkeypatch.setattr(record_demos.rclpy, 'spin_until_future_complete', spin)
        raise KeyboardInterrupt
    monkeypatch.setattr(record_demos.rclpy, 'spin_until_future_complete', interrupted)
    with pytest.raises(KeyboardInterrupt):
        recorder.drive_to(0, (1.0, 2.0, 0.5))
    assert nav2.cancelled == 1


def test_recording_ends_with_the_first_failed_drive(recorder_with, tmp_path):
    recorder, nav2 = recorder_with(ARRIVED, FAILED, ARRIVED)
    sample(recorder, SEEN)
    path = tmp_path / 'demo_01.npz'
    with pytest.raises(RuntimeError, match='1 of 3'):
        record_demos.record(recorder, [(1.0, 2.0, 0.5)] * 3, path)
    assert nav2.sent == 2
    # What was recorded until then stays
    assert len(load_demos([path])['stamp']) == 1


def test_recording_without_samples_is_an_error(recorder_with, tmp_path):
    recorder, _ = recorder_with(ARRIVED)
    with pytest.raises(RuntimeError, match='nothing was recorded'):
        record_demos.record(recorder, [(1.0, 2.0, 0.5)], tmp_path / 'demo_01.npz')
    assert list(tmp_path.iterdir()) == []


@pytest.mark.parametrize('arguments, reason', [
    (('--run-id', 'demo_01', '--seed', '1'), 'already a record called demo_01'),
    (('--run-id', 'demo_02', '--seed', '1', '--drives', '0'), 'at least 1'),
    (('--run-id', 'demo_02'), '--seed'), (('--run-id', '../demo', '--seed', '1'), 'invalid')])
def test_script_refuses_bad_arguments(tmp_path, monkeypatch, capsys, arguments, reason):
    (tmp_path / 'demo_01.npz').touch()
    monkeypatch.setattr(record_demos, 'DEMOS_DIR', tmp_path)
    monkeypatch.setattr('sys.argv', ['record_demos.py', *arguments])
    with pytest.raises(SystemExit):
        record_demos.main()
    assert reason in capsys.readouterr().err


@pytest.mark.parametrize('name', ['', '.hidden', '../demo', 'a/b', 'a b'])
def test_names_that_lead_elsewhere_are_refused(name):
    assert run_name('demo_01.b') == 'demo_01.b'
    with pytest.raises(ValueError):
        run_name(name)
