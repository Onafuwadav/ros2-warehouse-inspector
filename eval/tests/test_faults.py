# Unit tests for the runs with staged faults, without a robot

# Start from root:
#   python3 -m pytest eval/tests/test_faults.py

import math
import re
import subprocess
import types
import xml.etree.ElementTree as ElementTree

import pytest
import run_with_fault
from stand_ins import INSPECTION, ROBOT, run_without_robot, STOPPED
import update_readme

RECORDER = 'launch inspector_recorder recorder.launch.py folder:=eval/runs/faults/'
DRIVE = 'eval/run_with_fault.py eval/runs/faults/'


def record(folder, *runs, **commands):
    (folder / 'eval' / 'runs').mkdir(parents=True)
    return run_without_robot(folder, 'run_faults.sh', *runs, **commands)


def test_normal_runs_are_recorded(tmp_path):
    code, log = record(tmp_path, 'patrol', 'trained')
    assert code == 0
    stopped = ['stop recorder.launch.py', *STOPPED]
    assert log == [
        line for run, arguments in (('patrol', ''), ('trained', ' controller:=policy'))
        for number in (1, 2, 3)
        for line in (ROBOT + arguments, INSPECTION, f'{RECORDER}{run}_{number}',
                     f'{DRIVE}{run}_{number}', *stopped)]


def test_each_fault_is_staged_three_times(tmp_path):
    code, log = record(tmp_path, 'push', 'load')
    assert code == 0
    assert [line for line in log if line.startswith(DRIVE)] == [
        f'{DRIVE}{fault}_{number} --fault {fault} --shelves shelf_B4'
        for fault in ('push', 'load') for number in (1, 2, 3)]


def test_deliveries_are_recorded_once_the_arm_is_ready(tmp_path):
    code, log = record(tmp_path, 'deliveries')
    assert code == 0
    orders = [line for line in log if 'run_deliveries.py' in line]
    assert len(orders) == 3
    assert log.index('launch inspector_manipulation manipulation.launch.py') < log.index(orders[0])


# Every fault that can be asked for is one that the script knows
def test_the_scripts_know_the_same_faults(tmp_path):
    code, log = record(tmp_path)
    assert code == 0
    assert set(re.findall(r'--fault (\S+)', '\n'.join(log))) == set(run_with_fault.FAULTS)
    assert update_readme.FAULT_NAMES.keys() == run_with_fault.FAULTS.keys()


def test_earlier_recordings_of_the_same_run_are_removed(tmp_path):
    old = tmp_path / 'eval' / 'runs' / 'faults' / 'push_1' / 'old.mcap'
    other = tmp_path / 'eval' / 'runs' / 'faults' / 'load_1' / 'other.mcap'
    for path in (old, other):
        path.parent.mkdir(parents=True)
        path.touch()
    assert run_without_robot(tmp_path, 'run_faults.sh', 'push')[0] == 0
    assert not old.exists() and other.exists()


def test_a_wrong_run_is_refused_before_anything_starts(tmp_path):
    assert record(tmp_path, 'patrol', 'flood') == (1, [])


def test_a_failed_fault_stops_the_recording(tmp_path):
    code, log = record(tmp_path, 'push', python='case "$*" in *run_with_fault*) exit 1 ;; esac')
    assert code == 1
    assert len([line for line in log if line.startswith(DRIVE)]) == 1


def test_places_are_seen_from_the_robot():
    robot = (1.0, 2.0, math.pi / 2)
    assert run_with_fault.seen_from(robot, 3, 0) == pytest.approx((1, 5))
    assert run_with_fault.seen_from(robot, 0, 0.5) == pytest.approx((0.5, 2))


# Walls that touch the robot would push it, and gaps between them let the laser look out
def test_walls_leave_the_same_room_on_every_side():
    room = 0.12
    front, back, left, right = run_with_fault.walls(room)
    thick = run_with_fault.WALL_M
    assert front[0] - thick / 2 == pytest.approx(run_with_fault.HALF_LENGTH_M + room)
    assert left[1] - thick / 2 == pytest.approx(run_with_fault.HALF_WIDTH_M + room)
    assert (back[0], right[1]) == (-front[0], -left[1])
    assert front[3] / 2 == pytest.approx(left[1] + thick / 2)
    assert left[2] / 2 == pytest.approx(front[0] + thick / 2)


def test_boxes_are_solid_and_can_be_seen():
    model = ElementTree.fromstring(run_with_fault.boxes_sdf('crate', [(1, 2, 3, 4), (5, 6, 7, 8)]))
    assert model.find('model').get('name') == 'crate'
    assert model.find('model/static').text == 'true'
    for kind in ('collision', 'visual'):
        parts = model.findall(f'model/link/{kind}')
        assert [part.find('pose').text for part in parts] == ['1 2 0 0 0 0', '5 6 0 0 0 0']
        assert [part.find('geometry/box/size').text for part in parts] == ['3 4 0.5', '7 8 0.5']


# The robot as run_with_fault.py sees it, at a place and with a speed
@pytest.fixture
def robot(monkeypatch):
    monkeypatch.setattr(run_with_fault.rclpy, 'create_node',
                        lambda _: types.SimpleNamespace(create_subscription=lambda *_: None))
    monkeypatch.setattr(run_with_fault, 'ActionClient', lambda *_: None)
    robot = run_with_fault.Robot()
    robot.place, robot.speed_m_s = (1.0, 2.0, math.pi / 2), 0.25
    return robot


# Commands that are run, without running them, where gz answers with this text
@pytest.fixture
def commands(monkeypatch):
    ran = []

    def answer(text):
        def run(command, **_):
            ran.append(command)
            return types.SimpleNamespace(stdout=text, returncode=0)
        monkeypatch.setattr(subprocess, 'run', run)
        return ran
    return answer


def odometry(stamp_s, speed, turning=0.0):
    whole = int(stamp_s)
    make = types.SimpleNamespace
    return make(
        header=make(stamp=make(sec=whole, nanosec=round((stamp_s - whole) * 1e9))),
        pose=make(pose=make(position=make(x=3.0, y=4.0), orientation=make(x=0, y=0, z=0, w=1))),
        twist=make(twist=make(linear=make(x=speed), angular=make(z=turning))))


def test_the_fault_waits_until_the_robot_drives_straight_on(robot, monkeypatch):
    drives = [(0, 0.2), (2, 0.2, 0.5), (3, 0.2), (5, 0.1), (6, 0.2), (8.5, 0.2), (9.5, 0.2),
              (20, 0.2)]
    messages = iter(drives)
    monkeypatch.setattr(run_with_fault.rclpy, 'spin_once',
                        lambda *_, **__: robot._on_odometry(odometry(*next(messages))))
    robot.wait_until_on_its_way()
    # It turned at 2 s and slowed down at 5 s
    assert robot._now == 9.5
    assert robot.place == (3.0, 4.0, 0.0)
    monkeypatch.setattr(run_with_fault, 'PATIENCE_S', 0.0)
    with pytest.raises(RuntimeError, match='did not drive straight on'):
        robot.wait_until_on_its_way()


def test_a_push_puts_the_robot_back(robot, commands):
    ran = commands('data: true')
    run_with_fault.push(robot)
    (command,) = ran
    x, y, z, turn_z, turn_w = map(float, re.findall(r'[xyzw]: ([-\d.e]+)', command[-1]))
    # It faces along y, and is turned by 30 degrees
    assert (x, y) == pytest.approx((1.0, 2.0 - run_with_fault.PUSH_M))
    assert 2 * math.degrees(math.atan2(turn_z, turn_w)) == pytest.approx(120)
    commands('data: false')
    with pytest.raises(RuntimeError, match='did not move the robot'):
        run_with_fault.push(robot)


def test_a_crate_is_put_where_the_robot_drives_along(robot, commands):
    ran = commands('    - ground\n    - crate')
    run_with_fault.crowd(robot)
    command = ran[0]
    # 0.25 m further along y after a second
    assert [float(command[command.index(name) + 1]) for name in ('-x', '-y', '-Y')] == (
        pytest.approx([1.0, 2.25, math.pi / 2]))
    model = ElementTree.fromstring(command[command.index('-string') + 1])
    left = float(model.find('model/link/collision/pose').text.split()[1])
    width = float(model.find('model/link/collision/geometry/box/size').text.split()[1])
    assert left - width / 2 == pytest.approx(0.153 + run_with_fault.CROWDED_M)


def test_a_model_that_gazebo_drops_is_no_fault(robot, commands, monkeypatch):
    monkeypatch.setattr(run_with_fault, 'ADDING_TIMEOUT_S', 0.0)
    commands('    - ground\n    - walls_of_another_name')
    with pytest.raises(RuntimeError, match='dropped the walls'):
        run_with_fault.wall_in(robot)


def test_a_command_without_an_answer_is_no_fault(robot, monkeypatch):
    def hang(command, **_):
        raise subprocess.TimeoutExpired(command, 30)
    monkeypatch.setattr(subprocess, 'run', hang)
    for fault in (run_with_fault.push, run_with_fault.crowd):
        with pytest.raises(RuntimeError):
            fault(robot)
    with pytest.raises(RuntimeError, match='Gazebo did not add the walls in 30.0 s'):
        run_with_fault.wall_in(robot)


# An action server and its goal, whose result can be late
class Answers:

    def __init__(self, robot, monkeypatch, accepted=True, is_late=False):
        self.asked = []
        self.accepted = accepted
        self._is_late = is_late
        self.status = 4
        monkeypatch.setattr(run_with_fault.rclpy, 'spin_until_future_complete',
                            lambda *_, **__: None)
        robot.client = self

    def _answer(self, name, result):
        self.asked.append(name)
        return types.SimpleNamespace(done=lambda: True, result=lambda: result)

    def wait_for_server(self, _):
        return True

    def send_goal_async(self, goal):
        self.goal = goal
        return self._answer('goal', self)

    def get_result_async(self):
        self.asked.append('result')
        # Late means that it only comes once the run was called off
        return types.SimpleNamespace(
            done=lambda: not self._is_late or 'cancel' in self.asked,
            result=lambda: self)

    def cancel_goal_async(self):
        return self._answer('cancel', None)


def test_a_run_is_sent_and_followed(robot, monkeypatch):
    server = Answers(robot, monkeypatch)
    goal = robot.start(['shelf_B4'])
    assert (list(server.goal.shelves), server.goal.laps) == (['shelf_B4'], 1)
    assert robot.finish(goal, 1.0) == 4
    assert server.asked == ['goal', 'result']


def test_a_run_that_takes_too_long_is_called_off(robot, monkeypatch):
    server = Answers(robot, monkeypatch, is_late=True)
    server.status = 5
    assert robot.finish(server, 1.0) == 5
    assert server.asked == ['result', 'cancel']


def test_a_run_that_is_not_taken_is_an_error(robot, monkeypatch):
    Answers(robot, monkeypatch, accepted=False)
    with pytest.raises(RuntimeError, match='did not take the run'):
        robot.start([])
    robot.client.wait_for_server = lambda _: False
    with pytest.raises(RuntimeError, match='no /inspect_shelves server'):
        robot.start([])


def test_the_table_of_incidents_says_what_was_missed():
    metrics = {
        'faults': [{'fault': 'push', 'kind': 'position_jump', 'staged': 3, 'found': 0,
                    'others': {'stuck': 2}, 'mean_after_s': None}],
        'normal': {'minutes': 25.5, 'incidents': {'too_close': 2, 'recovery': 1}},
        's_per_10_minutes': 0.6}
    body = update_readme.incident_body(metrics)
    assert ('| Moved back by 1 m and turned by 30 degrees | Position jump | 3 | 0 | - '
            '| 2 x "Stuck" |') in body
    assert '25.5 minutes without a fault: 1 x "Nav2 recovery", 2 x "Too close". ' in body
    metrics['normal']['incidents'] = {}
    assert 'without a fault: none. ' in update_readme.incident_body(metrics)
