# Unit tests for the runs with staged faults, without a robot

# Start from root:
#   python3 -m pytest eval/tests/test_faults.py

import math
import re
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


def test_the_table_of_incidents_says_what_was_missed():
    metrics = {
        'faults': [{'fault': 'push', 'kind': 'position_jump', 'staged': 3, 'found': 0,
                    'mean_after_s': None}],
        'normal': {'minutes': 25.5, 'incidents': {'too_close': 2, 'recovery': 1}},
        's_per_10_minutes': 0.6}
    body = update_readme.incident_body(metrics)
    assert '| Moved back by 1 m and turned by 30 degrees | Position jump | 3 | 0 | - |' in body
    assert '25.5 minutes without a fault: 1 x "Nav2 recovery", 2 x "Too close". ' in body
    metrics['normal']['incidents'] = {}
    assert 'without a fault: none. ' in update_readme.incident_body(metrics)
