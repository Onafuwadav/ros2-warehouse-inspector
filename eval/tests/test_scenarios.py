# Unit tests for the simulation tests: driving, limits and report, without a robot

# Start from root:
#   python3 -m pytest eval/tests/test_scenarios.py

import io
import json
import os
import re
import subprocess
import sys
import zipfile

import common
import cv2
import draw_laps
import get_main_results
import judge_scenario
import limits
import numpy as np
import pytest
import report_scenarios
from stand_ins import (
    INSPECTION, pose_rows, ROBOT, run_script, run_without_robot, STOPPED, write_commands,
    write_poses, write_table)
import yaml

OK, BLURRY, NAV_FAILED = 0, 2, 4
WORKFLOW = common.REPO_ROOT / '.github' / 'workflows' / 'simulation.yml'
SCRIPT = common.REPO_ROOT / 'eval' / 'run_scenarios.sh'


CHECK = 'eval/limits.py'


def scenarios(folder, *names, **commands):
    return run_without_robot(folder, 'run_scenarios.sh', *names, **commands)


def test_patrols_are_driven_and_judged(tmp_path):
    assert scenarios(tmp_path, 'patrol', 'trained') == (0, [
        CHECK, ROBOT, INSPECTION, 'eval/run_laps.sh 3 patrol_',
        'eval/judge_scenario.py patrol --restarts 0',
        *STOPPED,
        ROBOT + ' controller:=policy', INSPECTION, 'eval/run_laps.sh 3 trained_',
        'eval/judge_scenario.py trained --restarts 0', *STOPPED])


def test_each_lap_that_starts_differently_gets_a_new_robot(tmp_path):
    code, log = scenarios(tmp_path, 'blocked', 'astray')
    assert code == 0
    # A lap that is numbered 01 by the script, after the number of the start
    laps = [line for line in log if 'run_laps' in line]
    assert laps == [f'eval/run_laps.sh 1 {name}_{lap}'
                    for name in ('blocked', 'astray') for lap in (1, 2, 3)]
    log.remove(CHECK)
    crates = [line for line in log if line.startswith('run ros_gz_sim create -world warehouse')]
    assert log[:4] == [ROBOT, INSPECTION, crates[0], 'eval/run_laps.sh 1 blocked_1']
    assert len(crates) == 3
    starts = [line for line in log if 'x_pose' in line]
    assert len(set(starts)) == 3
    spawn = common.load_spawn_pose()
    for start in starts:
        x, y = map(float, re.fullmatch(
            ROBOT + r' x_pose:=(\S+) y_pose:=(\S+) yaw:=\S+', start).groups())
        assert np.hypot(x - spawn['x'], y - spawn['y']) >= judge_scenario.ASTRAY_M


# Its place is worked out from the shelves: the aisle between them, the pairs 1 and 2 and the stops
def test_the_crate_closes_the_aisle_between_two_stops(tmp_path):
    _, log = scenarios(tmp_path, 'blocked')
    crate = log[3]
    assert '<static>true</static>' in crate
    length, width, height = map(float, re.search('<size>(.*?)</size>', crate)[1].split())
    x, y, z = map(float, re.search(r'-x (\S+) -y (\S+) -z (\S+)$', crate).groups())
    aisle = {marker['id']: marker['pose'] for marker in common.load_markers()['markers']}
    # The markers on both sides of the aisle, and what is left between them and the crate
    sides = [aisle[4]['y'], aisle[0]['y']]
    assert sides[0] < y - width / 2 and y + width / 2 < sides[1]
    assert max(y - width / 2 - sides[0], sides[1] - y - width / 2) < 0.2
    # Room for the robot to stop at the markers before and after it
    assert aisle[0]['x'] + 0.3 < x - length / 2 and x + length / 2 < aisle[1]['x'] - 0.3
    assert z == height / 2


def test_only_the_blurred_patrol_is_blurred(tmp_path):
    code, log = scenarios(tmp_path, 'blurred', 'boxes')
    assert code == 0
    assert log[2] == INSPECTION + ' blur_sigma_px:=4.0'
    boxes = log[log.index(ROBOT + ' arm:=true') + 1:]
    assert boxes[:2] == [INSPECTION, 'launch inspector_manipulation manipulation.launch.py']
    assert re.fullmatch(r'eval/run_deliveries\.py --run-id boxes_\S+ --trials 5', boxes[2])


def test_boxes_are_only_ordered_once_the_arm_is_ready(tmp_path):
    ready = '[[ "$1" != *run_deliveries.py ]] || [ -e arm_ready ]'
    assert scenarios(tmp_path, 'boxes', python=ready)[0] == 0


def test_a_broken_limit_shows_after_the_other_scenarios(tmp_path):
    code, log = scenarios(tmp_path, 'patrol', 'trained', python='[ "$2" != patrol ] || exit 3')
    assert code == 1
    assert 'eval/judge_scenario.py trained --restarts 0' in log


@pytest.mark.parametrize('names, commands, code', [
    (['patrol', 'trained'], {'script': 'exit 2'}, 2),
    (['patrol', 'trained'], {'python': '[ $# = 1 ] || exit 2'}, 2),
    # A mistake in the script that judges is not a broken limit
    (['patrol', 'trained'], {'python': '[ $# = 1 ] || exit 1'}, 1),
    (['boxes', 'trained'], {'python': '[[ "$1" != *run_deliveries.py ]]'}, 1)])
def test_a_scenario_that_cannot_be_driven_ends_the_test(tmp_path, names, commands, code):
    ended, log = scenarios(tmp_path, *names, **commands)
    assert ended == code
    assert log[-1] == 'stop navigation.launch.py'
    assert not any('trained' in line for line in log)


def test_nothing_is_driven_without_the_crate(tmp_path):
    (tmp_path / 'no_crate').touch()
    code, log = scenarios(tmp_path, 'blocked')
    assert code == 1
    assert not any('run_laps' in line for line in log)


def test_nav2_that_hangs_is_started_again(tmp_path, capfd):
    (tmp_path / 'hangs').write_text('2')
    code, log = scenarios(tmp_path, 'patrol', 'trained')
    assert code == 0
    start = [ROBOT, 'stop navigation.launch.py']
    assert log[:7] == [CHECK, *start, *start, ROBOT, INSPECTION]
    # What the robot said before it was stopped is shown each time
    assert capfd.readouterr().err.count('navigation.launch.py loaded') == 2
    assert 'eval/judge_scenario.py patrol --restarts 2' in log
    assert 'eval/judge_scenario.py trained --restarts 0' in log


def test_nav2_that_never_starts_is_given_up(tmp_path):
    (tmp_path / 'hangs').write_text('9')
    code, log = scenarios(tmp_path, 'patrol')
    assert (code, log) == (1, [CHECK, *[ROBOT, 'stop navigation.launch.py'] * 3])
    # Less often than other nodes, since each time may take 10 s
    assert len((tmp_path / 'asked').read_text().split()) == 3 * 60


@pytest.mark.parametrize('state, python', [
    ('other_robot', ''), ('fine', '[ "$1" != eval/limits.py ]')])
def test_nothing_is_driven_if_the_test_cannot_work(tmp_path, state, python):
    (tmp_path / state).touch()
    code, log = scenarios(tmp_path, 'patrol', python=python)
    assert code == 1
    assert not any('launch' in line for line in log)


def test_old_results_do_not_stand_in_for_a_scenario_that_failed(tmp_path):
    results = tmp_path / 'eval' / 'runs' / 'scenarios'
    results.mkdir(parents=True)
    for name in ('patrol.json', 'patrol.png', 'boxes.json'):
        (results / name).touch()
    write_commands(tmp_path, {'ros2': '[ "$1" = pkg ]', 'python3': ''})
    assert run_script(tmp_path, 'run_scenarios.sh', 'boxes', 'patrols') == 1
    assert len(list(results.iterdir())) == 3
    # The robot cannot start, since nothing answers
    write_commands(tmp_path, {'ros2': '[ "$1" != launch ]', 'sleep': ''})
    assert run_script(tmp_path, 'run_scenarios.sh', 'patrol') == 1
    assert [path.name for path in results.iterdir()] == ['boxes.json']


def test_every_scenario_has_limits_and_runs_on_github():
    names = list(limits.load_limits())
    jobs = yaml.safe_load(WORKFLOW.read_text())['jobs']
    assert jobs['drive']['strategy']['matrix']['scenario'] == names
    script = SCRIPT.read_text()
    assert f"SCENARIOS=({' '.join(names)})" in script
    assert f"    {' | '.join(names)}) ;;" in script
    assert f'LAPS={judge_scenario.LAPS}\n' in script
    # A check that is skipped counts as passed on GitHub
    assert jobs['result']['if'] == 'always()'
    assert 'if' not in jobs['changes']


@pytest.mark.parametrize('value, limit, kept', [
    (3, {'at_most': 3}, True), (3.01, {'at_most': 3}, False),
    (97, {'at_least': 97}, True), (96.99, {'at_least': 97}, False),
    (0, {'at_most': 0}, True), (None, {'at_most': 3}, False), (None, {'at_least': 0}, False)])
def test_limits_count_as_kept_at_their_value(value, limit, kept):
    assert limits.is_kept(value, limit) == kept


@pytest.mark.parametrize('limit, reason', [
    ('lap: {at_most: 3}', 'no metric lap'), ('knocked: {at_most: 3}', 'no metric knocked'),
    ('lap_s: {below: 3}', 'at_least or at_most'),
    ('lap_s: {at_least: 1, at_most: 3}', 'at_least or at_most'), ('lap_s: {}', 'at_least'),
    ('lap_s: 3', 'at_least'), ('lap_s: {at_most: "3"}', 'not a number'),
    ('lap_s: {at_most: }', 'not a number'), ('lap_s: {at_most: .nan}', 'not a number'),
    ('lap_s: {at_most: true}', 'not a number'), ('{}', 'no limits')])
def test_limits_with_a_typing_error_are_refused(tmp_path, limit, reason):
    path = tmp_path / 'limits.yaml'
    path.write_text(f'patrol:\n  title: Patrol\n  limits:\n    {limit}\n')
    with pytest.raises(ValueError, match=reason):
        limits.load_limits(path)


@pytest.mark.parametrize('text, reason', [
    ('', 'no scenarios'), ('{}', 'no scenarios'), ('patrol:', 'patrol has no title'),
    ('patrol: {limits: {lap_s: {at_most: 3}}}', 'patrol has no title'),
    ('patrol: {title: Patrol}', 'patrol has no limits'),
    ('boxes: {title: Boxes, limits: {lap_s: {at_most: 3}}}', 'boxes has no metric lap_s')])
def test_limits_with_a_missing_part_are_refused(tmp_path, text, reason):
    path = tmp_path / 'limits.yaml'
    path.write_text(text)
    with pytest.raises(ValueError, match=reason):
        limits.load_limits(path)


# YAML takes the last one of two keys with the same name, without a word
def test_no_limit_is_set_twice():
    def check(node):
        if isinstance(node, yaml.MappingNode):
            keys = [key.value for key, _ in node.value]
            assert len(keys) == len(set(keys)), keys
            for _, value in node.value:
                check(value)
    check(yaml.compose(limits.LIMITS.read_text()))


# folder, status of each stop from the first on, rooms (m) and driver -> lap with Nav2 2 cm off
# The first stop ends after 2 s, and each other one some time (s) after the one before
def write_lap(run, statuses, rooms=(0.5,), marker_error='0.03', driver='nav2', step=4):
    write_poses(run, 0.02, driver)
    ids = [waypoint['marker_id'] for waypoint in common.load_waypoints()]
    write_table(
        run, 'inspection_results',
        ('stamp', 'expected_id', 'status', 'dwell_s', 'position_error_m'),
        [{'stamp': 2 + step * i, 'expected_id': ids[i], 'status': status, 'dwell_s': 0.5,
          'position_error_m': marker_error if status == OK else '-1.0'}
         for i, status in enumerate(statuses)])
    write_table(run, 'room', ('stamp', 'room_m'),
                [{'stamp': 3 * i, 'room_m': room} for i, room in enumerate(rooms)])


def test_metrics_of_a_lap(tmp_path):
    write_lap(tmp_path / 'patrol_01', [OK] * 13 + [BLURRY, NAV_FAILED], (0.3, 0.005, 0.0))
    # 7 cm beside the true pose at first, and 1 cm at the end
    write_table(tmp_path / 'patrol_01', 'nav2_pose', ('stamp', 'x', 'y', 'yaw'),
                pose_rows((0, 0, 0.07, 0), (10, 2, 0.01, 0)))
    metrics = judge_scenario.lap_metrics(
        tmp_path / 'patrol_01', 16, common.load_spawn_pose())
    assert metrics == {
        'finished_pct': 100, 'stops_pct': 87.5, 'read_pct': 81.25, 'blurry_pct': 6.25,
        'lap_s': 56.0, 'collisions': 2, 'least_room_cm': 0.0,
        'pose_error_cm': 5.0, 'end_error_cm': 1.0,
        'marker_error_cm': pytest.approx(3.0)}


def test_metrics_of_a_lap_that_ended_early(tmp_path):
    write_lap(tmp_path / 'unfinished_patrol_01', [], ())
    metrics = judge_scenario.lap_metrics(
        tmp_path / 'unfinished_patrol_01', 16, common.load_spawn_pose())
    assert (metrics['finished_pct'], metrics['stops_pct']) == (0, 0)
    assert [metrics[name] for name in (
        'lap_s', 'collisions', 'least_room_cm', 'marker_error_cm')] == [None] * 4


# runs folder, scenario and options -> exit code of eval/judge_scenario.py and what it wrote
def judge(runs_dir, name, monkeypatch, *options):
    monkeypatch.setattr(sys, 'argv', [
        'judge_scenario.py', name, '--runs-dir', str(runs_dir), *options])
    with pytest.raises(SystemExit) as end:
        judge_scenario.main()
    out = runs_dir / 'scenarios' / f'{name}.json'
    return end.value.code, json.loads(out.read_text()) if out.exists() else None


def test_a_good_patrol_keeps_its_limits(tmp_path, monkeypatch, capsys):
    for lap in (1, 2, 3):
        write_lap(tmp_path / f'patrol_0{lap}', [OK] * 16, step=2 * lap)
    code, result = judge(tmp_path, 'patrol', monkeypatch, '--restarts', '2')
    assert (code, result['broken'], result['nav2_restarts']) == (0, [], 2)
    assert result['metrics']['lap_s'] == {'value': 60.0, 'each': [30.0, 60.0, 90.0]}
    assert 'Time per lap: 60 s (30 to 90) (at most' in capsys.readouterr().out
    assert cv2.imread(str(tmp_path / 'scenarios' / 'patrol.png')) is not None


def test_one_bad_lap_breaks_the_limits(tmp_path, monkeypatch, capsys):
    write_lap(tmp_path / 'patrol_01', [OK] * 16, marker_error='0.01')
    write_lap(tmp_path / 'patrol_02', [OK] * 16, (0.5, 0.0), marker_error='0.03')
    write_lap(tmp_path / 'unfinished_patrol_03', [OK] * 4)
    code, result = judge(tmp_path, 'patrol', monkeypatch)
    assert (code, result['broken']) == (
        3, ['finished_pct', 'stops_pct', 'read_pct', 'collisions'])
    assert result['metrics']['stops_pct'] == {'value': 75.0, 'each': [100.0, 100.0, 25.0]}
    assert result['metrics']['lap_s'] == {'value': 60.0, 'each': [60.0, 60.0, None]}
    assert result['metrics']['marker_error_cm']['value'] == pytest.approx(2.33)
    assert 'BROKEN Collisions: 1 (at most 0)' in capsys.readouterr().out


def test_a_lap_that_ends_after_its_last_stop_is_not_finished(tmp_path, monkeypatch):
    for name in ('patrol_01', 'patrol_02', 'unfinished_patrol_03'):
        write_lap(tmp_path / name, [OK] * 16)
    code, result = judge(tmp_path, 'patrol', monkeypatch)
    assert (code, result['broken']) == (3, ['finished_pct'])


@pytest.mark.parametrize('name, driver, reason', [
    ('trained', 'nav2', 'driven by Nav2'), ('trained', 'reinforcement', None),
    ('patrol', 'reinforcement', 'not driven by Nav2'),
    # Every lap that is written here starts at the usual place
    ('astray', 'nav2', 'started at the usual place')])
def test_laps_of_another_scenario_are_refused(
        tmp_path, monkeypatch, capsys, name, driver, reason):
    for lap in (1, 2, 3):
        write_lap(tmp_path / f'{name}_0{lap}', [OK] * 16, driver=driver)
    code, result = judge(tmp_path, name, monkeypatch)
    assert (code, result is None) == ((2, True) if reason else (0, False))
    assert (reason or '') in capsys.readouterr().err


def test_a_lap_without_laser_scans_is_refused(tmp_path, monkeypatch, capsys):
    for lap, rooms in ((1, (0.5,)), (2, ()), (3, (0.5,))):
        write_lap(tmp_path / f'patrol_0{lap}', [OK] * 16, rooms)
    assert judge(tmp_path, 'patrol', monkeypatch) == (2, None)
    assert 'patrol_02 has no laser scans' in capsys.readouterr().err


def test_the_worst_lap_counts_for_room_and_end_error():
    laps = [{'least_room_cm': 9, 'end_error_cm': 1, 'collisions': 1},
            {'least_room_cm': 7, 'end_error_cm': 3, 'collisions': 1}]
    assert [result['value'] for result in judge_scenario.summarise(laps).values()] == [7, 3, 2]


@pytest.mark.parametrize('name, reason', [('patrol', 'has 0 laps'), ('boxes', 'no deliveries')])
def test_nothing_to_judge(tmp_path, monkeypatch, capsys, name, reason):
    assert judge(tmp_path, name, monkeypatch) == (2, None)
    assert reason in capsys.readouterr().err


def test_deliveries_are_judged_by_the_newest_run(tmp_path, monkeypatch):
    scenario = {'boxes': {'title': 'Boxes', 'limits': {
        'delivered_pct': {'at_least': 100}, 'delivery_s': {'at_most': 100},
        'slot_error_cm': {'at_most': 2.5}, 'knocked': {'at_most': 0}}}}
    monkeypatch.setattr(judge_scenario, 'load_limits', lambda: scenario)
    fields = ('succeeded', 'slot_error_m', 'knocked', 'picked', 'pick_attempts', 'duration_s')
    good = dict(zip(fields, ('1', '0.01', '0', '1', '1', '100')))
    bad = {**good, 'succeeded': '0', 'slot_error_m': '', 'knocked': '2', 'pick_attempts': '0'}
    # Grasped at the second try, knocked a box as well, and is just over the limit for the slot
    late = {**good, 'pick_attempts': '2', 'knocked': '1', 'slot_error_m': '0.040042'}
    for age, (name, rows) in enumerate((
            ('boxes_2', [bad, bad]), ('boxes_1', [good, bad, late]), ('deliveries_1', [good]))):
        write_table(tmp_path / name, 'deliveries', fields, rows)
        os.utime(tmp_path / name / 'deliveries.csv', (age, age))
    code, result = judge(tmp_path, 'boxes', monkeypatch)
    assert (code, result['broken']) == (
        3, ['delivered_pct', 'slot_error_cm', 'knocked'])
    assert result['metrics'] == {
        'delivered_pct': {'value': 66.67, 'each': [100, 0, 100]},
        'first_grasp_pct': {'value': 50, 'each': [100, None, 0]},
        'delivery_s': {'value': 100, 'each': [100, None, 100]},
        # 2.5021, which is only rounded after it was compared
        'slot_error_cm': {'value': 2.5, 'each': [1, None, 4]},
        'knocked': {'value': 3, 'each': [0, 2, 1]}}


# Path, missed stop and touch are looked up where the map says they are, 4 pixels to a map pixel
def test_picture_shows_the_path_missed_stops_and_touches(tmp_path):
    spawn, waypoints = common.load_spawn_pose(), common.load_waypoints()
    write_lap(tmp_path / 'lap_01', [NAV_FAILED, OK], (0.5, 0.5, 0.0))
    draw_laps.draw_laps([tmp_path / 'lap_01'], waypoints[:2], spawn, tmp_path / 'laps.png')
    picture = cv2.imread(str(tmp_path / 'laps.png'))
    info = yaml.safe_load(draw_laps.MAP.read_text())

    def colour_at(x, y):
        left, bottom, _ = info['origin']
        column, row = (round(4 * length / info['resolution']) for length in (x - left, y - bottom))
        return picture[len(picture) - row, column].tolist()

    # The lap goes from the start 2 m straight ahead in 10 s, and touches something after 6 s
    assert colour_at(0.6, 0.0) == list(draw_laps.COLOURS[0])
    assert colour_at(1.2, 0.0) == list(draw_laps.BAD)
    assert colour_at(0.6, 0.5) == [254, 254, 254]
    # On the rings with a radius of 14 pixels, at the side away from the other stop
    (missed, reached), ring = waypoints[:2], 14 / 4 * info['resolution']
    assert colour_at(missed['x'], missed['y'] + ring) == list(draw_laps.BAD)
    assert colour_at(reached['x'], reached['y'] - ring) == list(draw_laps.GOOD)


# The map turns with the spawn pose, which is not turned in this warehouse
def test_picture_turns_with_the_spawn_pose():
    spawn = {'x': 1.0, 'y': 2.0, 'yaw': np.pi / 2}
    floor = draw_laps.Floor(spawn)
    places = [common.map_to_world(x, y, 0.0, spawn)[:2] for x, y in ((0, 0), (1, 0), (0, 1))]
    start, ahead, left = floor.pixels(places)
    assert (ahead - start).tolist() == [80, 0]
    assert (left - start).tolist() == [0, -80]


def test_a_stop_missed_in_any_lap_is_red(tmp_path):
    waypoints = common.load_waypoints()[:2]
    write_lap(tmp_path / 'lap_01', [NAV_FAILED, OK])
    write_lap(tmp_path / 'lap_02', [OK, OK])
    # The laps have the same path, so the last one is on top
    pictures = []
    for laps in (['lap_01', 'lap_02'], ['lap_02', 'lap_02']):
        draw_laps.draw_laps([tmp_path / lap for lap in laps], waypoints,
                            common.load_spawn_pose(), tmp_path / 'laps.png')
        pictures.append((cv2.imread(str(tmp_path / 'laps.png')) == draw_laps.BAD).all(axis=2))
    assert pictures[0].any() and not pictures[1].any()
    picture = cv2.imread(str(tmp_path / 'laps.png'))
    assert (picture == draw_laps.COLOURS[1]).all(axis=2).any()
    assert not (picture == draw_laps.COLOURS[0]).all(axis=2).any()


def test_picture_that_cannot_be_drawn_is_an_error(tmp_path, monkeypatch):
    write_lap(tmp_path / 'lap_01', [OK])
    lap = [[tmp_path / 'lap_01'], common.load_waypoints(), common.load_spawn_pose()]
    with pytest.raises(OSError, match='cannot write laps.png'):
        draw_laps.draw_laps(*lap, tmp_path / 'missing' / 'laps.png')
    (tmp_path / 'map.yaml').write_text('image: gone.pgm')
    monkeypatch.setattr(draw_laps, 'MAP', tmp_path / 'map.yaml')
    with pytest.raises(OSError, match='cannot read gone.pgm'):
        draw_laps.draw_laps(*lap, tmp_path / 'laps.png')


# metric, its value in each lap, commit and broken limits -> result of judge_scenario.py
def result_with(metric, each, sha='abc1234', broken=()):
    measured = [value for value in each if value is not None]
    return {'meta': {'git_sha': sha}, 'broken': list(broken), 'nav2_restarts': 0,
            'metrics': {metric: {'value': float(np.mean(measured)), 'each': each}}}


SCENARIOS = {
    'patrol': {'title': 'Patrol', 'limits': {'lap_s': {'at_most': 300}}},
    'boxes': {'title': 'Boxes', 'limits': {'delivery_s': {'at_most': 200}}}}


def test_report_of_a_test_that_passed():
    results = {'patrol': result_with('lap_s', [270.0, None, 290.0]),
               'boxes': result_with('delivery_s', [100.0])}
    text, passed = report_scenarios.report(SCENARIOS, results, [])
    assert passed
    assert 'all 2 scenarios passed' in text
    assert '| ✅ | Patrol | Time per lap | 280 s (270 to 290) |  | at most 300 s |' in text
    assert '| ✅ | Boxes | Time per delivery | 100 s |  | at most 200 s |' in text
    # There is nothing to compare with yet
    assert 'mermaid' not in text
    assert 'Nav2 did not start' not in text
    results['patrol']['nav2_restarts'] = 1
    text, passed = report_scenarios.report(SCENARIOS, results, [])
    assert passed
    assert 'Nav2 did not start at the first try in: Patrol' in text


def test_report_names_what_failed_next_to_main():
    results = {'patrol': result_with('lap_s', [310.0], broken=['lap_s'])}
    history = [{'patrol': result_with('lap_s', [250.0], 'old')},
               {'patrol': result_with('lap_s', [260.0], 'new')}]
    text, passed = report_scenarios.report(SCENARIOS, results, history)
    assert not passed
    assert '2 of 2 scenarios failed' in text
    assert '| ❌ | Patrol | Time per lap | 310 s | 260 s | at most 300 s |' in text
    assert '| ❌ | Boxes | could not be driven | | | |' in text
    assert 'x-axis ["old", "new", "this version"]' in text
    assert 'bar [250, 260, 310]' in text
    assert 'y-axis "s" 0 --> 372' in text
    assert 'bar [260, 310]' in report_scenarios.report(SCENARIOS, results, history[1:])[0]
    # Main may still have a scenario that is gone here
    boxes = {'boxes': SCENARIOS['boxes']}
    assert 'mermaid' not in report_scenarios.report(boxes, {}, history)[0]


def test_report_is_read_from_the_folders(tmp_path, monkeypatch, capsys):
    scenario = {'patrol': SCENARIOS['patrol']}
    monkeypatch.setattr(report_scenarios, 'load_limits', lambda: scenario)
    for name, value in (('now', 280.0), ('01', 200.0), ('02', 210.0)):
        (tmp_path / name).mkdir()
        (tmp_path / name / 'patrol.json').write_text(json.dumps(result_with('lap_s', [value])))
    now, *history = (str(tmp_path / name) for name in ('now', '01', '02'))
    monkeypatch.setattr(sys, 'argv', ['report_scenarios.py', now, '--main', *history])
    with pytest.raises(SystemExit) as end:
        report_scenarios.main()
    assert end.value.code == 0
    assert '| 280 s | 210 s |' in capsys.readouterr().out
    # Results of main that cannot be read only leave their place
    for text in ('{', '{"metrics": {}}', '[]'):
        (tmp_path / '02' / 'patrol.json').write_text(text)
        with pytest.raises(SystemExit) as end:
            report_scenarios.main()
        output = capsys.readouterr()
        assert (end.value.code, 'left out 02' in output.err) == (0, True)
        assert '| 280 s | 200 s |' in output.out
    # Without a result the check may not pass
    (tmp_path / 'now' / 'patrol.json').unlink()
    with pytest.raises(SystemExit) as end:
        report_scenarios.main()
    assert end.value.code == 1


# Runs of main from new to old, and the artifacts of each as id and if GitHub has deleted it
RUNS = {25: [], 24: [(4, False)], 23: [], 22: [(1, True)], 21: [(3, False), (2, False)]}


# path below the repo in GitHub's API -> its answer, where a zip holds the address it came from
def github(path):
    if path.startswith('actions/workflows/simulation.yml/runs?branch=main&event=push&per_page='):
        count = int(path.rsplit('=', 1)[1])
        return json.dumps({'workflow_runs': [{'id': run} for run in RUNS][:count]}).encode()
    if '/zip' not in path:
        run, name = re.fullmatch(r'actions/runs/(\d+)/artifacts\?name=(.*)', path).groups()
        assert f'name: {name}\n' in WORKFLOW.read_text()
        return json.dumps({'artifacts': [
            {'id': number, 'expired': expired} for number, expired in RUNS[int(run)]]}).encode()
    archive = io.BytesIO()
    with zipfile.ZipFile(archive, 'w') as f:
        f.writestr('patrol.json', path)
    return archive.getvalue()


@pytest.mark.parametrize('count, found', [(1, {'01': 4}), (3, {'01': 4}), (4, {'01': 3, '02': 4})])
def test_results_of_main_come_from_old_to_new(tmp_path, monkeypatch, capsys, count, found):
    monkeypatch.setattr(get_main_results, 'ask_github', github)
    # The run that asks is one of main itself
    monkeypatch.setenv('GITHUB_RUN_ID', '25')
    monkeypatch.setattr(sys, 'argv', [
        'get_main_results.py', str(tmp_path / 'history'), '--count', str(count)])
    get_main_results.main()
    assert {path.parent.name: path.read_text() for path in tmp_path.glob('history/*/*')} == {
        folder: f'actions/artifacts/{number}/zip' for folder, number in found.items()}
    assert f'got {len(found)} earlier results' in capsys.readouterr().out


@pytest.mark.parametrize('count', ['0', '100'])
def test_number_of_earlier_results_is_checked(monkeypatch, capsys, count):
    monkeypatch.setattr(sys, 'argv', ['get_main_results.py', 'history', '--count', count])
    with pytest.raises(SystemExit):
        get_main_results.main()
    assert 'from 1 to 99' in capsys.readouterr().err


def test_no_earlier_results_when_github_refuses(tmp_path, monkeypatch):
    write_commands(tmp_path, {'gh': 'echo "$*"; [ "$2" != repos/me/robot/refused ]'})
    monkeypatch.setenv('PATH', f"{tmp_path}:{os.environ['PATH']}")
    monkeypatch.setenv('GH_REPO', 'me/robot')
    assert get_main_results.ask_github('fine') == b'api repos/me/robot/fine\n'
    with pytest.raises(subprocess.CalledProcessError):
        get_main_results.ask_github('refused')


# name of a step in simulation.yml, folder, commands that stand in and variables
# -> its exit code and output, run from the folder like GitHub does
def run_step(name, folder, commands, **variables):
    steps = [step for job in yaml.safe_load(WORKFLOW.read_text())['jobs'].values()
             for step in job['steps']]
    script, = (step['run'] for step in steps if step.get('name') == name)
    write_commands(folder, commands)
    ended = subprocess.run(
        ['bash', '-e', '-o', 'pipefail', '-c', script], cwd=folder, capture_output=True, text=True,
        env={'PATH': f"{folder}:{os.environ['PATH']}", 'GH_REPO': 'me/robot', 'PR': '7',
             'RUN_URL': 'https://run', 'GITHUB_OUTPUT': 'output', 'GITHUB_STEP_SUMMARY': 'summary',
             **variables}, check=False)
    return ended.returncode, ended.stdout


# What git says about the change is given by its exit code: 0 is none, 1 some, and 128 an error
@pytest.mark.parametrize('event, code, robot', [
    ('pull_request', 0, 'false'), ('pull_request', 1, 'true'), ('pull_request', 128, 'true'),
    ('push', 0, 'true')])
def test_the_robot_is_driven_unless_it_did_not_change(tmp_path, event, code, robot):
    git = f'echo "$*" > asked; exit {code}'
    assert run_step('Look for changes to the robot', tmp_path, {'git': git}, EVENT=event)[0] == 0
    assert (tmp_path / 'output').read_text() == f'robot={robot}\n'
    if event == 'pull_request':
        asked = (tmp_path / 'asked').read_text().split()
        assert asked[:5] == ['diff', '--quiet', 'HEAD^1', 'HEAD', '--']
        assert {'ros2_ws', 'eval'} <= set(asked[5:])


@pytest.mark.parametrize('python, git, drive, code, says', [
    ('echo fine', '', 'success', 0, ['fine']),
    ('echo bad; exit 1', '', 'failure', 1, ['bad', 'the check fails']),
    ('exit 1', '', 'success', 1, ['could not be written']),
    ('echo fine', 'echo eval/limits.yaml', 'success', 0, ['fine', 'changes the limits'])])
def test_the_report_decides_the_check(tmp_path, python, git, drive, code, says):
    ended, printed = run_step('Report', tmp_path, {'python3': python, 'git': git},
                              EVENT='pull_request', DRIVE=drive)
    report = (tmp_path / 'report.md').read_text()
    assert (ended, printed) == (code, report)
    assert (tmp_path / 'summary').read_text() == report
    for text in ('fine', 'bad', 'the check fails', 'could not be written', 'changes the limits'):
        assert (text in report) == (text in says)


def test_a_scenario_that_did_not_end_well_fails_the_check(tmp_path):
    code, _ = run_step('Fail unless every scenario ended well', tmp_path, {}, DRIVE='cancelled')
    assert code == 1
    result = yaml.safe_load(WORKFLOW.read_text())['jobs']['result']
    assert result['needs'] == ['changes', 'drive']
    step, = (step for step in result['steps'] if step.get('name', '').startswith('Fail unless'))
    assert step['if'] == ("always() && env.NOTHING_TO_DRIVE == 'false' "
                          "&& needs.drive.result != 'success'")


# comments: what GitHub finds of ours on the pull request, one id per line
@pytest.mark.parametrize('nothing, comments, wrote', [
    ('false', '', 'api repos/me/robot/issues/7/comments'),
    ('false', '12', 'api -X PATCH repos/me/robot/issues/comments/12'),
    ('false', '12\n13', 'api -X PATCH repos/me/robot/issues/comments/12'),
    ('true', '12', 'api -X PATCH repos/me/robot/issues/comments/12'), ('true', '', None)])
def test_one_comment_is_kept_up_to_date(tmp_path, nothing, comments, wrote):
    (tmp_path / 'report.md').write_text('the report\n')
    gh = f'if [ "$2" = --paginate ]; then printf "{comments}"; else echo "$*" >> wrote; fi'
    code, _ = run_step('Comment on the pull request', tmp_path, {'gh': gh},
                       NOTHING_TO_DRIVE=nothing)
    assert code == 0
    log = tmp_path / 'wrote'
    assert (log.read_text() if log.exists() else None) == (
        wrote and f'{wrote} -F body=@comment.md --silent\n')
    comment = (tmp_path / 'comment.md').read_text()
    assert comment.startswith('<!-- simulation result -->\nthe report\n')
    # A run that drove nothing keeps nothing
    assert ('https://run' in comment) == (nothing == 'false')
