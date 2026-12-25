# Unit tests for the eval maths, on hand-made rows with results worked out by hand

# Start from root:
#   python3 -m pytest eval/tests

import json
import math
import os
import pathlib
import re
import signal
import subprocess
import sys
import time
import types

import capture_frames
import common
import compare_controllers
import cv2
import delivery_success
import detection_rate
import focus_vs_blur
from geometry_msgs.msg import TransformStamped
from inspector_interfaces.action import MoveBox
from inspector_interfaces.msg import (
    FocusScore, InspectionResult, MarkerDetection, MarkerDetectionArray)
import localization_error
from nav_msgs.msg import Odometry
import nav_success
import numpy as np
import perception_latency
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
import record_run
import run_deliveries
from sensor_msgs.msg import LaserScan
from stand_ins import (
    INSPECTION, pose_rows, ROBOT, run_script, run_without_robot, STOPPED, write_commands,
    write_poses, write_table)
import update_readme


# Marker reader for DICT_4X4_50 that ignores markers with a side below min_side_px
def make_reader(min_side_px):
    return focus_vs_blur.MarkerReader('DICT_4X4_50', {
        'threshold_window_min_px': 7, 'threshold_window_step_px': 8,
        'min_marker_side_px': min_side_px})


def frame(sigma, score, read):
    return {'sigma_px': sigma, 'tenengrad': score, 'marker_read': read}


def inspection(status, error='-1.0'):
    return {'status': str(status), 'position_error_m': error}


@pytest.mark.parametrize('count, percent, expected', [
    (1, 95, 1), (20, 95, 19), (30, 95, 29), (100, 95, 95), (10, 100, 10), (10, 0, 1)])
def test_percentile_is_nearest_rank(count, percent, expected):
    # Samples are 1..count in reverse, so the k-th smallest is k
    assert perception_latency.percentile(list(range(count, 0, -1)), percent) == expected


def test_stage_stats():
    stats = perception_latency.stage_stats('x', [1.0, 3.0, 20.0], 100.0)
    assert (stats['frames'], stats['mean_ms'], stats['p95_ms']) == (3, 8.0, 20.0)
    assert stats['p95_budget_pct'] == 20.0
    assert perception_latency.stage_stats('x', [], 100.0)['mean_ms'] is None


def test_focus_summary_and_threshold():
    rows = [frame(0.0, 900.0, 1), frame(0.0, 1600.0, 1),
            frame(2.0, 500.0, 1), frame(2.0, 300.0, 1),
            frame(4.0, 100.0, 0), frame(4.0, 60.0, 1)]
    levels = focus_vs_blur.summarise(rows, 400.0)
    assert [lv['blurry_pct'] for lv in levels] == [0.0, 50.0, 100.0]
    assert [lv['read_pct'] for lv in levels] == [100.0, 100.0, 50.0]
    # sqrt(900 * 100) = 300, between the weakest sharp frame and the strongest failing level
    assert focus_vs_blur.suggest_threshold(levels) == 300.0


def test_no_threshold_when_scores_overlap_or_nothing_fails():
    overlap = focus_vs_blur.summarise([frame(0.0, 100.0, 1), frame(4.0, 200.0, 0)], 50.0)
    assert focus_vs_blur.suggest_threshold(overlap) is None
    all_read = focus_vs_blur.summarise([frame(0.0, 100.0, 1), frame(4.0, 20.0, 1)], 50.0)
    assert focus_vs_blur.suggest_threshold(all_read) is None


def test_captured_frame_names_carry_the_marker_id():
    name = capture_frames.frame_name({'shelf': 'shelf_A1', 'side': 'aisle', 'marker_id': 12}, 3)
    assert focus_vs_blur.FRAME_NAME.match(name)['marker_id'] == '12'
    assert focus_vs_blur.FRAME_NAME.match('shelf_A1_aisle.png') is None


# White 300x300 frame with ArUco marker 7 drawn 60 px wide in the middle
def marker_frame():
    frame = np.full((300, 300, 3), 255, dtype=np.uint8)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    marker = cv2.aruco.drawMarker(dictionary, 7, 60)
    frame[120:180, 120:180] = marker[:, :, None]
    return frame


def test_marker_read_checks_id_and_size():
    gray = marker_frame()[:, :, 0]
    assert make_reader(50.0).reads(gray, 7)
    assert not make_reader(70.0).reads(gray, 7)
    assert not make_reader(50.0).reads(gray, 8)
    assert not make_reader(1.0).reads(np.full((300, 300), 255, np.uint8), 7)


def test_score_frames_loses_sharpness_and_marker_with_blur(tmp_path):
    path = tmp_path / 'shelf_A1_aisle_7_0.png'
    cv2.imwrite(str(path), marker_frame())
    rows = focus_vs_blur.score_frames([path], make_reader(12.0))
    assert [r['sigma_px'] for r in rows] == focus_vs_blur.SIGMAS_PX
    scores = [r['tenengrad'] for r in rows]
    assert scores == sorted(scores, reverse=True)
    # Marker cells are 60 / 6 = 10 px wide, so a blur of 8 px mixes each one with its neighbours
    assert (rows[0]['marker_read'], rows[-1]['marker_read']) == (1, 0)


@pytest.mark.parametrize('name', ['shelf_A1_aisle_7_0.png', 'no_marker_id.png'])
def test_unusable_frame_stops_the_script(tmp_path, name):
    # Not an image, so the first name fails on its content and the second on its name
    path = tmp_path / name
    path.write_text('x')
    with pytest.raises(SystemExit):
        focus_vs_blur.score_frames([path], make_reader(12.0))


def test_detection_percentages_leave_out_failed_navigation():
    rows = [inspection(0, '0.02'), inspection(0, '0.06'), inspection(2), inspection(1),
            inspection(4)]
    level = detection_rate.summarise(2.0, 1, rows)
    assert (level['inspections'], level['reached'], level['nav_failed']) == (5, 4, 1)
    assert (level['ok_pct'], level['blurry_pct'], level['missing_pct']) == (50.0, 25.0, 25.0)
    assert level['mean_position_error_cm'] == 4.0
    assert level['worst_position_error_cm'] == 6.0


def test_detection_with_nothing_measured():
    level = detection_rate.summarise(8.0, 1, [inspection(4)])
    assert level['ok_pct'] is None
    assert level['mean_position_error_cm'] is None


def test_unknown_status_is_an_error():
    with pytest.raises(KeyError):
        detection_rate.summarise(0.0, 1, [inspection(9)])


def test_group_runs_by_blur_level(tmp_path):
    for name in ('blur0_01', 'blur0_02', 'blur2.5_1', 'lap01', 'blur_1'):
        write_table(tmp_path / name, 'inspection_results', ['status'], [{'status': 0}])
    # A lap that recorded nothing and a folder that is no recording at all
    write_table(tmp_path / 'blur4_1', 'inspection_results', ['status'])
    (tmp_path / 'blur6_1').mkdir()
    groups = detection_rate.group_runs(tmp_path)
    assert {sigma: len(runs) for sigma, runs in groups.items()} == {0.0: 2, 2.5: 1}
    assert detection_rate.group_runs(tmp_path / 'missing') == {}


def test_latest_runs_go_by_time_written(tmp_path):
    for age_s, name in ((10, 'lap03'), (30, 'lap02'), (20, 'lap01')):
        write_table(tmp_path / name, 'focus', ['stamp'], [{'stamp': 1.0}])
        os.utime(tmp_path / name / 'focus.csv', (1000 - age_s, 1000 - age_s))
    write_table(tmp_path / 'lap04', 'focus', ['stamp'])
    names = [run.name for run in common.latest_runs(2, 'focus', 'lap', tmp_path)]
    assert names == ['lap01', 'lap03']
    write_table(tmp_path / 'unfinished_lap05', 'focus', ['stamp'], [{'stamp': 1.0}])
    assert len(common.latest_runs(9, 'focus', '', tmp_path)) == 3
    with pytest.raises(ValueError):
        common.latest_runs(0, 'focus', 'lap', tmp_path)


def test_result_without_rows_removes_the_old_table(tmp_path, monkeypatch):
    monkeypatch.setattr(common, 'RESULTS_DIR', tmp_path)
    common.write_result('x', {}, {}, [{'a': 1}])
    assert common.read_csv(tmp_path / 'x.csv') == [{'a': '1'}]
    common.write_result('x', {}, {})
    assert not (tmp_path / 'x.csv').exists()


def summary_results():
    def controller(name, lap_s, unfinished_laps):
        return {'controller': name, 'mean_lap_s': lap_s, 'unfinished_laps': unfinished_laps}

    def model(name, questions, correct_pct):
        return {'model': name, 'questions': questions, 'correct_pct': correct_pct}

    def level(sigma_px, reached, ok_pct):
        return {'sigma_px': sigma_px, 'reached': reached, 'ok_pct': ok_pct}

    return {
        'nav_success': {'laps': [{}] * 3, 'unfinished_laps': 0,
                        'total': {'attempted': 48, 'success_rate': 97.9}},
        'detection_rate': {'levels': [
            level(0.0, 160, 100.0), level(2.0, 40, 50.0), level(4.0, 32, 3.1),
            level(6.0, 20, 0.0), level(8.0, 0, None)]},
        'localization_error': {'setups': [
            {'setup': name, 'unfinished_laps': 0, 'nav2_pose': {'rms_cm': rms_cm}}
            for name, rms_cm in (('untuned', 8.5), ('wheels', 3.0), ('tuned', 2.5))]},
        'learning': {'controllers': [
            controller('nav2', 300.4, 0), controller('imitation', 250.0, 5),
            controller('reinforcement', 200.6, 0)]},
        'delivery_success': {
            'total': {'succeeded': 9, 'trials': 10, 'mean_slot_error_cm': 1.5}},
        'assistant': {'models': [model('small', 40, 60.0), model('large', 25, 84.0)]},
        'incidents': {
            'faults': [{'found': 2, 'staged': 3}, {'found': 3, 'staged': 3}],
            'normal': {'minutes': 45.7, 'incidents': {'stuck': 1, 'recovery': 2}}},
    }


# results -> the result in each row of the summary
def read_summary(results):
    return [line.split(' | ')[1].removesuffix(' |')
            for line in update_readme.summary_body(results).splitlines()[2:]]


def test_summary_names_what_each_number_is():
    assert update_readme.summary_body(summary_results()).splitlines() == [
        '| What was measured | Result |',
        '|---|---|',
        '| Stops at shelves that were reached | 47 of 48 in 3 patrols |',
        '| Markers with a blur of 4 px or more wrongly passed as OK | 1 of 52 |',
        "| Error of the robot's position (RMS) | 2.5 cm, before tuning 8.5 cm |",
        '| Mean time from the first to the last shelf with the trained network, camera off '
        "| 200.6 s, with Nav2's own controller 300.4 s |",
        '| Boxes that the arm put in the right place '
        '| 9 of 10, on average 1.5 cm from their slot |',
        '| Questions answered correctly, with the assistant tuned on the same ones '
        '| 21 of 25 with large |',
        '| Staged faults found in the recordings '
        '| 5 of 6, and 3 incidents in 45.7 minutes without a fault |',
    ]


def test_summary_does_not_hide_unfinished_patrols():
    results = summary_results()
    results['nav_success']['unfinished_laps'] = 2
    results['localization_error']['setups'][0]['unfinished_laps'] = 3
    results['localization_error']['setups'][2]['unfinished_laps'] = 5
    results['learning']['controllers'][0]['unfinished_laps'] = 1
    results['learning']['controllers'][2]['unfinished_laps'] = 4
    rows = read_summary(results)
    assert rows[0] == '47 of 48 in 3 patrols, 2 more not finished'
    assert rows[2] == '2.5 cm, 5 more not finished, before tuning 8.5 cm, 3 more not finished'
    assert rows[3] == ('200.6 s, 4 more not finished, '
                       "with Nav2's own controller 300.4 s, 1 more not finished")


def test_summary_without_a_box_in_place():
    results = summary_results()
    results['delivery_success']['total'] = {
        'succeeded': 0, 'trials': 10, 'mean_slot_error_cm': None}
    assert read_summary(results)[4] == '0 of 10'


# Other setups, controllers and models can be measured than the ones the summary shows
@pytest.mark.parametrize('name, key, kept, missing', [
    ('detection_rate', 'levels', 2, '4 px'),
    ('localization_error', 'setups', 1, '"tuned"'),
    ('localization_error', 'setups', 0, '"untuned"'),
    ('learning', 'controllers', 2, '"reinforcement"'),
    ('assistant', 'models', 0, 'models'),
])
def test_summary_says_what_it_lacks(name, key, kept, missing):
    results = summary_results()
    results[name][key] = results[name][key][:kept]
    with pytest.raises(update_readme.SummaryError, match=missing):
        update_readme.summary_body(results)


# nav and focus are tables, of which the summary only shows nav
def test_summary_stays_as_it_was_without_its_results(tmp_path, monkeypatch, capsys):
    def summarise(metrics):
        if metrics['laps'] == 0:
            raise update_readme.SummaryError('no laps')
        return 'new summary'

    def write_laps(laps):
        (tmp_path / 'nav.json').write_text(json.dumps(
            {'meta': {'script': 'x.py', 'git_sha': 'abc'}, 'metrics': {'laps': laps}}))

    readme = tmp_path / 'README.md'
    readme.write_text(''.join(
        f'<!-- results:{name}:start -->\nold {name}\n<!-- results:{name}:end -->\n'
        for name in ('nav', 'focus', 'summary')))
    monkeypatch.setattr(update_readme, 'README', readme)
    monkeypatch.setattr(update_readme, 'RESULTS_DIR', tmp_path)
    monkeypatch.setattr(update_readme, 'SECTIONS', {
        name: (name, lambda _: 'new\n') for name in ('nav', 'focus')})
    monkeypatch.setattr(update_readme, 'SUMMARY_ROWS', (('Laps', 'nav', summarise),))

    update_readme.main()
    assert re.findall('old .*', readme.read_text()) == ['old nav', 'old focus', 'old summary']
    assert 'left the summary as it was, no results/nav.json yet' in capsys.readouterr().out
    write_laps(0)
    update_readme.main()
    assert re.findall('old .*', readme.read_text()) == ['old focus', 'old summary']
    assert 'left the summary as it was, no laps' in capsys.readouterr().out
    write_laps(1)
    update_readme.main()
    assert re.findall('old .*', readme.read_text()) == ['old focus']
    assert '| Laps | new summary |' in readme.read_text()
    assert 'left the summary' not in capsys.readouterr().out


# Two runs at 10 Hz: 5 frames over 0.8 s where 9 were sent, and 3 over 0.2 s where all 3 arrived
def latency_metrics(tmp_path):
    fields = ['stamp', 'markers', 'detect_ms', 'pose_ms']
    for name, stamps in (('a', [0.0, 0.2, 0.4, 0.6, 0.8]), ('b', [5.0, 5.1, 5.2])):
        frames = [{'stamp': s, 'markers': int(s == 0.0), 'detect_ms': 4.0, 'pose_ms': s + 1.0}
                  for s in stamps]
        write_table(tmp_path / name, 'detection_frames', fields, frames)
        write_table(tmp_path / name, 'focus', ['stamp', 'score_ms'],
                    [{'stamp': s, 'score_ms': 20.0} for s in stamps[:3]])
    return perception_latency.compute([tmp_path / 'a', tmp_path / 'b'], 10.0)


def test_latency_counts_dropped_frames_and_skips_pose_without_marker(tmp_path):
    detect, pose, focus = latency_metrics(tmp_path)['stages']
    # 8 of 9 + 3 frames
    assert (detect['frames'], detect['processed_pct']) == (8, 66.7)
    assert detect['p95_budget_pct'] == 4.0
    assert (pose['frames'], pose['mean_ms'], pose['processed_pct']) == (1, 1.0, None)
    # 6 of 5 + 3 frames
    assert (focus['mean_ms'], focus['processed_pct']) == (20.0, 75.0)


def test_map_to_world_turns_with_the_spawn_pose():
    # Spawned at (1, 2) facing world +y, 3 m ahead in the map is 3 m along world +y
    spawn = {'x': 1.0, 'y': 2.0, 'yaw': 1.5707963267948966}
    x, y, yaw = common.map_to_world(3.0, 0.0, 0.5, spawn)
    assert (x, y) == pytest.approx((1.0, 5.0))
    assert yaw == pytest.approx(0.5 + 1.5707963267948966)


def test_rel_hides_folders_outside_the_repo(tmp_path):
    assert common.rel(common.RESULTS_DIR / 'a.json') == 'results/a.json'
    assert common.rel(tmp_path / 'a.json') == 'a.json'


def test_readme_table_and_section():
    text = update_readme.table([{'a': 1, 'b': None}], [('a', 'A'), ('b', 'B')])
    assert text == '| A | B |\n|---|---|\n| 1 | - |\n'
    readme = 'x\n<!-- results:nav:start -->\nold\n<!-- results:nav:end -->\ny\n'
    new = update_readme.replace(readme, 'nav', text)
    assert new == ('x\n<!-- results:nav:start -->\n' + text + '<!-- results:nav:end -->\ny\n')
    with pytest.raises(SystemExit):
        update_readme.replace(readme, 'focus', text)


# 2 laps: 3 shelves with the middle one unreachable, then 1 lap that never got anywhere
def nav_metrics():
    def row(stamp, status, dwell):
        return {'stamp': stamp, 'status': status, 'dwell_s': dwell}

    return nav_success.compute({
        # Out of order, since a file can be written that way
        'lap01': [row('30.0', '0', '1.0'), row('10.0', '0', '2.0'), row('18.0', '4', '0.0')],
        'lap02': [row('50.0', '4', '0.0')],
        'lap03': [],
    })


def test_nav_success_times_only_reached_shelves():
    metrics = nav_metrics()
    first, second = metrics['laps']
    assert (first['run'], first['attempted'], first['success_rate']) == ('lap01', 3, 66.7)
    # From the failed shelf at 18 s to the result at 30 s, less 1 s looking at the marker
    assert (first['mean_time_to_goal_s'], first['max_time_to_goal_s']) == (11.0, 11.0)
    assert (first['mean_dwell_s'], first['time_s']) == (1.5, 20.0)
    assert (second['success_rate'], second['mean_time_to_goal_s']) == (0.0, None)
    total = metrics['total']
    assert (total['attempted'], total['success_rate'], total['mean_lap_s']) == (4, 50.0, 10.0)


# The newest 2 laps are one that finished and one that did not
def test_nav_success_counts_unfinished_laps(tmp_path, monkeypatch):
    fields = ('stamp', 'status', 'dwell_s')
    for order, name in enumerate(('blur0_03', 'unfinished_blur0_01', 'blur0_02', 'blur2_01')):
        write_table(tmp_path / name, 'inspection_results', fields, [
            {'stamp': 10, 'status': 0, 'dwell_s': 1}, {'stamp': 30, 'status': 0, 'dwell_s': 1}])
        os.utime(tmp_path / name / 'inspection_results.csv', (order, order))
    monkeypatch.setattr(common, 'RESULTS_DIR', tmp_path / 'results')
    command = ['nav_success.py', 'blur0', '--runs-dir', str(tmp_path), '--runs']
    monkeypatch.setattr(sys, 'argv', [*command, '2'])
    nav_success.main()
    metrics = json.loads((tmp_path / 'results' / 'nav_success.json').read_text())['metrics']
    assert ([lap['run'] for lap in metrics['laps']], metrics['unfinished_laps']) == (
        ['blur0_02'], 1)

    write_table(tmp_path / 'blur0_02', 'inspection_results', fields)
    with pytest.raises(SystemExit, match='blur0_02 has no rows in inspection_results.csv'):
        nav_success.main()
    (tmp_path / 'blur0_02').rename(tmp_path / 'unfinished_blur0_02')
    with pytest.raises(SystemExit, match='blur0 did not finish any of its 2 laps'):
        nav_success.main()


def test_sha_is_dirty_for_code_but_not_for_results(tmp_path):
    def git(*args):
        subprocess.run(['git', '-c', 'user.name=t', '-c', 'user.email=t', *args], cwd=tmp_path,
                       check=True, capture_output=True)

    git('init')
    for name in ('results/a.json', 'eval/a.py', 'README.md'):
        path = tmp_path / name
        path.parent.mkdir(exist_ok=True)
        path.write_text('old')
    git('add', '.')
    git('commit', '-m', 'x')
    (tmp_path / 'results' / 'a.json').write_text('new')
    (tmp_path / 'README.md').write_text('new')
    assert not common.git_sha(tmp_path).endswith('-dirty')
    (tmp_path / 'eval' / 'a.py').write_text('new')
    assert common.git_sha(tmp_path).endswith('-dirty')


# Real messages through the recorder, so a renamed CSV column breaks the scripts that read it
@pytest.mark.parametrize('listeners, controller', [
    (['rosbag2'], 'nav2'), (['rosbag2', 'collision_monitor'], 'imitation')])
def test_results_scripts_read_what_the_recorder_writes(
        tmp_path, monkeypatch, listeners, controller):
    monkeypatch.setattr(compare_controllers, 'load_waypoints', lambda: [{}])
    rclpy.init()
    recorder = record_run.Recorder(tmp_path / 'blur0_01')
    # The collision monitor only listens to this topic while a network drives
    recorder.get_subscriptions_info_by_topic = {'/cmd_vel_policy': [
        types.SimpleNamespace(node_name=name) for name in listeners]}.get
    driver = rclpy.create_node('policy_node', parameter_overrides=[
        Parameter('model', value='some/folder/imitation.onnx')])
    driver.declare_parameter('model', '')
    executor = SingleThreadedExecutor()
    executor.add_node(recorder)
    executor.add_node(driver)
    try:
        deadline = time.monotonic() + 10.0
        while recorder._network != 'imitation' and time.monotonic() < deadline:
            recorder._ask_for_network()
            executor.spin_once(timeout_sec=0.1)
        result = InspectionResult(shelf='shelf_A1', dwell_time_s=0.5, marker_position_error_m=0.03)
        result.header.stamp.sec = 7
        recorder._on_result(result)
        recorder._on_focus(FocusScore(tenengrad=900.0, score_time_ms=2.0))
        odometry = Odometry()
        odometry.pose.pose.position.x = 1.5
        recorder._on_odom('wheel_odom', odometry)
        recorder._on_scan(LaserScan(ranges=[1.1325], angle_increment=0.1))
        # Nothing is written before the robot knows where it is
        recorder._on_pose_timer()
        for parent, child in (('map', 'odom'), ('odom', 'base_footprint')):
            transform = TransformStamped(child_frame_id=child)
            transform.header.frame_id = parent
            transform.header.stamp.sec = 7
            transform.transform.translation.x = 1.25
            transform.transform.rotation.w = 1.0
            recorder._transforms.set_transform(transform, 'test')
        recorder._on_pose_timer()
        recorder._on_det(MarkerDetectionArray(
            detections=[MarkerDetection(marker_id=3)], detect_time_ms=5.0, pose_time_ms=1.0))
    finally:
        recorder.close()
        recorder.destroy_node()
        driver.destroy_node()
        rclpy.shutdown()

    (sigma, runs), = detection_rate.group_runs(tmp_path).items()
    rows = common.read_csv(runs[0] / 'inspection_results.csv')
    assert detection_rate.summarise(sigma, 1, rows)['mean_position_error_cm'] == 3.0
    assert nav_success.compute({'blur0_01': rows})['total']['mean_dwell_s'] == 0.5
    lap = compare_controllers.read_lap(runs[0], controller)
    assert compare_controllers.least_room_cm(lap.room) == 100.0
    assert lap.odometry[0]['x'] == '1.5'
    assert [list(row.values()) for row in common.read_csv(runs[0] / 'nav2_pose.csv')] == [
        ['7.0', '2.5', '0.0', '0.0']]
    stages = perception_latency.compute(runs, 10.0)['stages']
    assert [stage['mean_ms'] for stage in stages] == [5.0, 1.0, 2.0]


def test_ctrl_c_lets_the_recorder_finish_a_message(tmp_path, monkeypatch):
    finished = []

    def message(self, timeout_sec):
        os.kill(os.getpid(), signal.SIGINT)
        finished.append(timeout_sec)
    monkeypatch.setattr(record_run, 'RUNS_DIR', tmp_path)
    monkeypatch.setattr(record_run.SingleThreadedExecutor, 'spin_once', message)
    monkeypatch.setattr(sys, 'argv', ['record_run.py', '--run-id', 'lap1'])
    before = signal.getsignal(signal.SIGINT)
    try:
        record_run.main()
    finally:
        signal.signal(signal.SIGINT, before)
    assert len(finished) == 1
    assert (tmp_path / 'lap1' / 'room.csv').read_text().startswith('stamp')


@pytest.mark.parametrize('touches, expected', [
    ([], 0), ([1.0], 1), ([1.0, 1.2, 1.4], 1), ([1.0, 2.9, 4.8], 1), ([1.0, 3.5], 2)])
def test_touches_close_together_are_one_collision(touches, expected):
    rows = [{'stamp': str(t), 'room_m': '0.0'} for t in touches]
    assert compare_controllers.count_collisions(
        rows + [{'stamp': '9', 'room_m': '0.01'}]) == expected


# Lap with one failed waypoint out of 3, then one that is clean but slower
def test_controller_summary():
    def results(*rows):
        return [{'stamp': str(s), 'status': str(status), 'dwell_s': '1.0'} for s, status in rows]
    # Drives 0.2 m/s for 15 s, then stands
    odometry = [{'stamp': str(s), 'x': str(x), 'y': '0'} for s, x in ((10, 0), (25, 3), (60, 3))]
    laps = [
        compare_controllers.Lap(
            'nav2_01', results((10, 0), (20, 4), (30, 0)),
            [{'stamp': '1', 'room_m': '0.0'}, {'stamp': '2', 'room_m': '0.3'}], odometry),
        compare_controllers.Lap('nav2_02', results((10, 0), (30, 0), (50, 0)),
                                [{'stamp': '1', 'room_m': '0.123'}], odometry)]
    # Cut off before its first waypoint, after touching something
    cut_off = [compare_controllers.Lap(
        'unfinished_nav2_03', [], [{'stamp': '1', 'room_m': '0.0'}], odometry)]
    rows = compare_controllers.lap_rows('nav2', laps, cut_off)
    # Of both laps 1 s is left out at each inspection after the first one
    assert [(r['run'], r['finished'], r['collisions'], r['least_room_cm'],
             r.get('distance_m'), r.get('still_s')) for r in rows] == [
        ('nav2_01', 1, 1, 0.0, 2.8, 4.0), ('nav2_02', 1, 0, 12.3, 3.0, 23.0),
        ('unfinished_nav2_03', 0, 1, 0.0, None, None)]
    assert compare_controllers.summarise('nav2', laps, cut_off, rows) == {
        'controller': 'nav2', 'laps': 2, 'unfinished_laps': 1, 'attempted': 6,
        'success_rate': 83.3, 'mean_lap_s': 30.0, 'mean_time_to_goal_s': 15.7,
        'max_time_to_goal_s': 19.0, 'mean_distance_m': 2.9, 'mean_still_s': 13.5,
        'collisions': 2, 'least_room_cm': 0.0}
    # Infinity is not valid in a json file
    assert compare_controllers.least_room_cm([{'room_m': 'inf'}]) is None


# function: names of laps -> writes them, and returns how to compare them with the script
@pytest.fixture
def compare(tmp_path, monkeypatch):
    monkeypatch.setattr(common, 'RESULTS_DIR', tmp_path)
    monkeypatch.setattr(compare_controllers, 'load_waypoints', lambda: [{}, {}])

    def run(names, runs, controller=None, room='10,0.05\n', results='10,0,1\n30,0,1\n',
            odometry='10,0,0\n30,4,0\n'):
        for order, name in enumerate(names):
            lap = tmp_path / 'runs' / name
            lap.mkdir(parents=True)
            drives = controller or ('nav2' if 'nav2' in name else 'imitation')
            (lap / 'controller.csv').write_text(f'stamp,controller\n10,{drives}\n')
            (lap / 'inspection_results.csv').write_text(f'stamp,status,dwell_s\n{results}')
            (lap / 'room.csv').write_text(f'stamp,room_m\n{room}')
            (lap / 'wheel_odom.csv').write_text(f'stamp,x,y\n{odometry}')
            os.utime(lap / 'room.csv', (order, order))
        monkeypatch.setattr(sys, 'argv', [
            'compare_controllers.py', 'nav2', 'imitation', '--runs', str(runs),
            '--runs-dir', str(tmp_path / 'runs')])
        compare_controllers.main()
        return json.loads((tmp_path / 'learning.json').read_text())
    return run


def test_unfinished_laps_count_among_the_newest(compare):
    # The newest laps by far belong to another controller with a longer name
    result = compare(['unfinished_imitation_01', 'nav2_01', 'nav2_02', 'nav2_03',
                      'unfinished_imitation_02', 'imitation_03', 'imitation_v2_01'], 2)
    assert [(r['controller'], r['laps'], r['unfinished_laps'])
            for r in result['metrics']['controllers']] == [('nav2', 2, 0), ('imitation', 1, 1)]
    # A name that the README does not know yet stays as it is
    result['metrics']['controllers'][0]['controller'] = 'other'
    text = update_readme.learning_body(result['metrics'])
    assert '| other | 2 | 0 | 100.0 | 20.0 | 19.0 | 19.0 | 0.0 | 0 | 5.0 |' in text
    assert '| Imitation | 1 | 1 | 100.0 | 20.0 |' in text
    assert [pathlib.Path(run).name for run in result['meta']['runs']] == [
        'nav2_02', 'nav2_03', 'imitation_03', 'unfinished_imitation_02']


@pytest.mark.parametrize('names, options, reason', [
    (['nav2_01'], {}, 'imitation has 0 laps, not 1'),
    (['nav2_01', 'unfinished_imitation_01'], {}, 'did not finish any of its 1 laps'),
    (['nav2_01', 'imitation_01'], {'controller': 'nav2'}, 'imitation_01 was driven by nav2'),
    (['nav2_01', 'imitation_01'], {'controller': 'reinforcement'}, 'nav2_01 was driven by rein'),
    (['nav2_01', 'unfinished_imitation_01'], {'controller': 'nav2'}, 'imitation_01 was driven by'),
    (['nav2_01', 'imitation_01'], {'results': '10,0,1\n'}, 'nav2_01 has 1 of 2 waypoints'),
    (['nav2_01', 'imitation_01'], {'room': ''}, 'nav2_01 has no laser scans'),
    (['nav2_01', 'imitation_01'], {'odometry': ''}, 'nav2_01 has no odometry')])
def test_laps_that_cannot_be_compared_are_refused(compare, names, options, reason):
    with pytest.raises(SystemExit, match=reason):
        compare(names, 1, **options)


@pytest.mark.parametrize('tables, missing', [([], 'room.csv'), (['room.csv'], 'controller.csv')])
def test_lap_of_an_older_recorder_is_refused(tmp_path, tables, missing):
    (tmp_path / 'nav2_01').mkdir()
    for table in tables:
        (tmp_path / 'nav2_01' / table).touch()
    with pytest.raises(SystemExit, match=f'nav2_01 has no {missing}'):
        common.newest_laps('nav2', 1, compare_controllers.TABLES, tmp_path)


def test_controller_named_twice_is_refused(monkeypatch, capsys):
    monkeypatch.setattr(sys, 'argv', ['compare_controllers.py', 'nav2', 'nav2'])
    with pytest.raises(SystemExit):
        compare_controllers.main()
    assert 'only be named once' in capsys.readouterr().err


def test_true_pose_is_read_at_the_stamps_of_the_estimate():
    # The robot turns through pi, and its first and last estimates have no true pose around them
    truth = pose_rows((1, 0, 0, 3.0), (3, 2, 4, 3.2 - 2 * math.pi))
    estimate = pose_rows((4, 9, 9, 0), (2, 1, 2, 0.5), (2, 1, 2, 0.5), (0, 9, 9, 0))
    estimated, true = localization_error.align(estimate, truth)
    assert estimated == pytest.approx(np.array([[1, 2, 0.5]]))
    assert true == pytest.approx(np.array([[1, 2, 3.1]]))


def test_estimate_without_a_true_pose_is_an_error():
    with pytest.raises(ValueError, match='never recorded at the same time'):
        localization_error.align(pose_rows((5, 0, 0, 0)), pose_rows((1, 0, 0, 0), (2, 0, 0, 0)))


def test_odometry_is_laid_onto_the_true_start():
    # The odometry starts at (1, 1) looking along x, the robot at (5, 5) looking along y
    odometry = np.array([[1.0, 1.0, 0.0], [3.0, 1.0, 0.1]])
    true = np.array([[5.0, 5.0, math.pi / 2], [5.0, 6.0, math.pi / 2]])
    assert localization_error.from_true_start(odometry, true) == pytest.approx(
        np.array([[5.0, 5.0, math.pi / 2], [5.0, 7.0, math.pi / 2 + 0.1]]))


def test_pose_errors():
    true = np.array([[0.0, 0.0, 3.1], [0.0, 0.0, 0.0]])
    # 5 cm off and 0.0832 rad across pi, then right
    estimated = np.array([[0.03, 0.04, 3.1832 - 2 * math.pi], [0.0, 0.0, 0.0]])
    assert localization_error.errors(estimated, true) == {
        'rms_cm': pytest.approx(3.54), 'max_cm': 5.0, 'end_cm': 0.0,
        'rms_heading_deg': pytest.approx(3.371, abs=0.001)}


def test_localisation_summary(tmp_path, monkeypatch, capsys):
    for order, (name, offset) in enumerate((
            ('new_01', 0.01), ('unfinished_old_01', 0.8), ('old_02', 0.3), ('new_02', 0.07),
            ('unfinished_new_03', 0.8), ('new_slow_01', 0.9))):
        write_poses(tmp_path / name, offset, 'imitation' if 'new' in name else 'nav2')
        os.utime(tmp_path / name / 'wheel_odom.csv', (order, order))
    monkeypatch.setattr(common, 'RESULTS_DIR', tmp_path / 'results')
    monkeypatch.setattr(sys, 'argv', [
        'localization_error.py', 'old', 'new', '--runs', '2', '--runs-dir', str(tmp_path)])
    localization_error.main()
    metrics = json.loads((tmp_path / 'results' / 'localization_error.json').read_text())['metrics']
    wheels = {'rms_cm': 7.1, 'max_cm': 10.0, 'mean_end_cm': 10.0, 'rms_heading_deg': 0.0}
    ekf = {'rms_cm': 0.0, 'max_cm': 0.0, 'mean_end_cm': 0.0, 'rms_heading_deg': 0.0}
    assert metrics['setups'] == [
        {'setup': setup, 'controller': controller, 'laps': 1, 'unfinished_laps': 1,
         'wheel_odom': wheels, 'ekf_odom': ekf,
         'nav2_pose': {'rms_cm': off, 'max_cm': off, 'mean_end_cm': off, 'rms_heading_deg': 0.0}}
        for setup, controller, off in (('old', 'nav2', 30.0), ('new', 'imitation', 7.0))]
    table = common.read_csv(tmp_path / 'results' / 'localization_error.csv')
    assert [(row['run'], row['source']) for row in table[2:5]] == [
        ('old_02', 'nav2_pose'), ('new_02', 'wheel_odom'), ('new_02', 'ekf_odom')]


def test_localisation_summary_joins_laps_by_their_squares():
    laps = [{'rms_cm': 1.0, 'max_cm': 9.0, 'end_cm': 2.0, 'rms_heading_deg': 0.3},
            {'rms_cm': 7.0, 'max_cm': 8.0, 'end_cm': 3.0, 'rms_heading_deg': 0.4}]
    assert localization_error.summarise(laps) == {
        'rms_cm': 5.0, 'max_cm': 9.0, 'mean_end_cm': 2.5, 'rms_heading_deg': 0.35}


@pytest.mark.parametrize('options, change, reason', [
    (['new', '--runs', '2'], None, 'new has 1 laps, not 2'),
    (['new', '--runs', '1'], ('nav2_pose', None), 'new_01 has no nav2_pose.csv'),
    (['new', '--runs', '1'], ('ekf_odom', ()), 'new_01 has no poses in ekf_odom.csv'),
    (['new', '--runs', '1'], ('nav2_pose', pose_rows((99, 0, 0, 0))),
     'new_01, nav2_pose.csv: the estimate and the true pose were never'),
    (['cut', '--runs', '1'], None, 'cut did not finish any of its 1 laps'),
    (['new', '--runs', '0'], None, 'must be at least 1'),
    (['new', 'new'], None, 'only be named once')])
def test_poses_that_cannot_be_compared_are_refused(
        tmp_path, monkeypatch, capsys, options, change, reason):
    for name in ('new_01', 'unfinished_cut_01'):
        write_poses(tmp_path / name, 0.0)
    if change:
        table, rows = change
        if rows is None:
            (tmp_path / 'new_01' / f'{table}.csv').unlink()
        else:
            write_table(tmp_path / 'new_01', table, ('stamp', 'x', 'y', 'yaw'), rows)
    monkeypatch.setattr(sys, 'argv', [
        'localization_error.py', *options, '--runs-dir', str(tmp_path)])
    with pytest.raises(SystemExit) as stopped:
        localization_error.main()
    assert reason in str(stopped.value) + capsys.readouterr().err


# folder and the controller of each lap in it, None if it does not say -> lap folders
def driven_laps(folder: pathlib.Path, controllers: dict) -> list:
    for name, controller in controllers.items():
        rows = [{'stamp': 5, 'controller': controller}] if controller else []
        write_table(folder / name, 'controller', ('stamp', 'controller'), rows)
    return [folder / name for name in controllers]


@pytest.mark.parametrize('second, controller, reason', [
    ('lap_02', 'imitation', 'lap_01 to lap_02 need one driver, not imitation and nav2'),
    ('unfinished_lap_02', 'imitation', 'need one driver, not imitation and nav2'),
    ('lap_02', None, 'lap_02 does not say who drove')])
def test_laps_of_one_setup_need_one_driver(tmp_path, second, controller, reason):
    laps = driven_laps(tmp_path, {'lap_01': 'nav2', second: controller})
    with pytest.raises(SystemExit, match=reason):
        localization_error.driver(laps)


def test_lap_that_failed_at_once_need_not_say_who_drove(tmp_path):
    laps = driven_laps(tmp_path, {'unfinished_lap_01': None, 'lap_02': 'nav2'})
    assert localization_error.driver(laps) == 'nav2'


# process id -> True until it has ended, even if nothing has cleared it from the process list yet
def is_running(pid: int) -> bool:
    try:
        return bool(pathlib.Path(f'/proc/{pid}/cmdline').read_bytes())
    except OSError:
        return False


ACCEPTED = 'echo "Goal accepted with ID: 1"; '
FINISHED = ACCEPTED + 'echo "Goal finished with status: SUCCEEDED"'
OLD_LAPS = ('nav2_01', 'unfinished_nav2_01', 'blur2_01', 'blur2_02', 'blur4_01')


# Runs a lap script without a robot in a folder that has old laps, and returns its exit code
# recorder, client: shell commands, and wait: condition to wait for in place of every sleep
def drive_laps(folder: pathlib.Path, recorder: str, client: str, wait: str,
               script: tuple = ('run_laps.sh', '1', 'nav2_')) -> int:
    write_commands(folder, {'python3': recorder, 'ros2': client,
                            'sleep': f'while {wait}; do /usr/bin/sleep 0.01; done'})
    runs = folder / 'eval' / 'runs'
    for name in OLD_LAPS:
        (runs / name).mkdir(parents=True)
        (runs / name / 'age').write_text('old')
    # The sweep looks for the other script from the repo root
    (folder / 'eval' / 'run_laps.sh').symlink_to(common.REPO_ROOT / 'eval' / 'run_laps.sh')
    return run_script(folder, *script)


# Folder of a test, and a prefix -> name and age of the laps with it, finished or not
def ages(folder: pathlib.Path, prefix: str = '') -> dict:
    return {run.name: (run / 'age').read_text()
            for run in (folder / 'eval' / 'runs').iterdir() if prefix in run.name}


RECORDER = ('mkdir -p "eval/runs/$3"; echo -n new > "eval/runs/$3/age"; echo $$ > recorder; '
            'exec /usr/bin/sleep 30')


@pytest.mark.parametrize('client, code, left', [
    (FINISHED, 0, {'nav2_01': 'new'}),
    (ACCEPTED + 'echo "Goal finished with status: ABORTED"', 1, {'unfinished_nav2_01': 'new'}),
    # An earlier lap is worth more than one that never started
    ('echo "Goal was rejected."', 2, {'nav2_01': 'old'}),
    ('exit 1', 2, {'nav2_01': 'old'})])
def test_only_whole_laps_get_their_final_name(tmp_path, client, code, left):
    assert drive_laps(tmp_path, RECORDER, client, '[ ! -s recorder ]') == code
    assert ages(tmp_path, 'nav2_') == left
    assert not is_running(int((tmp_path / 'recorder').read_text()))


def test_old_lap_stays_when_the_recorder_does_not_start(tmp_path):
    wait = '[ ! -s recorder ] || kill -0 "$(cat recorder)"'
    assert drive_laps(tmp_path, 'echo $$ > recorder', 'touch driven', wait) == 2
    assert ages(tmp_path, 'nav2_') == {'nav2_01': 'old'}
    assert not (tmp_path / 'driven').exists()


SWEEP = ('run_blur_sweep.sh', '1', '2', '4')


# Client that also answers the sweep's change of blur, at the second try, and notes the last one
def with_blur(client: str) -> str:
    return ('if [ "$1" = param ]; then\n'
            '  if [ ! -e found ]; then touch found; echo "Node not found"; exit; fi\n'
            '  rm found; echo "$5" > blur; echo "successful"; exit\n'
            'fi\n'
            f'echo lap >> laps\n{client}')


# The client cancels the patrol when it gets the signal of Ctrl+C
@pytest.mark.parametrize('script', [('run_laps.sh', '1', 'nav2_'), SWEEP])
@pytest.mark.parametrize('ask, code', [('INT', 130), ('TERM', 143), ('HUP', 143)])
def test_ending_the_script_cancels_the_patrol(tmp_path, script, ask, code):
    # Told twice, like by someone who presses Ctrl+C again
    client = with_blur(ACCEPTED + f"""trap 'kill -{ask} "$(cat script)"; touch cancelled; exit' INT
        touch asked; kill -{ask} "$(cat script)"
        while :; do /usr/bin/sleep 0.01; done""")
    # Once the script has been told to end, it waits for the client
    wait = '[ ! -s recorder ] || { [ -e asked ] && [ ! -e cancelled ]; }'
    assert drive_laps(tmp_path, RECORDER, client, wait, script) == code
    assert (tmp_path / 'cancelled').exists()
    assert not is_running(int((tmp_path / 'recorder').read_text()))
    # Only the lap it was on is dropped, and no other one is started
    assert (tmp_path / 'laps').read_text() == 'lap\n'
    assert set(ages(tmp_path).values()) == {'old'}
    assert {'nav2_01', 'blur2_01', 'blur2_02', 'blur4_01'} <= set(ages(tmp_path))
    if script == SWEEP:
        assert float((tmp_path / 'blur').read_text()) == 0


@pytest.mark.parametrize('client, code, laps, left', [
    # Lap 2 is from an earlier sweep that drove more laps
    (FINISHED, 0, 2, {'blur2_01': 'new', 'blur4_01': 'new'}),
    (ACCEPTED, 1, 2, {'unfinished_blur2_01': 'new', 'unfinished_blur4_01': 'new'}),
    ('echo "Goal was rejected."', 2, 1,
     {'blur2_01': 'old', 'blur2_02': 'old', 'blur4_01': 'old'})])
def test_sweep_replaces_only_what_it_drove(tmp_path, client, code, laps, left):
    # The blur is set before every lap, so each lap waits for its own recorder
    client = with_blur(client).replace('> blur;', '> blur; rm -f recorder;')
    assert drive_laps(tmp_path, RECORDER, client, '[ ! -s recorder ]', SWEEP) == code
    assert ages(tmp_path, 'blur') == left
    assert len((tmp_path / 'laps').read_text().split()) == laps
    assert float((tmp_path / 'blur').read_text()) == 0


# Like run_without_robot for eval/run_all.sh
def measure_all(folder: pathlib.Path, *steps: str, **commands: str) -> tuple:
    return run_without_robot(folder, 'run_all.sh', *steps, **commands)


def test_measuring_restarts_the_robot_for_each_setup(tmp_path):
    # An unfinished lap does not end the measuring
    code, log = measure_all(tmp_path, 'localisation', script='exit 1')
    assert code == 0
    old_params = r'\w+:ros2_ws/src/inspector_bringup/config/nav2_params\.yaml'
    assert re.fullmatch(f'git cat-file -e {old_params}', log.pop(0))
    assert re.fullmatch(f'git show {old_params}', log.pop(0))
    assert re.fullmatch(
        ROBOT + r' camera:=false ekf:=false params_file:=/.*/untuned\.yaml', log.pop(0))
    assert log == [
        INSPECTION, 'eval/run_laps.sh 5 untuned_', *STOPPED,
        ROBOT + ' camera:=false ekf:=false', INSPECTION, 'eval/run_laps.sh 5 wheels_', *STOPPED,
        ROBOT + ' camera:=false', INSPECTION, 'eval/run_laps.sh 5 tuned_', *STOPPED,
        ROBOT + ' camera:=false controller:=policy', INSPECTION, 'eval/run_laps.sh 5 network_',
        'eval/localization_error.py untuned wheels tuned network --runs 5',
        'eval/update_readme.py', *STOPPED]


def test_every_table_is_measured_without_naming_a_step(tmp_path):
    code, log = measure_all(tmp_path)
    assert code == 0
    ran = [line.split()[0] for line in log if line.startswith('eval/')]
    fill_in = 'eval/update_readme.py'
    assert ran == [
        *['eval/run_blur_sweep.sh'] * 2, 'eval/nav_success.py', 'eval/detection_rate.py',
        'eval/perception_latency.py', fill_in,
        'eval/capture_frames.py', 'eval/focus_vs_blur.py', fill_in,
        *['eval/run_laps.sh'] * 4, 'eval/localization_error.py', fill_in,
        *['eval/run_laps.sh'] * 3, 'eval/compare_controllers.py', fill_in,
        'eval/run_deliveries.py', 'eval/delivery_success.py', fill_in]
    assert all((common.REPO_ROOT / script).exists() for script in ran)
    launched = sorted(line.split()[2] for line in log if line.startswith('launch'))
    assert launched == sorted(line.split()[1] for line in log if line.startswith('stop'))


@pytest.mark.parametrize('script, code', [
    ('exit 2', 2), ('exit 137', 137),
    ('kill -INT "$(cat script)"; exec /usr/bin/sleep 30', 130),
    ('kill -TERM "$(cat script)"; exec /usr/bin/sleep 30', 143)])
def test_measuring_that_ends_early_stops_the_robot(tmp_path, capfd, script, code):
    assert measure_all(tmp_path, 'controllers', 'deliveries', script=script) == (code, [
        ROBOT + ' camera:=false', INSPECTION, 'eval/run_laps.sh 10 nav2_', *STOPPED])
    # What the robot said before it was stopped only matters after an error
    errors = capfd.readouterr().err
    assert ('navigation.launch.py loaded warehouse.yaml' in errors) == (code in (2, 137))
    # Nothing about this computer
    assert str(tmp_path) not in errors
    assert 'this_computer' not in errors


def test_only_the_robot_of_the_failed_step_is_heard(tmp_path, capfd):
    code, _ = measure_all(
        tmp_path, 'controllers', 'focus', python='[[ "$1" != *capture_frames.py ]]')
    assert code == 1
    errors = capfd.readouterr().err
    assert 'warehouse.launch.py loaded' in errors
    assert 'navigation.launch.py loaded' not in errors


def test_nodes_of_a_launch_that_does_not_stop_are_ended_by_force(tmp_path):
    (tmp_path / 'deaf').touch()
    code, _ = measure_all(tmp_path, 'focus')
    assert code == 0
    assert not is_running(int((tmp_path / 'deaf').read_text()))


def test_measuring_gives_up_on_a_robot_that_does_not_start(tmp_path, capfd):
    (tmp_path / 'silent').touch()
    assert measure_all(tmp_path, 'patrols') == (1, [ROBOT, INSPECTION, *STOPPED])
    assert "gave up waiting for '/inspect_shelves'" in capfd.readouterr().err


@pytest.mark.parametrize('steps, state, git, reason', [
    (['patrols', 'table'], 'fine', 'exit 0', "unknown step 'table'"),
    (['patrols', 'localisation'], 'fine', 'exit 128', 'fetch the whole history first'),
    ([], 'unsourced', 'exit 0', 'source the workspace first'),
    ([], 'other_robot', 'exit 0', 'a simulation is running already'),
    ([], 'no_network', 'exit 0', '')])
def test_measuring_is_refused_before_the_first_step(tmp_path, capfd, steps, state, git, reason):
    (tmp_path / state).touch()
    code, log = measure_all(tmp_path, *steps, git=git)
    assert code == 1
    assert not any(line.startswith('launch') for line in log)
    assert reason in capfd.readouterr().err


def test_sweep_without_blur_drives_nothing(tmp_path):
    client = 'if [ "$1" = param ]; then echo "Node not found"; else touch driven; fi'
    assert drive_laps(tmp_path, RECORDER, client, 'false', SWEEP) == 2
    assert not (tmp_path / 'driven').exists()
    assert ages(tmp_path, 'blur') == {'blur2_01': 'old', 'blur2_02': 'old', 'blur4_01': 'old'}


@pytest.mark.parametrize('client', [FINISHED, ACCEPTED])
def test_sweep_that_leaves_the_camera_blurred_says_so(tmp_path, client):
    client = ('if [ "$1" = param ]; then\n'
              '  if [ "$5" = 0.00 ]; then echo failed; else echo successful; fi; exit\n'
              f'fi\n{client}')
    assert drive_laps(tmp_path, RECORDER, client, '[ ! -s recorder ]', SWEEP[:3]) == 2


# Ten trials of every seed, with the config files the simulation uses
@pytest.fixture(params=[1, 2, 3])
def plans(request):
    stock, slots = common.load_stock(), common.load_slots()
    return [run_deliveries.plan_trial(n, request.param, stock, slots) for n in range(1, 11)]


# box name -> station it stands at in this plan
def stations_of(plan):
    slots = common.load_slots()
    return {name: run_deliveries.standing_at((x, y, z, 0.0), slots)[0]
            for name, (x, y, z, _) in plan['layout'].items()}


def test_planned_deliveries_can_be_done(plans):
    for plan in plans:
        stations = stations_of(plan)
        assert len(stations) == len(common.load_stock()['boxes'])
        assert stations[plan['box']] == plan['source'] != plan['destination']
        same_colour = [s for name, s in stations.items() if name.endswith(plan['colour'])]
        assert same_colour.count(plan['source']) == 1
        if plan['scenario'] == 'search':
            assert (plan['sources'], len(same_colour)) == ([], 1)
        taken = list(stations.values()).count(plan['destination'])
        assert (taken == 3) if plan['scenario'] == 'full' else (taken < 3)


def test_no_two_boxes_are_planned_into_one_slot(plans):
    for plan in plans:
        spots = [place[:2] for place in plan['layout'].values()]
        gaps = [math.dist(a, b) for i, a in enumerate(spots) for b in spots[:i]]
        # Slots are 0.12 m apart and each box may be 0.01 m off along both axes
        assert min(gaps) > 0.09


def test_plans_repeat_for_a_seed_and_differ_between_seeds():
    stock, slots = common.load_stock(), common.load_slots()
    plan = run_deliveries.plan_trial(11, 1, stock, slots)
    assert plan == run_deliveries.plan_trial(11, 1, stock, slots)
    assert plan['layout'] != run_deliveries.plan_trial(1, 11, stock, slots)['layout']


SLOTS = {'shelf_A1': [[0.0, 1.0, 0.4], [0.1, 1.0, 0.4]], 'loading_bay': [[5.0, 0.0, 0.4]]}


@pytest.mark.parametrize('pose, station', [
    ((0.13, 0.96, 0.41, 0.1), 'shelf_A1'),
    # Too far from any slot, on the floor, and lying down
    ((0.17, 1.0, 0.4, 0.0), ''), ((0.0, 1.0, 0.03, 0.0), ''), ((0.0, 1.0, 0.4, 1.5), '')])
def test_a_box_only_counts_when_it_stands_in_a_slot(pose, station):
    found, error = run_deliveries.standing_at(pose, SLOTS)
    assert found == station
    assert error == (pytest.approx(0.05) if station else None)


# What the robot says, where the box is, and whether that is a success
@pytest.mark.parametrize('expected, outcome, x, succeeded', [
    ('DELIVERED', 'DELIVERED', 5.0, 1), ('DELIVERED', 'DELIVERED', 0.0, 0),
    ('DELIVERED', 'PLACE_FAILED', 5.0, 0), ('RETURNED', 'RETURNED', 0.0, 1),
    ('RETURNED', 'DELIVERED', 5.0, 0)])
def test_success_needs_the_right_report_and_the_box_in_place(expected, outcome, x, succeeded):
    plan = {'box': 'box_0_red', 'expected': expected, 'source': 'shelf_A1',
            'destination': 'loading_bay',
            'layout': {'box_0_red': (0.0, 1.0, 0.4, 0.0), 'box_1_green': (0.1, 1.0, 0.4, 0.0),
                       'box_2_red': (9.0, 9.0, 0.4, 0.0), 'box_3_red': (9.0, 8.0, 0.4, 0.0)}}
    poses = {'box_0_red': (x, 1.0 if x == 0 else 0.0, 0.4, 0.0),
             # Still in place, pushed 2 cm, and tipped over
             'box_1_green': (0.105, 1.0, 0.4, 0.0), 'box_2_red': (9.02, 9.0, 0.4, 0.0),
             'box_3_red': (9.0, 8.0, 0.4, 1.5)}
    verdict = run_deliveries.judge(plan, outcome, poses, SLOTS)
    assert (verdict['succeeded'], verdict['knocked']) == (succeeded, 2)


def test_box_poses_are_read_from_gazebo_with_zeros_left_out():
    half = math.sqrt(0.5)
    message = json.dumps({'pose': [
        {'name': 'turtlebot3_waffle', 'position': {'x': 1}, 'orientation': {'w': 1}},
        {'name': 'box_0_red', 'position': {'x': 2.0, 'z': 0.4}, 'orientation': {'w': 1}},
        {'name': 'box_1_green', 'position': {'y': 3.0}, 'orientation': {'x': half, 'w': half}}]})
    poses = run_deliveries.parse_poses(message)
    assert poses['box_0_red'] == (2.0, 0, 0.4, 0.0)
    assert poses['box_1_green'] == pytest.approx((0, 3.0, 0, math.pi / 2))
    assert len(poses) == 2


def test_no_answer_from_gazebo_is_an_error(monkeypatch):
    monkeypatch.setattr(run_deliveries, 'gz', lambda *_: '\n')
    with pytest.raises(RuntimeError):
        run_deliveries.box_poses()


# Robot and simulation in one: moves each box where it was asked to, until trial number breaks
class FakeWarehouse:

    def __init__(self, breaks_at: int = 0):
        self.breaks_at = breaks_at
        self.asked = 0
        self.poses = {}

    def set_layout(self, layout):
        self.poses = {name: (x, y, z, 0.0) for name, (x, y, z, _) in layout.items()}

    def deliver(self, plan):
        self.asked += 1
        if self.asked == self.breaks_at:
            raise RuntimeError('the order was not accepted')
        if plan['expected'] == 'DELIVERED':
            slot = next(slot for slot in common.load_slots()[plan['destination']] if all(
                math.dist(pose[:3], slot) > 0.05 for pose in self.poses.values()))
            self.poses[plan['box']] = (*slot, 0.0)
        return MoveBox.Result(outcome=getattr(MoveBox.Result, plan['expected']), pick_attempts=1,
                              source=plan['source'], duration_s=60.0)


# Runs run_deliveries.py's main against the fake, with its runs in tmp_path
@pytest.fixture
def run_main(monkeypatch, tmp_path):
    def run(warehouse, *args):
        monkeypatch.setattr(run_deliveries, 'RUNS_DIR', tmp_path)
        monkeypatch.setattr(run_deliveries, 'Operator', lambda: warehouse)
        monkeypatch.setattr(run_deliveries, 'set_layout', warehouse.set_layout)
        monkeypatch.setattr(run_deliveries, 'box_poses', lambda: warehouse.poses)
        monkeypatch.setattr(sys, 'argv', ['run_deliveries.py', '--run-id', 'run', *args])
        run_deliveries.main()
    return run


def test_a_finished_run_has_a_row_per_trial(run_main, tmp_path):
    run_main(FakeWarehouse())
    rows = common.read_csv(tmp_path / 'run' / 'deliveries.csv')
    assert [r['scenario'] for r in rows] == run_deliveries.SCENARIOS
    assert {(r['succeeded'], r['knocked'], r['picked']) for r in rows} == {('1', '0', '1')}
    # A second run must not replace the first
    with pytest.raises(SystemExit):
        run_main(FakeWarehouse())
    assert common.read_csv(tmp_path / 'run' / 'deliveries.csv') == rows


def test_a_run_that_breaks_off_is_kept_apart(run_main, tmp_path):
    with pytest.raises(SystemExit, match='not accepted'):
        run_main(FakeWarehouse(breaks_at=3))
    rows = common.read_csv(tmp_path / 'unfinished_run' / 'deliveries.csv')
    assert [r['outcome'] for r in rows] == ['DELIVERED', 'DELIVERED', 'NO_RESULT']
    assert common.runs_with('deliveries', runs_dir=tmp_path) == []


def test_a_stopped_run_is_kept_apart(run_main, tmp_path):
    warehouse = FakeWarehouse()

    def stop(_):
        raise KeyboardInterrupt

    warehouse.deliver = stop
    with pytest.raises(SystemExit, match='stopped'):
        run_main(warehouse)
    assert (tmp_path / 'unfinished_run').exists()


@pytest.mark.parametrize('name', ['', '.', '..', '../run', 'a/b', '/run', '.hidden', 'a b'])
def test_run_names_cannot_lead_out_of_the_runs_folder(run_main, capsys, name):
    with pytest.raises(SystemExit):
        run_main(FakeWarehouse(), '--run-id', name)
    assert 'invalid run_name value' in capsys.readouterr().err


# move_box server as an action client sees it; script holds how each wait for it ends:
# a value it answers, None for no answer in time, or an exception
class FakeRobot:

    accepted = True

    def __init__(self, script: list):
        self.script = script
        self.cancels = 0
        # Clock of its own, so that waiting for nothing takes no time
        self.now_s = 0.0

    def send_goal_async(self, _):
        return rclpy.task.Future()

    def get_result_async(self):
        return rclpy.task.Future()

    def cancel_goal_async(self):
        self.cancels += 1

    def wait(self, _, future, timeout_sec):
        # Longer, and Ctrl+C goes unnoticed for that long
        assert 0 < timeout_sec <= 1
        end = self.script.pop(0)
        if isinstance(end, BaseException):
            raise end
        if end is None:
            self.now_s += 1e6
        else:
            future.set_result(self if end in ('accepts', 'refuses') else end)


@pytest.fixture
def order(monkeypatch):
    def deliver(robot):
        monkeypatch.setattr(run_deliveries.rclpy, 'create_node', lambda _: None)
        monkeypatch.setattr(run_deliveries.rclpy, 'spin_until_future_complete', robot.wait)
        monkeypatch.setattr(run_deliveries.time, 'monotonic', lambda: robot.now_s)
        monkeypatch.setattr(run_deliveries, 'ActionClient', lambda *_: robot)
        robot.wait_for_server = lambda _: True
        return run_deliveries.Operator().deliver(
            {'colour': 'red', 'sources': [], 'destination': 'loading_bay'})
    return deliver


DELIVERED = MoveBox.Impl.GetResultService.Response(result=MoveBox.Result(message='done'))


@pytest.mark.parametrize('script, cancels', [
    (['accepts', DELIVERED], 0),
    # Too slow, or accepted when nobody expected it any more
    (['accepts', None, DELIVERED], 1), ([None, 'accepts', DELIVERED], 1)])
def test_an_order_that_takes_too_long_is_cancelled(order, script, cancels):
    robot = FakeRobot(script)
    assert order(robot).message == 'done'
    assert robot.cancels == cancels
    assert robot.script == []


@pytest.mark.parametrize('script, cancels', [
    ([None, None], 0), (['accepts', None, None], 1)])
def test_a_robot_that_stops_answering_is_an_error(order, script, cancels):
    robot = FakeRobot(script)
    with pytest.raises(RuntimeError):
        order(robot)
    assert robot.cancels == cancels


@pytest.mark.parametrize('script, warns', [
    (['accepts', KeyboardInterrupt(), DELIVERED], False),
    # Before the robot has accepted the order
    ([KeyboardInterrupt(), 'accepts', DELIVERED], False),
    (['accepts', KeyboardInterrupt(), None], True)])
def test_ctrl_c_cancels_the_delivery_and_waits_for_its_end(order, capsys, script, warns):
    robot = FakeRobot(script)
    with pytest.raises(KeyboardInterrupt):
        order(robot)
    assert robot.cancels == 1
    assert robot.script == []
    assert ('may still be moving' in capsys.readouterr().out) == warns


def test_ctrl_c_before_the_order_is_refused_leaves_nothing_to_cancel(order, capsys):
    robot = FakeRobot([KeyboardInterrupt(), 'refuses'])
    robot.accepted = False
    with pytest.raises(KeyboardInterrupt):
        order(robot)
    assert robot.cancels == 0
    assert 'may still be moving' not in capsys.readouterr().out


# Rows like run_deliveries.py writes: two gets with one box lost, and a stock that never docked
def delivery_metrics():
    def row(scenario, succeeded, error, picked, attempts, duration, knocked='0'):
        return dict.fromkeys(run_deliveries.FIELDS, '') | {
            'scenario': scenario, 'succeeded': succeeded, 'slot_error_m': error,
            'picked': picked, 'pick_attempts': attempts, 'duration_s': duration,
            'knocked': knocked}

    return delivery_success.compute([
        row('get', '1', '0.02', '1', '1', '90.0'), row('get', '1', '0.01', '1', '2', '110.0', '1'),
        # One grasp that ended without the box
        row('get', '0', '', '0', '1', '70.0'), row('stock', '0', '', '0', '0', '30.0')])


def test_delivery_summary_counts_failures_but_times_only_successes():
    get, stock = delivery_metrics()['scenarios']
    assert (get['trials'], get['succeeded'], get['success_rate']) == (3, 2, 66.7)
    assert (get['first_grasp_pct'], get['mean_duration_s']) == (33.3, 100.0)
    assert (get['mean_slot_error_cm'], get['worst_slot_error_cm'], get['knocked']) == (1.5, 2.0, 1)
    assert (stock['success_rate'], stock['first_grasp_pct'], stock['mean_duration_s']) == (
        0.0, None, None)
    assert delivery_metrics()['total']['success_rate'] == 50.0


def test_every_scenario_has_a_name_in_the_readme():
    assert set(update_readme.SCENARIO_NAMES) == {*run_deliveries.SCENARIOS, 'total'}


# Each summary goes through its own table, so a renamed key fails here and not when results are due
def test_every_summary_fits_its_readme_table(tmp_path):
    text = update_readme.nav_body(dict(nav_metrics(), unfinished_laps=3))
    assert 'Laps that did not finish: 3' in text
    assert '| lap02 | 1 | 0.0 | 0.0 | - | - | - |' in text
    assert '| **All laps** | 4 | 50.0 | 10.0 | 11.0 | 11.0 | 1.5 |' in text

    levels = focus_vs_blur.summarise([frame(0.0, 900.0, 1), frame(4.0, 100.0, 0)], 1600.0)
    text = update_readme.focus_body({'threshold': 1600.0, 'levels': levels})
    assert '| 4.0 | 100.0 | 100.0 | 100.0 | 0.0 | 100.0 |' in text
    assert 'below a score of 1600' in text

    level = detection_rate.summarise(2.0, 1, [inspection(0, '0.02'), inspection(2)])
    text = update_readme.detection_body({'levels': [level]})
    assert '| 2.0 | 1 | 2 | 50.0 | 50.0 | 0.0 | 0 | 0 | 2.0 | 2.0 |' in text

    text = update_readme.latency_body(latency_metrics(tmp_path))
    assert '| ArUco marker detection | 8 | 4.0 | 4.0 | 4.0 | 4.0 | 66.7 |' in text
    assert 'every 100 ms' in text

    text = update_readme.delivery_body(delivery_metrics())
    assert '| Get from a named shelf | 3 | 66.7 | 33.3 | 100.0 | 1.5 | 2.0 | 1 |' in text
    assert '| **All** | 4 | 50.0 | 33.3 | 100.0 | 1.5 | 2.0 | 1 |' in text

    errors = {'rms_cm': 1.9, 'max_cm': 4.9, 'rms_heading_deg': 0.2}
    setup = {'setup': 'untuned', 'controller': 'nav2', 'laps': 5, 'unfinished_laps': 1,
             'wheel_odom': {'rms_cm': 13.5}, 'ekf_odom': {'rms_cm': 12.7}, 'nav2_pose': errors}
    text = update_readme.localization_body({
        'setups': [setup, dict(setup, setup='other', controller='new')]})
    assert 'old settings, no EKF | Nav2 | 5 | 1 | 13.5 | 12.7 | 1.9 | 4.9 | 0.2 |' in text
    assert '| other | new | 5 | 1 |' in text

    model = {'model': 'small:4b', 'questions': 20, 'correct_pct': 95.0, 'confirmed_pct': 90.0,
             'wrong_unmarked': 1, 'mean_lookups': 0.8, 'mean_s': 36.1, 'max_s': 55.4}
    text = update_readme.assistant_body({'models': [model], 'answers': []})
    assert '| small:4b | 20 | 95.0 | 90.0 | 1 | 0.8 | 36.1 | 55.4 |' in text
