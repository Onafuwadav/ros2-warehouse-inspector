# Unit tests for the eval maths, on hand-made rows with results worked out by hand

# Start from root:
#   python3 -m pytest eval/tests

import csv
import os
import subprocess

import capture_frames
import common
import cv2
import detection_rate
import focus_vs_blur
from inspector_interfaces.msg import (
    FocusScore, InspectionResult, MarkerDetection, MarkerDetectionArray)
import nav_success
import numpy as np
import perception_latency
import pytest
import rclpy
import record_run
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


# folder, table name and rows as dicts -> CSV like record_run.py writes, header only for no rows
def write_table(run, name, fields, rows=()):
    run.mkdir(exist_ok=True)
    with open(run / f'{name}.csv', 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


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
    x, y, yaw = capture_frames.map_to_world(3.0, 0.0, 0.5, spawn)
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
def test_results_scripts_read_what_the_recorder_writes(tmp_path):
    rclpy.init()
    recorder = record_run.Recorder(tmp_path / 'blur0_01')
    try:
        result = InspectionResult(shelf='shelf_A1', dwell_time_s=0.5, marker_position_error_m=0.03)
        result.header.stamp.sec = 7
        recorder._on_result(result)
        recorder._on_focus(FocusScore(tenengrad=900.0, score_time_ms=2.0))
        recorder._on_det(MarkerDetectionArray(
            detections=[MarkerDetection(marker_id=3)], detect_time_ms=5.0, pose_time_ms=1.0))
    finally:
        recorder.close()
        recorder.destroy_node()
        rclpy.shutdown()

    (sigma, runs), = detection_rate.group_runs(tmp_path).items()
    rows = common.read_csv(runs[0] / 'inspection_results.csv')
    assert detection_rate.summarise(sigma, 1, rows)['mean_position_error_cm'] == 3.0
    assert nav_success.compute({'blur0_01': rows})['total']['mean_dwell_s'] == 0.5
    stages = perception_latency.compute(runs, 10.0)['stages']
    assert [stage['mean_ms'] for stage in stages] == [5.0, 1.0, 2.0]


# Each summary goes through its own table, so a renamed key fails here and not when results are due
def test_every_summary_fits_its_readme_table(tmp_path):
    text = update_readme.nav_body(nav_metrics())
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
