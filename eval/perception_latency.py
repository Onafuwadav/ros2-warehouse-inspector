# Processing time of each perception stage and share of camera frames processed, from recorded runs

# Start from root:
#   python3 eval/perception_latency.py --runs 10 --prefix blur0_
# Writes results/perception_latency.json

import argparse
import math
import pathlib

from common import latest_runs, load_camera, metadata, read_csv, rel, RUNS_DIR, write_result


# non-empty samples -> smallest one with at least percent % of them at or below it (nearest rank)
def percentile(values: list, percent: int) -> float:
    rank = max(1, math.ceil(percent * len(values) / 100))
    return sorted(values)[rank - 1]


# stage name and samples in ms -> mean, p95, max and how much of the frame interval p95 uses
def stage_stats(name: str, samples: list, interval_ms: float) -> dict:
    if not samples:
        return {'stage': name, 'frames': 0, 'mean_ms': None, 'p95_ms': None, 'max_ms': None,
                'p95_budget_pct': None, 'processed_pct': None}
    p95 = percentile(samples, 95)
    return {
        'stage': name,
        'frames': len(samples),
        'mean_ms': round(sum(samples) / len(samples), 2),
        'p95_ms': round(p95, 2),
        'max_ms': round(max(samples), 2),
        'p95_budget_pct': round(100 * p95 / interval_ms, 1),
        'processed_pct': None,
    }


# rows of each run and camera rate -> % of the frames sent between first and last row that got one
def processed_pct(rows_by_run: list, rate_hz: float) -> float | None:
    processed, sent = 0, 0
    for rows in rows_by_run:
        if rows:
            stamps = [float(r['stamp']) for r in rows]
            processed += len(stamps)
            sent += round((max(stamps) - min(stamps)) * rate_hz) + 1
    return round(100 * processed / sent, 1) if sent else None


# run folders and camera rate -> stats for ArUco detection, pose estimation and focus scoring
def compute(runs: list, rate_hz: float) -> dict:
    interval_ms = 1000.0 / rate_hz
    detection_runs = [read_csv(run / 'detection_frames.csv') for run in runs]
    focus_runs = [read_csv(run / 'focus.csv') for run in runs]
    detections = [r for rows in detection_runs for r in rows]
    detect = stage_stats(
        'ArUco marker detection', [float(r['detect_ms']) for r in detections], interval_ms)
    detect['processed_pct'] = processed_pct(detection_runs, rate_hz)
    # Frames without a marker skip solvePnP, so they would pull the pose time down
    pose = stage_stats(
        'Marker pose estimation',
        [float(r['pose_ms']) for r in detections if int(r['markers']) > 0], interval_ms)
    focus = stage_stats(
        'Image sharpness scoring',
        [float(r['score_ms']) for rows in focus_runs for r in rows], interval_ms)
    focus['processed_pct'] = processed_pct(focus_runs, rate_hz)
    return {
        'camera_rate_hz': rate_hz,
        'frame_interval_ms': round(interval_ms, 1),
        'stages': [detect, pose, focus],
    }


def main():
    parser = argparse.ArgumentParser(description='Perception processing time per frame')
    parser.add_argument('--runs', type=int, default=1)
    parser.add_argument('--prefix', default='')
    parser.add_argument('--runs-dir', type=pathlib.Path, default=RUNS_DIR)
    args = parser.parse_args()
    if args.runs < 1:
        parser.error('--runs must be at least 1')
    runs = latest_runs(args.runs, 'detection_frames', args.prefix, args.runs_dir)
    if not runs:
        raise SystemExit(f'No runs matching "{args.prefix}*" with detection_frames.csv '
                         f'in {rel(args.runs_dir)}')
    metrics = compute(runs, float(load_camera()['image']['rate_hz']))
    out = write_result('perception_latency', metadata(__file__, runs), metrics)
    print(f'wrote {rel(out)}')


if __name__ == '__main__':
    main()
