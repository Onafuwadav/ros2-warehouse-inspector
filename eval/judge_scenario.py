# Hold the newest runs of a scenario against eval/limits.yaml, for eval/run_scenarios.sh

# Writes eval/runs/scenarios/<scenario>.json, and .png with the paths of a patrol
# Exits 3 if a limit is broken, and 2 if there is nothing to judge or it was not this scenario

# Start from root:
#   python3 eval/judge_scenario.py patrol

import argparse
import json
import math
import pathlib
from statistics import mean
import sys

from common import (
    is_finished, latest_runs, load_spawn_pose, load_waypoints, metadata, newest_laps, read_csv,
    RUNS_DIR)
from compare_controllers import count_collisions, least_room_cm
from detection_rate import STATUS_NAMES
from draw_laps import draw_laps
from limits import DELIVERIES, is_kept, limit_text, load_limits, METRICS, with_spread
from localization_error import lap_errors, POSE_TABLES
import nav_success

LAPS = 3
TABLES = ('inspection_results', 'room', 'controller', *POSE_TABLES)
# A robot that starts closer than this to its usual place is not astray
ASTRAY_M = 0.3


# folder of a lap, number of stops and spawn pose -> its metrics, None for what was not measured
# Stops that an unfinished lap never came to count as not reached
def lap_metrics(lap: pathlib.Path, stops: int, spawn: dict) -> dict:
    rows = read_csv(lap / 'inspection_results.csv')
    room = read_csv(lap / 'room.csv')
    statuses = [STATUS_NAMES[int(row['status'])] for row in rows]
    # -1 means the marker position was never measured
    marker_errors = [e for e in (float(row['position_error_m']) for row in rows) if e >= 0]
    pose = lap_errors(lap, spawn)['nav2_pose']
    return {
        'finished_pct': 100 * is_finished(lap),
        'stops_pct': 100 * (len(rows) - statuses.count('NAV_FAILED')) / stops,
        'read_pct': 100 * statuses.count('OK') / stops,
        'blurry_pct': 100 * statuses.count('BLURRY') / stops,
        'lap_s': nav_success.lap_stats(rows)['duration_s'] if is_finished(lap) and rows else None,
        'collisions': count_collisions(room) if room else None,
        'least_room_cm': least_room_cm(room) if room else None,
        'pose_error_cm': pose['rms_cm'],
        'end_error_cm': pose['end_cm'],
        'marker_error_cm': 100 * mean(marker_errors) if marker_errors else None,
    }


# row of deliveries.csv -> its metrics, None for what was not measured
def delivery_metrics(row: dict) -> dict:
    succeeded, attempts = row['succeeded'] == '1', int(row['pick_attempts'])
    return {
        'delivered_pct': 100 * succeeded,
        # A robot that never reached for the box says nothing about grasping
        'first_grasp_pct': 100 * (row['picked'] == '1' and attempts == 1) if attempts else None,
        'delivery_s': float(row['duration_s']) if succeeded else None,
        'slot_error_cm': 100 * float(row['slot_error_m']) if succeeded else None,
        'knocked': int(row['knocked']),
    }


# metrics of each lap or delivery -> metric to its value over all of them, and that of each
def summarise(parts: list) -> dict:
    summary = {}
    for metric in parts[0]:
        each = [part[metric] for part in parts]
        measured = [value for value in each if value is not None]
        summary[metric] = {
            'value': METRICS[metric].join(measured) if measured else None, 'each': each}
    return summary


# summary and limits -> names of the metrics that break theirs
# Raises KeyError if the scenario does not measure one
def broken_limits(summary: dict, limits: dict) -> list:
    return [metric for metric, limit in limits.items()
            if not is_kept(summary[metric]['value'], limit)]


# summary -> the same with values that are short enough to read
def rounded(summary: dict) -> dict:
    def short(value):
        return value if value is None else round(value, 2)
    return {metric: {'value': short(result['value']), 'each': [short(v) for v in result['each']]}
            for metric, result in summary.items()}


# scenario, its laps and spawn pose -> SystemExit if a lap is of something else or has no scans
# Otherwise a setting that stops working would turn the scenario into a plain patrol
def check_laps(name: str, laps: list, spawn: dict):
    for lap in laps:
        if is_finished(lap) and not read_csv(lap / 'room.csv'):
            raise SystemExit(f'{lap.name} has no laser scans')
        drivers = {row['controller'] for row in read_csv(lap / 'controller.csv')}
        if name == 'trained' and 'nav2' in drivers:
            raise SystemExit(f'{lap.name} was driven by Nav2 and not by the network')
        if name != 'trained' and drivers - {'nav2'}:
            raise SystemExit(f'{lap.name} was not driven by Nav2')
        start = read_csv(lap / 'ground_truth.csv')[0]
        offset = math.dist((float(start['x']), float(start['y'])), (spawn['x'], spawn['y']))
        if name == 'astray' and offset < ASTRAY_M:
            raise SystemExit(f'{lap.name} started at the usual place')


# scenario, folder of the runs, and where a picture of its laps goes
# -> its newest runs and the metrics of each lap or delivery, SystemExit if there are none
def measure(name: str, runs_dir: pathlib.Path, picture: pathlib.Path) -> tuple:
    if name == DELIVERIES:
        runs = latest_runs(1, 'deliveries', 'boxes_', runs_dir)
        if not runs:
            raise SystemExit('there are no deliveries of this scenario')
        return runs, [delivery_metrics(row) for row in read_csv(runs[0] / 'deliveries.csv')]
    laps = newest_laps(name, LAPS, TABLES, runs_dir)
    waypoints, spawn = load_waypoints(), load_spawn_pose()
    parts = [lap_metrics(lap, len(waypoints), spawn) for lap in laps]
    check_laps(name, laps, spawn)
    draw_laps(laps, waypoints, spawn, picture)
    return laps, parts


def main():
    scenarios = load_limits()
    parser = argparse.ArgumentParser(description='Hold a scenario against its limits')
    parser.add_argument('scenario', choices=scenarios)
    parser.add_argument('--restarts', type=int, default=0,
                        help='how often Nav2 had to be started again')
    parser.add_argument('--runs-dir', type=pathlib.Path, default=RUNS_DIR)
    args = parser.parse_args()
    limits = scenarios[args.scenario]['limits']

    out = args.runs_dir / 'scenarios' / f'{args.scenario}.json'
    out.parent.mkdir(parents=True, exist_ok=True)
    try:
        runs, parts = measure(args.scenario, args.runs_dir, out.with_suffix('.png'))
    except SystemExit as e:
        print(e, file=sys.stderr)
        sys.exit(2)

    summary = summarise(parts)
    broken = broken_limits(summary, limits)
    summary = rounded(summary)
    with open(out, 'w') as f:
        json.dump({'meta': metadata(__file__, runs), 'scenario': args.scenario,
                   'nav2_restarts': args.restarts, 'limits': limits, 'broken': broken,
                   'metrics': summary}, f, indent=2)
        f.write('\n')
    for metric, result in summary.items():
        limit = f' ({limit_text(limits[metric], metric)})' if metric in limits else ''
        mark = 'BROKEN' if metric in broken else ''
        print(f'{mark:6} {METRICS[metric].label}: {with_spread(result, metric)}{limit}')
    sys.exit(3 if broken else 0)


if __name__ == '__main__':
    main()
