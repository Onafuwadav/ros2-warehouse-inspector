# Compare pose estimates with Gazebo's true pose, written to results/localization_error.json

# Reads the laps of eval/run_laps.sh, one prefix per localisation setup. The odometry is averaged
# over all of them, since the setups only change what is made of it

# Start from root:
#   python3 eval/localization_error.py untuned wheels tuned --runs 5

import argparse
import math
import pathlib

from common import (
    is_finished, load_spawn_pose, map_to_world, metadata, newest_laps, read_csv, rel, RUNS_DIR,
    write_result)
import numpy as np

ODOMETRY = ('wheel_odom', 'ekf_odom')
TABLES = (*ODOMETRY, 'nav2_pose', 'ground_truth')


# angles (rad) -> the same angles between -pi and pi
def wrap(angles: np.ndarray) -> np.ndarray:
    return (angles + math.pi) % (2 * math.pi) - math.pi


# rows of a pose table -> stamps (s) and poses (x, y, yaw) in time order, each stamp once
def poses(rows: list) -> tuple:
    table = np.array([[float(r[key]) for key in ('stamp', 'x', 'y', 'yaw')] for r in rows])
    stamps, first = np.unique(table[:, 0], return_index=True)
    return stamps, table[first, 1:]


# rows of an estimate and of the true pose -> both as poses at the stamps of the estimate
# Stamps outside the time of the true poses are left out, ValueError if that leaves none
def align(estimate: list, truth: list) -> tuple:
    stamps, estimated = poses(estimate)
    true_stamps, true = poses(truth)
    inside = (stamps >= true_stamps[0]) & (stamps <= true_stamps[-1])
    if not inside.any():
        raise ValueError('the estimate and the true pose were never recorded at the same time')
    # Unwrapped, or halfway between pi and -pi would be 0
    true[:, 2] = np.unwrap(true[:, 2])
    return estimated[inside], np.stack(
        [np.interp(stamps[inside], true_stamps, column) for column in true.T], axis=1)


# poses in the odometry frame and true poses -> the odometry in the world, from the true start on
def from_true_start(odometry: np.ndarray, true: np.ndarray) -> np.ndarray:
    turn = true[0, 2] - odometry[0, 2]
    x, y = (odometry[:, :2] - odometry[0, :2]).T
    origin = {'x': true[0, 0], 'y': true[0, 1], 'yaw': turn}
    return np.stack(map_to_world(x, y, odometry[:, 2], origin), axis=1)


# poses and true poses, both in the world -> errors of one lap
def errors(estimated: np.ndarray, true: np.ndarray) -> dict:
    distance = np.hypot(*(estimated - true)[:, :2].T)
    heading = np.degrees(wrap(estimated[:, 2] - true[:, 2]))
    return {
        'rms_cm': round(float(100 * np.sqrt(np.mean(distance ** 2))), 2),
        'max_cm': round(float(100 * distance.max()), 2),
        'end_cm': round(float(100 * distance[-1]), 2),
        'rms_heading_deg': round(float(np.sqrt(np.mean(heading ** 2))), 3)}


# folder of a lap and spawn pose -> errors of each estimate in it
# Raises SystemExit if a table is empty, or if its poses are from another time than the true ones
def lap_errors(lap: pathlib.Path, spawn: dict) -> dict:
    tables = {name: read_csv(lap / f'{name}.csv') for name in TABLES}
    for name, rows in tables.items():
        if not rows:
            raise SystemExit(f'{lap.name} has no poses in {name}.csv, so record it again')
    lap_result = {}
    for name in (*ODOMETRY, 'nav2_pose'):
        try:
            estimated, true = align(tables[name], tables['ground_truth'])
        except ValueError as e:
            raise SystemExit(f'{lap.name}, {name}.csv: {e}') from e
        if name in ODOMETRY:
            in_world = from_true_start(estimated, true)
        else:
            in_world = np.stack(map_to_world(*estimated.T, spawn), axis=1)
        lap_result[name] = errors(in_world, true)
    return lap_result


# name of a pose source, its errors in every finished lap, and number of unfinished ones -> one row
# All laps count the same
def summarise(source: str, laps: list, unfinished: int) -> dict:
    mean_square = {key: float(np.mean([lap[key] ** 2 for lap in laps]))
                   for key in ('rms_cm', 'rms_heading_deg')}
    return {
        'source': source, 'laps': len(laps), 'unfinished_laps': unfinished,
        'rms_cm': round(math.sqrt(mean_square['rms_cm']), 1),
        'max_cm': round(max(lap['max_cm'] for lap in laps), 1),
        'mean_end_cm': round(float(np.mean([lap['end_cm'] for lap in laps])), 1),
        'rms_heading_deg': round(math.sqrt(mean_square['rms_heading_deg']), 2)}


def main():
    parser = argparse.ArgumentParser(description="Compare pose estimates with Gazebo's true pose")
    parser.add_argument('setups', nargs='+', help='prefixes of the laps without the last _')
    parser.add_argument('--runs', type=int, default=5, help='newest laps to use of each setup')
    parser.add_argument('--runs-dir', type=pathlib.Path, default=RUNS_DIR)
    args = parser.parse_args()
    if args.runs < 1:
        parser.error('--runs must be at least 1')
    if len(set(args.setups)) < len(args.setups):
        parser.error('each setup can only be named once')

    spawn = load_spawn_pose()
    all_runs, laps, unfinished, table = [], {}, {}, []
    for setup in args.setups:
        runs = newest_laps(setup, args.runs, TABLES, args.runs_dir)
        finished = [run for run in runs if is_finished(run)]
        if not finished:
            raise SystemExit(f'{setup} did not finish any of its {len(runs)} laps')
        all_runs += runs
        unfinished[setup] = len(runs) - len(finished)
        laps[setup] = [lap_errors(run, spawn) for run in finished]
        table += [{'run': run.name, 'source': source, **result}
                  for run, lap in zip(finished, laps[setup]) for source, result in lap.items()]

    every_lap = [lap for setup in args.setups for lap in laps[setup]]
    sources = [summarise(name, [lap[name] for lap in every_lap], sum(unfinished.values()))
               for name in ODOMETRY]
    sources += [summarise(setup, [lap['nav2_pose'] for lap in laps[setup]], unfinished[setup])
                for setup in args.setups]
    out = write_result(
        'localization_error', metadata(__file__, all_runs), {'sources': sources}, table)
    print(f'wrote {rel(out)}')


if __name__ == '__main__':
    main()
