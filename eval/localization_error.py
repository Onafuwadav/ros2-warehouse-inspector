# Compare pose estimates with Gazebo's true pose, written to results/localization_error.json

# Reads the laps of eval/run_laps.sh, one prefix per localisation setup

# Start from root:
#   python3 eval/localization_error.py untuned wheels tuned network --runs 5

import argparse
import math
import pathlib

from common import (
    is_finished, load_spawn_pose, map_to_world, metadata, newest_laps, read_csv, rel, RUNS_DIR,
    write_result)
import numpy as np

ODOMETRY = ('wheel_odom', 'ekf_odom')
SOURCES = (*ODOMETRY, 'nav2_pose')
POSE_TABLES = (*SOURCES, 'ground_truth')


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
    tables = {name: read_csv(lap / f'{name}.csv') for name in POSE_TABLES}
    for name, rows in tables.items():
        if not rows:
            raise SystemExit(f'{lap.name} has no poses in {name}.csv, so record it again')
    lap_result = {}
    for name in SOURCES:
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


# laps of one setup, at least one of them finished -> name of the controller that drove them
# Raises SystemExit if two controllers drove, or if a finished lap does not say who did
def driver(laps: list) -> str:
    drivers = set()
    for lap in laps:
        rows = read_csv(lap / 'controller.csv')
        # A lap that failed before its first waypoint does not say who drove
        if not rows and is_finished(lap):
            raise SystemExit(f'{lap.name} does not say who drove, so record it again')
        drivers |= {row['controller'] for row in rows}
    if len(drivers) > 1:
        names = ' and '.join(sorted(drivers))
        raise SystemExit(f'{laps[0].name} to {laps[-1].name} need one driver, not {names}')
    return drivers.pop()


# errors of one pose source in every finished lap -> one summary, all laps count the same
def summarise(laps: list) -> dict:
    def rms(key):
        return math.sqrt(np.mean([lap[key] ** 2 for lap in laps]))
    return {
        'rms_cm': round(rms('rms_cm'), 1),
        'max_cm': round(max(lap['max_cm'] for lap in laps), 1),
        'mean_end_cm': round(float(np.mean([lap['end_cm'] for lap in laps])), 1),
        'rms_heading_deg': round(rms('rms_heading_deg'), 2)}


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
    all_runs, summaries, table = [], [], []
    for setup in args.setups:
        runs = newest_laps(setup, args.runs, (*POSE_TABLES, 'controller'), args.runs_dir)
        finished = [run for run in runs if is_finished(run)]
        if not finished:
            raise SystemExit(f'{setup} did not finish any of its {len(runs)} laps')
        all_runs += runs
        laps = [lap_errors(run, spawn) for run in finished]
        summaries.append({
            'setup': setup, 'controller': driver(runs), 'laps': len(laps),
            'unfinished_laps': len(runs) - len(laps),
            **{source: summarise([lap[source] for lap in laps]) for source in SOURCES}})
        table += [{'run': run.name, 'source': source, **result}
                  for run, lap in zip(finished, laps) for source, result in lap.items()]

    out = write_result(
        'localization_error', metadata(__file__, all_runs), {'setups': summaries}, table)
    print(f'wrote {rel(out)}')


if __name__ == '__main__':
    main()
