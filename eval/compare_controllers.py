# Compare Nav2's controller with the trained ones over the same laps, for results/learning.json

# Reads the laps of eval/run_laps.sh, one prefix per controller

# Start from root:
#   python3 eval/compare_controllers.py nav2 imitation --runs 10

import argparse
import math
import pathlib
import re
from typing import NamedTuple

from common import load_waypoints, metadata, read_csv, rel, RUNS_DIR, write_result
import nav_success
import numpy as np

# Less room than this counts as touching, since the laser is only right to about 1 cm (m)
TOUCHING_M = 0.01
# Touches closer together than this are one collision (s)
SAME_COLLISION_S = 2.0
# Slower than this the robot stands or turns on the spot (m/s), measured over steps this long (s)
STILL_MPS = 0.05
STEP_S = 0.2


# Rows of the tables that record_run.py writes for one lap
class Lap(NamedTuple):
    name: str
    results: list
    room: list
    odometry: list


# controller, number of laps -> folders of its newest laps in name order, unfinished ones as well
# Raises SystemExit if there are fewer laps, or if one was recorded without what is compared
def newest_laps(controller: str, count: int, runs_dir: pathlib.Path) -> list:
    # Numbers only, so that laps of nav2_slow are not taken for laps of nav2
    name = re.compile(rf'(unfinished_)?{re.escape(controller)}_\d+')
    laps = [lap for lap in runs_dir.glob('*') if name.fullmatch(lap.name)]
    if len(laps) < count:
        raise SystemExit(f'{controller} has {len(laps)} laps, not {count}')
    for lap in laps:
        for table in ('room.csv', 'controller.csv'):
            if not (lap / table).exists():
                raise SystemExit(f'{lap.name} has no {table}, so record it again')
    newest = sorted(laps, key=lambda lap: (lap / 'room.csv').stat().st_mtime_ns)[-count:]
    return sorted(newest)


def is_finished(lap: pathlib.Path) -> bool:
    return not lap.name.startswith('unfinished_')


# Raises SystemExit if a finished lap is not whole, another controller drove, or data is missing
def read_lap(lap: pathlib.Path, controller: str) -> Lap:
    results = read_csv(lap / 'inspection_results.csv')
    stops = len(load_waypoints())
    if is_finished(lap) and len(results) != stops:
        raise SystemExit(f'{lap.name} has {len(results)} of {stops} waypoints')
    drivers = {row['controller'] for row in read_csv(lap / 'controller.csv')}
    # Every trained network drives through policy_node
    expected = 'nav2' if controller.startswith('nav2') else 'policy'
    # A lap that failed before its first waypoint does not say who drove
    if drivers - {expected}:
        raise SystemExit(f"{lap.name} was driven by {' and '.join(sorted(drivers))}, "
                         f'not by {expected}')
    room, odometry = (read_csv(lap / f'{table}.csv') for table in ('room', 'wheel_odom'))
    if not (room and odometry):
        raise SystemExit(f"{lap.name} has no {'odometry' if room else 'laser scans'}")
    return Lap(lap.name, results, room, odometry)


# rows of room.csv in time order -> how many times the robot touched something
def count_collisions(rows: list) -> int:
    touches = [float(r['stamp']) for r in rows if float(r['room_m']) < TOUCHING_M]
    return sum(1 for i, stamp in enumerate(touches)
               if i == 0 or stamp - touches[i - 1] > SAME_COLLISION_S)


# rows of room.csv -> least room around the robot (cm), None if nothing was ever in sight
def least_room_cm(rows: list) -> float | None:
    least = min(float(r['room_m']) for r in rows)
    return round(100 * least, 1) if math.isfinite(least) else None


# finished lap -> metres driven and s stood still between its first and last shelf, no inspections
def movement(lap: Lap) -> tuple:
    stamps, x, y = np.array([[float(r[key]) for key in ('stamp', 'x', 'y')]
                             for r in lap.odometry]).T
    times = np.arange(float(lap.results[0]['stamp']), float(lap.results[-1]['stamp']), STEP_S)
    steps = np.hypot(*(np.diff(np.interp(times, stamps, places)) for places in (x, y)))
    middles = times[:-1] + STEP_S / 2
    # A result is stamped when its inspection ends
    inspecting = np.any([
        (middles > float(r['stamp']) - float(r['dwell_s'])) & (middles <= float(r['stamp']))
        for r in lap.results], axis=0)
    still = ~inspecting & (steps < STILL_MPS * STEP_S)
    return round(float(steps[~inspecting].sum()), 1), round(float(still.sum() * STEP_S), 1)


# controller name, its finished and its unfinished laps -> one row per lap
# An unfinished lap only says how close the robot came to things, not how it did
def lap_rows(controller: str, finished: list, unfinished: list) -> list:
    rows = []
    for lap in finished + unfinished:
        row = {'controller': controller, 'run': lap.name, 'finished': int(lap in finished),
               'collisions': count_collisions(lap.room), 'least_room_cm': least_room_cm(lap.room)}
        if lap in finished:
            row['distance_m'], row['still_s'] = movement(lap)
            row |= nav_success.compute({lap.name: lap.results})['laps'][0]
        rows.append(row)
    return rows


# controller name, its laps and their rows from lap_rows -> one row for the controller
def summarise(controller: str, finished: list, unfinished: list, rows: list) -> dict:
    total = nav_success.compute({lap.name: lap.results for lap in finished})['total']
    return {
        'controller': controller, 'laps': len(finished), 'unfinished_laps': len(unfinished),
        **{key: total[key] for key in ('attempted', 'success_rate', 'mean_lap_s',
                                       'mean_time_to_goal_s', 'max_time_to_goal_s')},
        **{f'mean_{key}': round(sum(r[key] for r in rows if r['finished']) / len(finished), 1)
           for key in ('distance_m', 'still_s')},
        'collisions': sum(r['collisions'] for r in rows),
        'least_room_cm': least_room_cm([row for lap in finished + unfinished for row in lap.room])}


def main():
    parser = argparse.ArgumentParser(description='Compare controllers over the same laps')
    parser.add_argument('controllers', nargs='+',
                        help='prefixes of the laps without the last _, those that start with nav2 '
                             'are driven by Nav2 and all others by a network')
    parser.add_argument('--runs', type=int, default=10)
    parser.add_argument('--runs-dir', type=pathlib.Path, default=RUNS_DIR)
    args = parser.parse_args()
    if args.runs < 1:
        parser.error('--runs must be at least 1')
    if len(set(args.controllers)) < len(args.controllers):
        parser.error('each controller can only be named once')

    all_runs, summaries, table = [], [], []
    for controller in args.controllers:
        runs = newest_laps(controller, args.runs, args.runs_dir)
        finished = [read_lap(run, controller) for run in runs if is_finished(run)]
        unfinished = [read_lap(run, controller) for run in runs if not is_finished(run)]
        if not finished:
            raise SystemExit(f'{controller} did not finish any of its {len(runs)} laps')
        all_runs += runs
        rows = lap_rows(controller, finished, unfinished)
        summaries.append(summarise(controller, finished, unfinished, rows))
        table += rows

    out = write_result('learning', metadata(__file__, all_runs), {'controllers': summaries}, table)
    print(f'wrote {rel(out)}')


if __name__ == '__main__':
    main()
