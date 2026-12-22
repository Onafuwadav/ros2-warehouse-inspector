# Compare Nav2's controller with the trained ones over the same laps, for results/learning.json

# Reads the laps of eval/run_laps.sh, one prefix per controller

# Start from root:
#   python3 eval/compare_controllers.py nav2 imitation --runs 10

import argparse
import math
import pathlib
import re

from common import load_waypoints, metadata, read_csv, rel, RUNS_DIR, write_result
import nav_success

# Less room than this counts as touching, since the laser is only right to about 1 cm (m)
TOUCHING_M = 0.01
# Touches closer together than this are one collision (s)
SAME_COLLISION_S = 2.0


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


# lap folder -> its rows as (name, inspection results, room)
# Raises SystemExit if a finished lap is not whole, another controller drove, or no scan was recorded
def read_lap(lap: pathlib.Path, controller: str) -> tuple:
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
    room = read_csv(lap / 'room.csv')
    if not room:
        raise SystemExit(f'{lap.name} has no laser scans')
    return lap.name, results, room


# rows of room.csv in time order -> how many times the robot touched something
def count_collisions(rows: list) -> int:
    touches = [float(r['stamp']) for r in rows if float(r['room_m']) < TOUCHING_M]
    return sum(1 for i, stamp in enumerate(touches)
               if i == 0 or stamp - touches[i - 1] > SAME_COLLISION_S)


# rows of room.csv -> least room around the robot (cm), None if nothing was ever in sight
def least_room_cm(rows: list) -> float | None:
    least = min(float(r['room_m']) for r in rows)
    return round(100 * least, 1) if math.isfinite(least) else None


# controller name, its finished and its unfinished laps from read_lap -> one row per lap
# An unfinished lap only says how close the robot came to things, not how it did
def lap_rows(controller: str, finished: list, unfinished: list) -> list:
    times = [nav_success.compute({name: results})['laps'][0] for name, results, _ in finished]
    return [{
        'controller': controller, **lap, 'finished': int('attempted' in lap),
        'collisions': count_collisions(room), 'least_room_cm': least_room_cm(room)}
        for lap, (_, _, room) in zip(
            times + [{'run': name} for name, _, _ in unfinished], finished + unfinished,
            strict=True)]


# controller name, its finished and its unfinished laps -> one row for the controller
# An unfinished lap has no time to compare, but its collisions count as well
def summarise(controller: str, finished: list, unfinished: list) -> dict:
    total = nav_success.compute({name: results for name, results, _ in finished})['total']
    rooms = [room for _, _, room in finished + unfinished]
    return {
        'controller': controller, 'laps': len(finished), 'unfinished_laps': len(unfinished),
        **{key: total[key] for key in ('attempted', 'success_rate', 'mean_lap_s',
                                       'mean_time_to_goal_s', 'max_time_to_goal_s')},
        'collisions': sum(count_collisions(room) for room in rooms),
        'least_room_cm': least_room_cm([row for room in rooms for row in room])}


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
        summaries.append(summarise(controller, finished, unfinished))
        table += lap_rows(controller, finished, unfinished)

    out = write_result('learning', metadata(__file__, all_runs), {'controllers': summaries}, table)
    print(f'wrote {rel(out)}')


if __name__ == '__main__':
    main()
