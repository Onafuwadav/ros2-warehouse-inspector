# Compare Nav2's controller with the trained ones over the same laps, for results/learning.json

# Reads the laps of eval/run_laps.sh, one prefix per controller

# Start from root:
#   python3 eval/compare_controllers.py nav2 imitation --runs 10

import argparse
import math
import pathlib

from common import metadata, read_csv, rel, RUNS_DIR, write_result
import nav_success

# Less room than this counts as touching, since the laser is only right to about 1 cm (m)
TOUCHING_M = 0.01
# Touches closer together than this are one collision (s)
SAME_COLLISION_S = 2.0


# controller, number of laps -> folders of its newest laps in name order, unfinished ones as well
# Raises SystemExit if there are fewer laps, or if one was recorded without the laser
def newest_laps(controller: str, count: int, runs_dir: pathlib.Path) -> list:
    laps = [lap for prefix in ('', 'unfinished_')
            for lap in runs_dir.glob(f'{prefix}{controller}_*')]
    if len(laps) < count:
        raise SystemExit(f'{controller} has {len(laps)} laps, not {count}')
    for lap in laps:
        if not (lap / 'room.csv').exists():
            raise SystemExit(f'{lap.name} has no room.csv, so record it again')
    newest = sorted(laps, key=lambda lap: (lap / 'room.csv').stat().st_mtime_ns)[-count:]
    return sorted(newest)


# lap folder -> its rows as (name, inspection results, room)
# Raises SystemExit if the lap has no data, or if another controller drove
def read_lap(lap: pathlib.Path, controller: str) -> tuple:
    drivers = {row['controller'] for row in read_csv(lap / 'controller.csv')}
    # Every trained network drives through policy_node
    expected = 'nav2' if controller == 'nav2' else 'policy'
    if drivers != {expected}:
        raise SystemExit(f"{lap.name} was driven by {' and '.join(sorted(drivers)) or 'nobody'}, "
                         f'not by {expected}')
    room = read_csv(lap / 'room.csv')
    if not room:
        raise SystemExit(f'{lap.name} has no laser scans')
    return lap.name, read_csv(lap / 'inspection_results.csv'), room


# rows of room.csv in time order -> how many times the robot touched something
def count_collisions(rows: list) -> int:
    touches = [float(r['stamp']) for r in rows if float(r['room_m']) < TOUCHING_M]
    return sum(1 for i, stamp in enumerate(touches)
               if i == 0 or stamp - touches[i - 1] > SAME_COLLISION_S)


# rows of room.csv -> least room around the robot (cm), None if nothing was ever in sight
def least_room_cm(rows: list) -> float | None:
    least = min(float(r['room_m']) for r in rows)
    return round(100 * least, 1) if math.isfinite(least) else None


# controller name and its finished laps from read_lap -> one row per lap
def lap_rows(controller: str, laps: list) -> list:
    return [{
        'controller': controller, **nav_success.compute({name: results})['laps'][0],
        'collisions': count_collisions(room), 'least_room_cm': least_room_cm(room)}
        for name, results, room in laps]


# the same laps, their rows, and how many more did not finish -> one row for the controller
def summarise(controller: str, laps: list, rows: list, unfinished: int) -> dict:
    total = nav_success.compute({name: results for name, results, _ in laps})['total']
    return {
        'controller': controller, 'laps': len(laps), 'unfinished_laps': unfinished,
        **{key: total[key] for key in ('attempted', 'success_rate', 'mean_lap_s',
                                       'mean_time_to_goal_s', 'max_time_to_goal_s')},
        'collisions': sum(r['collisions'] for r in rows),
        'least_room_cm': least_room_cm([row for _, _, room in laps for row in room])}


def main():
    parser = argparse.ArgumentParser(description='Compare controllers over the same laps')
    parser.add_argument('controllers', nargs='+', help='prefixes of the laps, such as nav2')
    parser.add_argument('--runs', type=int, default=10)
    parser.add_argument('--runs-dir', type=pathlib.Path, default=RUNS_DIR)
    args = parser.parse_args()
    if args.runs < 1:
        parser.error('--runs must be at least 1')

    all_runs, summaries, table = [], [], []
    for controller in args.controllers:
        runs = newest_laps(controller, args.runs, args.runs_dir)
        # An unfinished lap has no lap time to compare, so it is counted instead of left out
        finished = [run for run in runs if not run.name.startswith('unfinished_')]
        if not finished:
            raise SystemExit(f'{controller} did not finish any of its {len(runs)} laps')
        laps = [read_lap(run, controller) for run in finished]
        rows = lap_rows(controller, laps)
        all_runs += runs
        summaries.append(summarise(controller, laps, rows, len(runs) - len(finished)))
        table += rows

    out = write_result('learning', metadata(__file__, all_runs), {'controllers': summaries}, table)
    print(f'wrote {rel(out)}')


if __name__ == '__main__':
    main()
