# Compare Nav2's controller with the trained ones over the same laps, for results/learning.json

# Reads the laps of eval/run_laps.sh, one prefix per controller

# Start from root:
#   python3 eval/compare_controllers.py nav2 imitation --runs 10

import argparse
import pathlib

from common import latest_runs, metadata, read_csv, rel, RUNS_DIR, write_result
import nav_success

# Less room than this counts as touching, since the laser is only right to about 1 cm (m)
TOUCHING_M = 0.01
# Touches closer together than this are one collision (s)
SAME_COLLISION_S = 2.0


# rows of room.csv in time order -> how many times the robot touched something
def count_collisions(rows: list) -> int:
    touches = [float(r['stamp']) for r in rows if float(r['room_m']) < TOUCHING_M]
    return sum(1 for i, stamp in enumerate(touches)
               if i == 0 or stamp - touches[i - 1] > SAME_COLLISION_S)


# controller name and its laps as (name, inspection results, room rows) -> one row per lap
def lap_rows(controller: str, laps: list) -> list:
    rows = []
    for name, results, room in laps:
        if not room:
            raise ValueError(f'{name} has no laser scans')
        lap = nav_success.compute({name: results})['laps'][0]
        rows.append({
            'controller': controller, **lap, 'collisions': count_collisions(room),
            'least_room_cm': round(100 * min(float(r['room_m']) for r in room), 1)})
    return rows


# the same laps, and how many more did not finish -> one row for the controller
def summarise(controller: str, laps: list, unfinished: int) -> dict:
    rows = lap_rows(controller, laps)
    total = nav_success.compute({name: results for name, results, _ in laps})['total']
    return {
        'controller': controller, 'laps': len(laps), 'unfinished_laps': unfinished,
        **{key: total[key] for key in ('attempted', 'success_rate', 'mean_lap_s',
                                       'mean_time_to_goal_s', 'max_time_to_goal_s')},
        'collisions': sum(r['collisions'] for r in rows),
        'least_room_cm': min(r['least_room_cm'] for r in rows)}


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
        runs = latest_runs(args.runs, 'inspection_results', f'{controller}_', args.runs_dir)
        if len(runs) < args.runs:
            raise SystemExit(f'{controller} has {len(runs)} finished laps, not {args.runs}')
        laps = [(run.name, read_csv(run / 'inspection_results.csv'), read_csv(run / 'room.csv'))
                for run in runs]
        all_runs += runs
        # They have no lap time to compare, so they are counted instead of silently left out
        unfinished = len(list(args.runs_dir.glob(f'unfinished_{controller}_*')))
        summaries.append(summarise(controller, laps, unfinished))
        table += lap_rows(controller, laps)

    out = write_result('learning', metadata(__file__, all_runs), {'controllers': summaries}, table)
    print(f'wrote {rel(out)}')


if __name__ == '__main__':
    main()
