# Compute nav success, time to goal and dwell per lap, written to results/nav_success.json

# Start from root:
#   python3 eval/nav_success.py blur0 --runs 10

import argparse
import pathlib
from statistics import mean

from common import is_finished, metadata, newest_laps, read_csv, rel, RUNS_DIR, write_result

NAV_FAILED = 4


# result rows of one lap -> waypoints reached, first to last result, time to goal and dwells (s)
def lap_stats(rows: list) -> dict:
    rows = sorted(rows, key=lambda r: float(r['stamp']))
    legs, dwells = [], []
    reached = 0

    # pair current and previous waypoints together
    for prev, cur in zip([None] + rows[:-1], rows):

        # filter failures
        if int(cur['status']) == NAV_FAILED:
            continue

        reached += 1
        dwells.append(float(cur['dwell_s']))

        if prev is not None:
            legs.append(float(cur['stamp']) - float(prev['stamp'])
                        - float(cur['dwell_s']))

    return {
        'attempted': len(rows),
        'reached': reached,
        'duration_s': float(rows[-1]['stamp']) - float(rows[0]['stamp']),
        'legs': legs,
        'dwells': dwells,
    }


# formats raw numbers into clean metrics, where None means nothing was measured
def summarise(name: str, attempted, reached, duration, legs, dwells) -> dict:
    return {
        'run': name,
        'attempted': attempted,
        'success_rate': round(100 * reached / attempted, 1) if attempted else None,
        'mean_time_to_goal_s': round(mean(legs), 1) if legs else None,
        'max_time_to_goal_s': round(max(legs), 1) if legs else None,
        'mean_dwell_s': round(mean(dwells), 1) if dwells else None,
        'time_s': round(duration, 1),
    }


# combine runs for total summary
def compute(rows_by_run: dict) -> dict:
    stats = {name: lap_stats(rows) for name, rows in sorted(rows_by_run.items()) if rows}
    laps = [summarise(n, s['attempted'], s['reached'], s['duration_s'],
                      s['legs'], s['dwells']) for n, s in stats.items()]
    all_s = stats.values()
    total = summarise(
        'total',
        sum(s['attempted'] for s in all_s),
        sum(s['reached'] for s in all_s),
        sum(s['duration_s'] for s in all_s),
        [leg for s in all_s for leg in s['legs']],
        [d for s in all_s for d in s['dwells']],
    )
    total['mean_lap_s'] = (
        round(sum(s['duration_s'] for s in all_s) / len(laps), 1) if laps else None
    )
    return {'laps': laps, 'total': total}


def main():
    parser = argparse.ArgumentParser(description='Navigation reliability and mission timing')
    parser.add_argument('laps', help='prefix of the laps without the last _')
    parser.add_argument('--runs', type=int, default=10)
    parser.add_argument('--runs-dir', type=pathlib.Path, default=RUNS_DIR)
    args = parser.parse_args()
    if args.runs < 1:
        parser.error('--runs must be at least 1')
    runs = newest_laps(args.laps, args.runs, ('inspection_results',), args.runs_dir)
    rows_by_run = {
        run.name: read_csv(run / 'inspection_results.csv') for run in runs if is_finished(run)}
    if not rows_by_run:
        raise SystemExit(f'{args.laps} did not finish any of its {len(runs)} laps')
    for name, rows in rows_by_run.items():
        if not rows:
            raise SystemExit(f'{name} has no rows in inspection_results.csv, so record it again')
    metrics = compute(rows_by_run)
    metrics['unfinished_laps'] = len(runs) - len(rows_by_run)

    # saves to results/nav_success.json
    out = write_result('nav_success', metadata(__file__, runs), metrics)
    print(f'wrote {rel(out)}')


if __name__ == '__main__':
    main()
