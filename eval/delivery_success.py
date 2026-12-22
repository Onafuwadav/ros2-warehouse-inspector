# Success, grasps and timing of the deliveries run_deliveries.py logged
# Writes results/delivery_success.json, and every trial to results/delivery_success.csv

# Start from root:
#   python3 eval/delivery_success.py --runs 3

import argparse
import pathlib
from statistics import mean

from common import latest_runs, metadata, read_csv, rel, RUNS_DIR, write_result


# name and its trials -> one table row, where None means nothing was measured
def summarise(name: str, rows: list) -> dict:
    done = [r for r in rows if r['succeeded'] == '1']
    # A trial that never reached for a box says nothing about grasping
    grasped = [r for r in rows if int(r['pick_attempts']) > 0]
    errors_cm = [100 * float(r['slot_error_m']) for r in done]
    return {
        'scenario': name,
        'trials': len(rows),
        'succeeded': len(done),
        'success_rate': round(100 * len(done) / len(rows), 1),
        'first_grasp_pct': (
            round(100 * sum(r['picked'] == '1' and r['pick_attempts'] == '1' for r in grasped)
                  / len(grasped), 1)
            if grasped else None),
        'mean_duration_s': round(mean(float(r['duration_s']) for r in done), 1) if done else None,
        'mean_slot_error_cm': round(mean(errors_cm), 1) if errors_cm else None,
        'worst_slot_error_cm': round(max(errors_cm), 1) if errors_cm else None,
        'knocked': sum(int(r['knocked']) for r in rows),
    }


# trials of all runs -> a row per scenario in the order they first appear, and the total
def compute(rows: list) -> dict:
    names = list(dict.fromkeys(r['scenario'] for r in rows))
    return {
        'scenarios': [summarise(n, [r for r in rows if r['scenario'] == n]) for n in names],
        'total': summarise('total', rows),
    }


def main():
    parser = argparse.ArgumentParser(description='Delivery success and timing')
    parser.add_argument('--runs', type=int, default=1)
    parser.add_argument('--prefix', default='deliveries')
    parser.add_argument('--runs-dir', type=pathlib.Path, default=RUNS_DIR)
    args = parser.parse_args()
    if args.runs < 1:
        parser.error('--runs must be at least 1')
    runs = latest_runs(args.runs, 'deliveries', args.prefix, args.runs_dir)
    if not runs:
        raise SystemExit(f'No runs matching "{args.prefix}*" in {rel(args.runs_dir)}')
    rows = [row for run in runs for row in read_csv(run / 'deliveries.csv')]
    out = write_result('delivery_success', metadata(__file__, runs), compute(rows), rows)
    print(f'wrote {rel(out)}')


if __name__ == '__main__':
    main()
