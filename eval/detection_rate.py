# Inspection outcome per camera blur level from recorded patrol laps named blur<sigma_px>_<lap>

# Start from root after eval/run_blur_sweep.sh:
#   python3 eval/detection_rate.py
# Writes results/detection_rate.json (one row per blur level) and .csv (every inspection)

import argparse
import pathlib
import re
from statistics import mean

from common import metadata, read_csv, rel, RUNS_DIR, runs_with, write_result

STATUS_NAMES = {0: 'OK', 1: 'MISSING', 2: 'BLURRY', 3: 'WRONG_ID', 4: 'NAV_FAILED'}
RUN_NAME = re.compile(r'^blur(?P<sigma>\d+(?:\.\d+)?)_\d+$')


# runs folder -> {sigma_px: [run folders]} for every blur<sigma>_<lap> run that has inspections
def group_runs(runs_dir: pathlib.Path) -> dict:
    groups = {}
    for run in runs_with('inspection_results', 'blur', runs_dir):
        match = RUN_NAME.match(run.name)
        if match:
            groups.setdefault(float(match['sigma']), []).append(run)
    return groups


# result rows for one blur level -> counts, percentages per status and marker position error
# Raises KeyError for a status this script does not know
def summarise(sigma: float, laps: int, rows: list) -> dict:
    counts = {name: 0 for name in STATUS_NAMES.values()}
    for r in rows:
        counts[STATUS_NAMES[int(r['status'])]] += 1
    # Percentages leave out NAV_FAILED, since those waypoints never looked at a marker
    reached = len(rows) - counts['NAV_FAILED']
    # -1 means the marker position was never measured
    errors = [e for e in (float(r['position_error_m']) for r in rows) if e >= 0]

    def pct(n):
        return round(100 * n / reached, 1) if reached else None

    return {
        'sigma_px': sigma,
        'laps': laps,
        'inspections': len(rows),
        'reached': reached,
        'ok_pct': pct(counts['OK']),
        'blurry_pct': pct(counts['BLURRY']),
        'missing_pct': pct(counts['MISSING']),
        'wrong_id': counts['WRONG_ID'],
        'nav_failed': counts['NAV_FAILED'],
        'mean_position_error_cm': round(100 * mean(errors), 1) if errors else None,
        'worst_position_error_cm': round(100 * max(errors), 1) if errors else None,
    }


def main():
    parser = argparse.ArgumentParser(description='Inspection outcome against camera blur')
    parser.add_argument('--runs-dir', type=pathlib.Path, default=RUNS_DIR)
    args = parser.parse_args()
    groups = group_runs(args.runs_dir)
    if not groups:
        raise SystemExit(f'No blur<sigma>_<lap> runs in {rel(args.runs_dir)}. '
                         'Record them with eval/run_blur_sweep.sh first.')
    levels, all_rows, all_runs = [], [], []
    for sigma, runs in sorted(groups.items()):
        rows = []
        for run in runs:
            for row in read_csv(run / 'inspection_results.csv'):
                rows.append(dict(row, run=run.name, sigma_px=sigma))
        levels.append(summarise(sigma, len(runs), rows))
        all_rows += rows
        all_runs += runs
    out = write_result('detection_rate', metadata(__file__, all_runs), {'levels': levels},
                       all_rows)
    print(f'wrote {rel(out)}')


if __name__ == '__main__':
    main()
