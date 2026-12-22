# Fill the README results tables from results/*.json, each ending with its script and commit

# Start from root after the eval scripts:
#   python3 eval/update_readme.py

import json
import re

from common import REPO_ROOT, RESULTS_DIR

README = REPO_ROOT / 'README.md'

NAV_COLS = [
    ('run', 'Lap'),
    ('attempted', 'Waypoints attempted'),
    ('success_rate', 'Success rate (%)'),
    ('time_s', 'First to last shelf (s)'),
    ('mean_time_to_goal_s', 'Mean time to goal (s)'),
    ('max_time_to_goal_s', 'Max time to goal (s)'),
    ('mean_dwell_s', 'Mean dwell time per shelf (s)'),
]

DETECTION_COLS = [
    ('sigma_px', 'Blur strength (px)'),
    ('laps', 'Laps'),
    ('reached', 'Shelf sides inspected'),
    ('ok_pct', 'OK (%)'),
    ('blurry_pct', 'BLURRY (%)'),
    ('missing_pct', 'MISSING (%)'),
    ('wrong_id', 'Wrong ID'),
    ('nav_failed', 'Nav failed'),
    ('mean_position_error_cm', 'Mean marker position error (cm)'),
    ('worst_position_error_cm', 'Worst shelf side position error (cm)'),
]

FOCUS_COLS = [
    ('sigma_px', 'Blur strength (px)'),
    ('mean_tenengrad', 'Mean score'),
    ('min_tenengrad', 'Min score'),
    ('max_tenengrad', 'Max score'),
    ('read_pct', 'Markers read (%)'),
    ('blurry_pct', 'Below threshold (%)'),
]

LATENCY_COLS = [
    ('stage', 'Stage'),
    ('frames', 'Frames'),
    ('mean_ms', 'Mean (ms)'),
    ('p95_ms', '95th percentile (ms)'),
    ('max_ms', 'Max (ms)'),
    ('p95_budget_pct', '95th percentile share of frame interval (%)'),
    ('processed_pct', 'Camera frames processed (%)'),
]


# table cell text, where None means the run could not measure it
def cell(value) -> str:
    return '-' if value is None else str(value)


# result rows and (key, heading) columns -> Markdown table
def table(rows: list, cols: list) -> str:
    head = '| ' + ' | '.join(h for _, h in cols) + ' |\n|' + '---|' * len(cols) + '\n'
    return head + ''.join(
        '| ' + ' | '.join(cell(r[k]) for k, _ in cols) + ' |\n' for r in rows)


def nav_body(metrics: dict) -> str:
    total = metrics['total']
    all_laps = dict(total, run='**All laps**', time_s=total['mean_lap_s'])
    return table(metrics['laps'] + [all_laps], NAV_COLS)


def detection_body(metrics: dict) -> str:
    return table(metrics['levels'], DETECTION_COLS)


def focus_body(metrics: dict) -> str:
    return (table(metrics['levels'], FOCUS_COLS)
            + f"\nEach row uses the same {metrics['levels'][0]['frames']} frames. "
              f"The robot reports BLURRY below a score of {metrics['threshold']:g}\n")


def latency_body(metrics: dict) -> str:
    return (table(metrics['stages'], LATENCY_COLS)
            + f"\nThe camera sends a frame every {metrics['frame_interval_ms']:g} ms\n")


# README marker name -> results file and the function that turns its metrics into Markdown
SECTIONS = {
    'nav': ('nav_success', nav_body),
    'detection': ('detection_rate', detection_body),
    'focus': ('focus_vs_blur', focus_body),
    'latency': ('perception_latency', latency_body),
}


# README text, section name and new body -> README with that section's body replaced
# Raises SystemExit if the README has no start and end markers for the section
def replace(readme: str, name: str, body: str) -> str:
    pattern = re.compile(
        rf'(<!-- results:{name}:start -->).*?(<!-- results:{name}:end -->)', re.DOTALL)
    new, count = pattern.subn(lambda m: f'{m[1]}\n{body}{m[2]}', readme)
    if count == 0:
        raise SystemExit(f'README has no results:{name} markers')
    return new


def main():
    readme = README.read_text()
    for name, (result_name, body) in SECTIONS.items():
        path = RESULTS_DIR / f'{result_name}.json'
        if not path.exists():
            print(f'skipped {name}, no results/{path.name} yet')
            continue
        result = json.loads(path.read_text())
        meta = result['meta']
        footer = f"\n_From `{meta['script']}` at commit `{meta['git_sha']}`_\n"
        readme = replace(readme, name, body(result['metrics']) + footer)
    README.write_text(readme)


if __name__ == '__main__':
    main()
