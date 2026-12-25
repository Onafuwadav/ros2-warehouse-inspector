# Fills the README's results tables and the summary of them from results/*.json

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

DELIVERY_COLS = [
    ('scenario', 'Scenario'),
    ('trials', 'Trials'),
    ('success_rate', 'Success rate (%)'),
    ('first_grasp_pct', 'Picked at first grasp (%)'),
    ('mean_duration_s', 'Mean time (s)'),
    ('mean_slot_error_cm', 'Mean distance from slot (cm)'),
    ('worst_slot_error_cm', 'Worst distance from slot (cm)'),
    ('knocked', 'Other boxes knocked'),
]

LEARNING_COLS = [
    ('controller', 'Controller'),
    ('laps', 'Laps'),
    ('unfinished_laps', 'Unfinished laps'),
    ('success_rate', 'Success rate (%)'),
    ('mean_lap_s', 'Mean lap (s)'),
    ('mean_time_to_goal_s', 'Mean time to goal (s)'),
    ('max_time_to_goal_s', 'Worst time to goal (s)'),
    ('mean_still_s', 'Standing or turning per lap (s)'),
    ('collisions', 'Collisions'),
    ('least_room_cm', 'Least room around the robot (cm)'),
]

# How the README names the controllers that eval/record_run.py records
CONTROLLER_NAMES = {
    'nav2': 'Nav2', 'imitation': 'Imitation', 'reinforcement': 'Reinforcement learning'}

LOCALIZATION_COLS = [
    ('setup', 'Localisation'),
    ('controller', 'Driven by'),
    ('laps', 'Laps'),
    ('unfinished_laps', 'Unfinished laps'),
    ('wheels', 'Wheels alone, RMS error (cm)'),
    ('ekf', 'Wheels and gyro (EKF), RMS error (cm)'),
    ('nav2', 'Position Nav2 uses, RMS error (cm)'),
    ('nav2_max', 'Position Nav2 uses, worst error (cm)'),
    ('nav2_heading', 'Heading Nav2 uses, RMS error (degrees)'),
]

# How the README names the setups of eval/localization_error.py
SETUP_NAMES = {
    'untuned': "AMCL's old settings, no EKF",
    'wheels': "AMCL's new settings, no EKF",
    'tuned': "**AMCL's new settings and the EKF**",
    'network': "**AMCL's new settings and the EKF**",
}

ASSISTANT_COLS = [
    ('model', 'Model'),
    ('questions', 'Questions'),
    ('correct_pct', 'Correct (%)'),
    ('confirmed_pct', 'Nothing marked as unconfirmed (%)'),
    ('wrong_unmarked', 'Wrong and not marked'),
    ('mean_lookups', 'Lookups per question'),
    ('mean_s', 'Mean time (s)'),
    ('max_s', 'Longest time (s)'),
]

INCIDENT_COLS = [
    ('fault', 'What was done to the robot'),
    ('kind', 'Incident that shows it'),
    ('staged', 'Runs'),
    ('found', 'Found'),
    ('mean_after_s', 'Begins after (s)'),
    ('others', 'Also found after it'),
]

# How the README names the faults of eval/run_with_fault.py and the incidents of the backend
FAULT_NAMES = {
    'push': 'Moved back by 1 m and turned by 30 degrees',
    'wall_in': 'Walls around it',
    'crowd': 'Crate 1.5 cm beside it',
    'load': 'Twice as many busy programs as CPU cores for 20 s',
}
INCIDENT_NAMES = {
    'position_jump': 'Position jump',
    'stuck': 'Stuck',
    'recovery': 'Nav2 recovery',
    'too_close': 'Too close',
    'gave_up': 'Drive given up',
    'overloaded': 'Computer overloaded',
}

# How the README names the scenarios of eval/run_deliveries.py
SCENARIO_NAMES = {
    'get': 'Get from a named shelf',
    'stock': 'Stock a shelf',
    'search': 'Search every shelf',
    'full': 'Bay full, take the box back',
    'total': '**All**',
}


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
    return (table(metrics['laps'] + [all_laps], NAV_COLS)
            + f"\nLaps that did not finish: {metrics['unfinished_laps']}\n")


def detection_body(metrics: dict) -> str:
    return table(metrics['levels'], DETECTION_COLS)


def focus_body(metrics: dict) -> str:
    return (table(metrics['levels'], FOCUS_COLS)
            + f"\nEach row uses the same {metrics['levels'][0]['frames']} frames. "
              f"The robot reports BLURRY below a score of {metrics['threshold']:g}\n")


def latency_body(metrics: dict) -> str:
    return (table(metrics['stages'], LATENCY_COLS)
            + f"\nThe camera sends a frame every {metrics['frame_interval_ms']:g} ms\n")


def delivery_body(metrics: dict) -> str:
    rows = metrics['scenarios'] + [metrics['total']]
    return table([dict(r, scenario=SCENARIO_NAMES[r['scenario']]) for r in rows], DELIVERY_COLS)


def learning_body(metrics: dict) -> str:
    return table([dict(r, controller=CONTROLLER_NAMES.get(r['controller'], r['controller']))
                  for r in metrics['controllers']], LEARNING_COLS)


def localization_body(metrics: dict) -> str:
    return table([dict(
        r, setup=SETUP_NAMES.get(r['setup'], r['setup']),
        controller=CONTROLLER_NAMES.get(r['controller'], r['controller']),
        wheels=r['wheel_odom']['rms_cm'],
        ekf=r['ekf_odom']['rms_cm'], nav2=r['nav2_pose']['rms_cm'],
        nav2_max=r['nav2_pose']['max_cm'], nav2_heading=r['nav2_pose']['rms_heading_deg'])
        for r in metrics['setups']], LOCALIZATION_COLS)


def assistant_body(metrics: dict) -> str:
    return table(metrics['models'], ASSISTANT_COLS)


# kind of incident -> how many there are, as text
def count_incidents(counts: dict) -> str:
    return ', '.join(f'{count} x "{INCIDENT_NAMES[kind]}"'
                     for kind, count in sorted(counts.items())) or 'none'


def incident_body(metrics: dict) -> str:
    normal = metrics['normal']
    reported = count_incidents(normal['incidents'])
    return (table([dict(r, fault=FAULT_NAMES[r['fault']], kind=INCIDENT_NAMES[r['kind']],
                        others=count_incidents(r['others']))
                   for r in metrics['faults']], INCIDENT_COLS)
            + f"\nIncidents in {normal['minutes']} minutes without a fault: {reported}. "
              'Reading 10 minutes of recording and searching it takes '
              f"{metrics['s_per_10_minutes']} s\n")


SUMMARY_COLS = [
    ('what', 'What was measured'),
    ('result', 'Result'),
]
# A camera this much out of focus must never let a marker pass as OK (px)
STRONG_BLUR_PX = 4.0


# The results lack something that the summary shows
class SummaryError(Exception):
    pass


# items, key and value -> the first item that has this value there
# Raises SummaryError if there is none
def pick(items: list, key: str, value) -> dict:
    for item in items:
        if item[key] == value:
            return item
    raise SummaryError(f'no {key} "{value}" in the results')


# Laps that were not finished are left out of the means, so they are named beside them
def name_unfinished(laps: int) -> str:
    return f', {laps} more not finished' if laps else ''


def summarise_patrols(metrics: dict) -> str:
    total = metrics['total']
    reached = round(total['attempted'] * total['success_rate'] / 100)
    return (f"{reached} of {total['attempted']} in {len(metrics['laps'])} patrols"
            + name_unfinished(metrics['unfinished_laps']))


# Raises SummaryError if no marker was looked at with that much blur
def summarise_blur(metrics: dict) -> str:
    levels = [level for level in metrics['levels']
              if level['sigma_px'] >= STRONG_BLUR_PX and level['reached']]
    if not levels:
        raise SummaryError(f'no inspections with a blur of {STRONG_BLUR_PX:g} px or more')
    passed = sum(round(level['reached'] * level['ok_pct'] / 100) for level in levels)
    return f"{passed} of {sum(level['reached'] for level in levels)}"


# Raises SummaryError if one of the two setups was not measured
def summarise_position(metrics: dict) -> str:
    before, now = (pick(metrics['setups'], 'setup', name) for name in ('untuned', 'tuned'))
    return (f"{now['nav2_pose']['rms_cm']} cm{name_unfinished(now['unfinished_laps'])}, "
            f"before tuning {before['nav2_pose']['rms_cm']} cm"
            + name_unfinished(before['unfinished_laps']))


# Raises SummaryError if one of the two controllers was not measured
def summarise_learning(metrics: dict) -> str:
    trained, nav2 = (pick(metrics['controllers'], 'controller', name)
                     for name in ('reinforcement', 'nav2'))
    return (f"{trained['mean_lap_s']} s{name_unfinished(trained['unfinished_laps'])}, "
            f"with Nav2's own controller {nav2['mean_lap_s']} s"
            + name_unfinished(nav2['unfinished_laps']))


def summarise_deliveries(metrics: dict) -> str:
    total = metrics['total']
    delivered = f"{total['succeeded']} of {total['trials']}"
    if total['mean_slot_error_cm'] is None:
        return delivered
    return f"{delivered}, on average {total['mean_slot_error_cm']} cm from their slot"


# Raises SummaryError if no model was measured
def summarise_assistant(metrics: dict) -> str:
    if not metrics['models']:
        raise SummaryError('no models in the results')
    best = max(metrics['models'], key=lambda model: model['correct_pct'])
    correct = round(best['questions'] * best['correct_pct'] / 100)
    return f"{correct} of {best['questions']} with {best['model']}"


def summarise_incidents(metrics: dict) -> str:
    faults, normal = metrics['faults'], metrics['normal']
    return (f"{sum(fault['found'] for fault in faults)} of "
            f"{sum(fault['staged'] for fault in faults)}, and "
            f"{sum(normal['incidents'].values())} incidents in {normal['minutes']} minutes "
            'without a fault')


# What each row of the summary says, its results file and the function that writes the result
SUMMARY_ROWS = (
    ('Stops at shelves that were reached', 'nav_success', summarise_patrols),
    (f'Markers with a blur of {STRONG_BLUR_PX:g} px or more wrongly passed as OK',
     'detection_rate', summarise_blur),
    ("Error of the robot's position (RMS)", 'localization_error', summarise_position),
    ('Mean time from the first to the last shelf with the trained network, camera off',
     'learning', summarise_learning),
    ('Boxes that the arm put in the right place', 'delivery_success', summarise_deliveries),
    ('Questions answered correctly, with the assistant tuned on the same ones',
     'assistant', summarise_assistant),
    ('Staged faults found in the recordings', 'incidents', summarise_incidents),
)


# metrics by results file -> the table at the top of the README
# Raises SummaryError if they lack something it shows
def summary_body(results: dict) -> str:
    missing = [f'results/{name}.json' for _, name, _ in SUMMARY_ROWS if name not in results]
    if missing:
        raise SummaryError(f"no {', '.join(missing)} yet")
    return table([{'what': what, 'result': summarise(results[name])}
                  for what, name, summarise in SUMMARY_ROWS], SUMMARY_COLS)


# README marker name -> results file and the function that turns its metrics into Markdown
SECTIONS = {
    'nav': ('nav_success', nav_body),
    'detection': ('detection_rate', detection_body),
    'focus': ('focus_vs_blur', focus_body),
    'latency': ('perception_latency', latency_body),
    'deliveries': ('delivery_success', delivery_body),
    'learning': ('learning', learning_body),
    'localization': ('localization_error', localization_body),
    'assistant': ('assistant', assistant_body),
    'incidents': ('incidents', incident_body),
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
    results = {}
    for name, (result_name, body) in SECTIONS.items():
        path = RESULTS_DIR / f'{result_name}.json'
        if not path.exists():
            print(f'skipped {name}, no results/{path.name} yet')
            continue
        result = json.loads(path.read_text())
        results[result_name] = result['metrics']
        meta = result['meta']
        footer = f"\n_From `{meta['script']}` at commit `{meta['git_sha']}`_\n"
        readme = replace(readme, name, body(result['metrics']) + footer)
    try:
        readme = replace(readme, 'summary', summary_body(results))
    except SummaryError as e:
        print(f'left the summary as it was, {e}')
    README.write_text(readme)


if __name__ == '__main__':
    main()
