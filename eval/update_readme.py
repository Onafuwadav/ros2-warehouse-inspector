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


# items, key and value -> the only item that has this value there
def pick(items: list, key: str, value) -> dict:
    found, = [item for item in items if item[key] == value]
    return found


# all metrics by results file -> the most telling number of each table
def summary_body(results: dict) -> str:
    laps = results['nav_success']['total']
    # Laps that did not finish have stops that count as not reached
    reached = round(laps['attempted'] * laps['success_rate'] / 100)
    blurred = [level for level in results['detection_rate']['levels']
               if level['sigma_px'] >= STRONG_BLUR_PX]
    passed = sum(round(level['reached'] * level['ok_pct'] / 100) for level in blurred)
    setups = results['localization_error']['setups']
    before, now = (pick(setups, 'setup', name)['nav2_pose']['rms_cm']
                   for name in ('untuned', 'tuned'))
    controllers = results['learning']['controllers']
    trained, nav2 = (pick(controllers, 'controller', name)
                     for name in ('reinforcement', 'nav2'))
    boxes = results['delivery_success']['total']
    best = max(results['assistant']['models'], key=lambda model: model['correct_pct'])
    faults = results['incidents']['faults']
    normal = results['incidents']['normal']
    return table([
        {'what': f"Stops at shelves in {len(results['nav_success']['laps'])} patrols",
         'result': f"{reached} of {laps['attempted']} reached"},
        {'what': 'Markers read as OK with the camera far out of focus',
         'result': f"{passed} of {sum(level['reached'] for level in blurred)}"},
        {'what': "Error of the robot's position (RMS)",
         'result': f'{now} cm, {before} cm before tuning'},
        {'what': 'Time per patrol with the trained network',
         'result': f"{trained['mean_lap_s']:.0f} s, {nav2['mean_lap_s']:.0f} s with Nav2, "
                   f"{trained['collisions']} collisions"},
        {'what': 'Boxes delivered with the arm',
         'result': f"{boxes['succeeded']} of {boxes['trials']}, "
                   f"on average {boxes['mean_slot_error_cm']} cm from their slot"},
        {'what': 'Questions the assistant answers correctly',
         'result': f"{best['correct_pct']:.0f}% of {best['questions']} with {best['model']}"},
        {'what': 'Staged faults found by the flight recorder',
         'result': f"{sum(f['found'] for f in faults)} of {sum(f['staged'] for f in faults)}, "
                   f"{sum(normal['incidents'].values())} false alarms "
                   f"in {normal['minutes']:.0f} minutes"},
    ], SUMMARY_COLS)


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
    if len(results) == len(SECTIONS):
        readme = replace(readme, 'summary', summary_body(results))
    README.write_text(readme)


if __name__ == '__main__':
    main()
