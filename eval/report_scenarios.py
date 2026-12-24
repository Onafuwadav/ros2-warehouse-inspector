# Report on the simulation tests in Markdown, next to the results of earlier runs on main

# Input are folders with the results of eval/judge_scenario.py, output is printed
# Exits 1 if a scenario broke a limit or has no result

# Start from root:
#   python3 eval/report_scenarios.py eval/runs/scenarios --main history/*

import argparse
import json
import pathlib
import sys

from limits import limit_text, load_limits, METRICS, with_spread, with_unit

# What the charts show over time: scenario and metric
CHARTS = (('patrol', 'lap_s'), ('trained', 'lap_s'), ('boxes', 'delivery_s'))


# folder -> scenario to its result, without the scenarios that have none
# Raises ValueError if a file is not whole
def load_results(folder: pathlib.Path) -> dict:
    return {path.stem: json.loads(path.read_text()) for path in sorted(folder.glob('*.json'))}


# folders with results -> the same for each, without those that cannot be used, which are printed
# Results of an older main may be in another form, and the robot can pass without them
def load_history(folders: list) -> list:
    history = []
    for folder in folders:
        try:
            results = load_results(folder)
            for result in results.values():
                result['meta']['git_sha'], result['metrics'].items()
        except (AttributeError, KeyError, TypeError, ValueError) as e:
            print(f'left out {folder.name}: {e!r}', file=sys.stderr)
        else:
            history.append(results)
    return history


# result or None and a metric -> value over all laps, None if there is none
def value_of(result: dict | None, metric: str) -> float | None:
    return result['metrics'].get(metric, {}).get('value') if result else None


# scenario, its title and limits, its result and that of main -> rows of the table
def table_rows(name: str, scenario: dict, result: dict | None, main: dict | None) -> list:
    if result is None:
        return [f"| ❌ | {scenario['title']} | could not be driven | | | |"]
    rows = []
    for i, (metric, limit) in enumerate(scenario['limits'].items()):
        before = value_of(main, metric)
        rows.append(' '.join([
            '|', '❌' if metric in result['broken'] else '✅',
            '|', '' if i else scenario['title'], '|', METRICS[metric].label,
            '|', with_spread(result['metrics'][metric], metric),
            '|', '' if before is None else with_unit(before, metric),
            '|', limit_text(limit, metric), '|']))
    return rows


# title, unit, and labels with their values -> a chart that GitHub draws
def chart(title: str, unit: str, points: list) -> str:
    labels, values = zip(*points)
    return '\n'.join([
        '```mermaid', 'xychart-beta', f'  title "{title}"',
        f"  x-axis [{', '.join(json.dumps(label) for label in labels)}]",
        f'  y-axis "{unit}" 0 --> {1.2 * max(values):.0f}',
        f"  bar [{', '.join(f'{value:g}' for value in values)}]", '```'])


# limits, results by scenario, and those of runs on main from old to new -> report and if it passed
def report(scenarios: dict, results: dict, history: list) -> tuple:
    failed = [name for name in scenarios if name not in results or results[name]['broken']]
    main = history[-1] if history else {}
    lines = [
        f'### ❌ Simulation tests: {len(failed)} of {len(scenarios)} scenarios failed' if failed
        else f'### ✅ Simulation tests: all {len(scenarios)} scenarios passed', '',
        '| | Scenario | Metric | This version | main | Limit |', '|---|---|---|---|---|---|']
    for name, scenario in scenarios.items():
        lines += table_rows(name, scenario, results.get(name), main.get(name))
    lines += ['', 'Over all laps or deliveries of a scenario in Gazebo, with the lowest and the '
              'highest in brackets.']
    for name, scenario in scenarios.items():
        if results.get(name, {}).get('nav2_restarts'):
            lines.append(f"Nav2 did not start at the first try in: {scenario['title']}")

    charts = []
    for name, metric in CHARTS:
        if name not in scenarios:
            continue
        points = [(run[name]['meta']['git_sha'], value_of(run[name], metric))
                  for run in history if name in run]
        points.append(('this version', value_of(results.get(name), metric)))
        points = [point for point in points if point[1] is not None]
        if len(points) > 1:
            title = f"{scenarios[name]['title']}: {METRICS[metric].label.lower()}"
            charts += ['', chart(title, METRICS[metric].unit, points)]
    if charts:
        lines += ['', '<details><summary>Compared with earlier versions of main</summary>',
                  *charts, '', '</details>']
    return '\n'.join(lines), not failed


def main():
    parser = argparse.ArgumentParser(description='Report on the simulation tests')
    parser.add_argument('results', type=pathlib.Path)
    parser.add_argument('--main', type=pathlib.Path, nargs='*', default=[],
                        help='folders with the results of runs on main, from old to new')
    args = parser.parse_args()
    text, passed = report(load_limits(), load_results(args.results),
                          load_history(args.main))
    print(text)
    sys.exit(0 if passed else 1)


if __name__ == '__main__':
    main()
