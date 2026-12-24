# The metrics of the simulation tests, and the limits for them from eval/limits.yaml

# Run on its own, it only checks that file:
#   python3 eval/limits.py

import math
import pathlib
from statistics import mean
from typing import Callable, NamedTuple

import yaml

LIMITS = pathlib.Path(__file__).with_suffix('.yaml')
# The one scenario that measures deliveries and not laps
DELIVERIES = 'boxes'


# How a metric is called in tables, and how the values of several laps become one
class Metric(NamedTuple):
    label: str
    unit: str
    join: Callable


METRICS = {
    'finished_pct': Metric('Laps finished', '%', mean),
    'stops_pct': Metric('Stops reached', '%', mean),
    'read_pct': Metric('Markers read', '%', mean),
    'blurry_pct': Metric('Markers reported blurry', '%', mean),
    # From the first stop to the last
    'lap_s': Metric('Time per lap', 's', mean),
    'collisions': Metric('Collisions', '', sum),
    'least_room_cm': Metric('Least room around the robot', 'cm', min),
    # Between Nav2's pose and the true one, to 0.01 cm: root mean square, and at the end
    'pose_error_cm': Metric('Position error', 'cm', mean),
    'end_error_cm': Metric('Position error at the end', 'cm', max),
    'marker_error_cm': Metric('Marker position error', 'cm', mean),
    'delivered_pct': Metric('Boxes delivered', '%', mean),
    'first_grasp_pct': Metric('Grasped at the first try', '%', mean),
    'delivery_s': Metric('Time per delivery', 's', mean),
    'slot_error_cm': Metric('Distance from the middle of the slot', 'cm', mean),
    'knocked': Metric('Other boxes knocked', '', sum),
}
DELIVERY_METRICS = ('delivered_pct', 'first_grasp_pct', 'delivery_s', 'slot_error_cm', 'knocked')


# limits.yaml -> scenario to its title and limits
# Raises ValueError for a missing part, a metric it does not measure, or a limit that is no number
def load_limits(path: pathlib.Path = LIMITS) -> dict:
    with open(path) as f:
        scenarios = yaml.safe_load(f)
    if not isinstance(scenarios, dict) or not scenarios:
        raise ValueError(f'there are no scenarios in {path.name}')
    for name, scenario in scenarios.items():
        if not isinstance(scenario, dict) or not scenario.get('title'):
            raise ValueError(f'{name} has no title')
        if not isinstance(scenario.get('limits'), dict) or not scenario['limits']:
            raise ValueError(f'{name} has no limits')
        for metric, limit in scenario['limits'].items():
            if metric not in METRICS or (metric in DELIVERY_METRICS) != (name == DELIVERIES):
                raise ValueError(f'{name} has no metric {metric}')
            if not isinstance(limit, dict) or list(limit) not in (['at_least'], ['at_most']):
                raise ValueError(f'{name}: {metric} needs either at_least or at_most')
            number, = limit.values()
            if type(number) not in (int, float) or not math.isfinite(number):
                raise ValueError(f'{name}: the limit of {metric} is not a number')
    return scenarios


# value and limit like {'at_most': 3} -> True if it is kept, which no value never does
def is_kept(value: float | None, limit: dict) -> bool:
    if value is None:
        return False
    return value >= limit['at_least'] if 'at_least' in limit else value <= limit['at_most']


# value or None and its metric -> text for a table
def with_unit(value: float | None, metric: str) -> str:
    if value is None:
        return 'not measured'
    unit = METRICS[metric].unit
    return f"{value:g}{'' if unit in ('%', '') else ' '}{unit}"


# limit like {'at_most': 3} and its metric -> text for a table
def limit_text(limit: dict, metric: str) -> str:
    (kind, value), = limit.items()
    return f"{kind.replace('_', ' ')} {with_unit(value, metric)}"


# value over all laps or deliveries and that of each, and their metric -> text for a table
# With the lowest and the highest one if they differ, which would only confuse next to a sum
def with_spread(result: dict, metric: str) -> str:
    each = [value for value in result['each'] if value is not None]
    text = with_unit(result['value'], metric)
    if METRICS[metric].join is not sum and each and min(each) < max(each):
        text += f' ({min(each):g} to {max(each):g})'
    return text


if __name__ == '__main__':
    load_limits()
