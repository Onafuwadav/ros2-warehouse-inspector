# Unit tests for conversions.py

import math

from geometry_msgs.msg import Quaternion, Transform, Twist, Vector3
from inspector_bridge import conversions
from inspector_interfaces.action import MoveBox
from inspector_interfaces.msg import InspectionResult, RunEvent
import pytest


def turned(yaw):
    return Quaternion(z=math.sin(yaw / 2), w=math.cos(yaw / 2))


def test_position():
    transform = Transform(translation=Vector3(x=1.5, y=-2.0), rotation=turned(-3.0))
    twist = Twist(linear=Vector3(x=0.2), angular=Vector3(z=-0.5))
    assert conversions.pose_data(transform, twist) == pytest.approx(
        {'x': 1.5, 'y': -2.0, 'yaw': -3.0, 'linear': 0.2, 'angular': -0.5})


@pytest.mark.parametrize('x', [math.nan, math.inf])
def test_position_that_is_not_finite_is_refused(x):
    transform = Transform(translation=Vector3(x=x), rotation=turned(0.0))
    with pytest.raises(ValueError, match='not finite'):
        conversions.pose_data(transform, Twist())


def test_inspection():
    msg = InspectionResult(
        shelf='shelf_A1', expected_marker_id=3, observed_marker_id=3, status=InspectionResult.OK,
        focus_score=4000.0, marker_position_error_m=0.02, dwell_time_s=1.5)
    assert conversions.inspection_data(msg) == {
        'shelf': 'shelf_A1', 'expected_marker': 3, 'observed_marker': 3, 'status': 'ok',
        'focus_score': 4000.0, 'marker_error_m': 0.02, 'dwell_s': 1.5}


# -1 and not a number both stand for a value that was not measured
@pytest.mark.parametrize('missing', [-1.0, math.nan])
def test_missing_values_of_an_inspection(missing):
    msg = InspectionResult(
        observed_marker_id=-1, status=InspectionResult.MISSING, focus_score=missing,
        marker_position_error_m=missing)
    data = conversions.inspection_data(msg)
    assert data['observed_marker'] is None
    assert data['marker_error_m'] is None
    assert data['focus_score'] == 0.0


def test_delivery():
    result = MoveBox.Result(
        outcome=MoveBox.Result.RETURNED, message='full', colour='red', source='shelf_B2',
        destination='loading_bay', pick_attempts=2, duration_s=80.0)
    assert conversions.delivery_data(result) == {
        'colour': 'red', 'source': 'shelf_B2', 'destination': 'loading_bay',
        'outcome': 'returned', 'message': 'full', 'pick_attempts': 2, 'duration_s': 80.0}
    assert conversions.delivery_data(MoveBox.Result())['source'] is None


def test_text_of_an_event_fits_the_backend():
    data = conversions.event_data(
        RunEvent(severity=RunEvent.WARN, source='node', code='C' * 65, message='a\0b' * 1000))
    assert (data['level'], data['source'], data['code']) == ('warn', 'node', 'C' * 64)
    assert data['message'] == ('ab' * 1000)[:1000]


def test_near_positions():
    here = (1.0, 2.0, math.pi - 0.001)
    assert conversions.is_near(here, (1.005, 1.995, -math.pi + 0.001), 0.01)
    for other in ((1.02, 2.0, here[2]), (1.0, 1.98, here[2]), (1.0, 2.0, here[2] - 0.02)):
        assert not conversions.is_near(here, other, 0.01)


def test_goals():
    goal = conversions.goal_of('drive', {'x': 4, 'y': -1.5, 'yaw': 2.0})
    assert goal.pose.header.frame_id == 'map'
    assert (goal.pose.pose.position.x, goal.pose.pose.position.y) == (4.0, -1.5)
    assert conversions.yaw_of(goal.pose.pose.orientation) == pytest.approx(2.0)
    goal = conversions.goal_of('inspect', {'shelves': ['shelf_A1'], 'laps': 2})
    assert (goal.shelves, goal.laps) == (['shelf_A1'], 2)
    goal = conversions.goal_of(
        'move_box', {'colour': 'red', 'sources': [], 'destination': 'shelf_A2'})
    assert (goal.colour, goal.sources, goal.destination) == ('red', [], 'shelf_A2')


@pytest.mark.parametrize('kind, params', [
    ('dance', {}),
    (['drive'], {}),
    ('drive', {'x': 10**400, 'y': 0.0, 'yaw': 0.0}),
    ('drive', {'x': 1.0}),
    ('drive', {'x': 1.0, 'y': math.nan, 'yaw': 0.0}),
    ('drive', {'x': 1.0, 'y': 'far', 'yaw': 0.0}),
    ('inspect', {'shelves': [], 'laps': -1}),
    ('inspect', {'shelves': [1], 'laps': 1}),
    ('move_box', {'colour': 1, 'sources': [], 'destination': 'shelf_A2'})])
def test_unknown_task_is_refused(kind, params):
    with pytest.raises(ValueError):
        conversions.goal_of(kind, params)


# The constants of a message or action result, in the order of their numbers
def names_in(message_type, first: str) -> list[str]:
    numbers = {
        name: getattr(message_type, name)
        for name in dir(type(message_type)) if name.isupper() and not name.startswith('_')}
    ordered = sorted(numbers, key=numbers.get)
    assert ordered[0] == first
    return [name.lower() for name in ordered]


@pytest.mark.parametrize('names, message_type, first', [
    (conversions.INSPECTION_STATUSES, InspectionResult, 'OK'),
    (conversions.EVENT_LEVELS, RunEvent, 'INFO'),
    (conversions.DELIVERY_OUTCOMES, MoveBox.Result, 'DELIVERED')])
def test_every_constant_has_its_name(names, message_type, first):
    assert [names[number] for number in sorted(names)] == names_in(message_type, first)
