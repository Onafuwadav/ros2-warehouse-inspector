# ROS messages -> data of the backend's reports, and tasks of the backend -> action goals

# The backend describes both in backend/app/messages.py and backend/app/schemas.py

import datetime as dt
import math

from inspector_interfaces.action import InspectShelves, MoveBox
from inspector_interfaces.msg import InspectionResult, RunEvent
from nav2_msgs.action import NavigateToPose

# Longest texts that the backend takes
NAME_LENGTH = 64
TEXT_LENGTH = 1000

INSPECTION_STATUSES = {
    InspectionResult.OK: 'ok',
    InspectionResult.MISSING: 'missing',
    InspectionResult.BLURRY: 'blurry',
    InspectionResult.WRONG_ID: 'wrong_id',
    InspectionResult.NAV_FAILED: 'nav_failed',
}
EVENT_LEVELS = {RunEvent.INFO: 'info', RunEvent.WARN: 'warn', RunEvent.ERROR: 'error'}
DELIVERY_OUTCOMES = {
    MoveBox.Result.DELIVERED: 'delivered',
    MoveBox.Result.NOT_FOUND: 'not_found',
    MoveBox.Result.PICK_FAILED: 'pick_failed',
    MoveBox.Result.RETURNED: 'returned',
    MoveBox.Result.PLACE_FAILED: 'place_failed',
    MoveBox.Result.DOCK_FAILED: 'dock_failed',
    MoveBox.Result.CANCELED: 'canceled',
    MoveBox.Result.ARM_FAILED: 'arm_failed',
}


# Real time, since the simulation's clock starts at 0
def now() -> str:
    return dt.datetime.now(dt.timezone.utc).isoformat()


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# Two positions (x and y in m, heading in rad) -> whether each number differs by less than limit
def is_near(a: tuple[float, float, float], b: tuple[float, float, float], limit: float) -> bool:
    # A heading just below pi and one just above -pi are next to each other
    turn = math.remainder(a[2] - b[2], math.tau)
    return max(abs(a[0] - b[0]), abs(a[1] - b[1]), abs(turn)) < limit


# number that may be missing -> the number, None if it is negative, infinite or not a number
def measured(value: float) -> float | None:
    return value if 0.0 <= value < math.inf else None


# text -> as much of it as the backend can store
def cut(text: str, length: int) -> str:
    return text.replace('\0', '')[:length]


# Transform from the map to the robot, and the speed in the robot's frame -> position report
# Raises ValueError if a number is not finite
def pose_data(transform, twist) -> dict:
    data = {
        'x': transform.translation.x,
        'y': transform.translation.y,
        'yaw': yaw_of(transform.rotation),
        'linear': twist.linear.x,
        'angular': twist.angular.z,
    }
    if not all(map(math.isfinite, data.values())):
        raise ValueError(f'the robot position is not finite: {data}')
    return data


# Raises KeyError if the status is unknown
def inspection_data(msg: InspectionResult) -> dict:
    return {
        'shelf': cut(msg.shelf, NAME_LENGTH),
        'expected_marker': msg.expected_marker_id,
        'observed_marker': msg.observed_marker_id if msg.observed_marker_id >= 0 else None,
        'status': INSPECTION_STATUSES[msg.status],
        'focus_score': measured(msg.focus_score) or 0.0,
        'marker_error_m': measured(msg.marker_position_error_m),
        'dwell_s': measured(msg.dwell_time_s) or 0.0,
    }


# Raises KeyError if the outcome is unknown
def delivery_data(result: MoveBox.Result) -> dict:
    return {
        'colour': cut(result.colour, NAME_LENGTH),
        'source': cut(result.source, NAME_LENGTH) or None,
        'destination': cut(result.destination, NAME_LENGTH),
        'outcome': DELIVERY_OUTCOMES[result.outcome],
        'message': cut(result.message, TEXT_LENGTH),
        'pick_attempts': result.pick_attempts,
        'duration_s': measured(result.duration_s) or 0.0,
    }


# Raises KeyError if the severity is unknown
def event_data(msg: RunEvent) -> dict:
    return {
        'level': EVENT_LEVELS[msg.severity],
        'source': cut(msg.source, NAME_LENGTH),
        'code': cut(msg.code, NAME_LENGTH),
        'message': cut(msg.message, TEXT_LENGTH),
    }


# kind and parameters of a task -> goal of the action that carries it out
# Raises ValueError if the task is not as described
def goal_of(kind: str, params: dict):
    try:
        return GOALS[kind](**params)
    except KeyError:
        raise ValueError(f"unknown kind '{kind}'") from None
    except (TypeError, OverflowError, AssertionError) as e:
        raise ValueError(str(e)) from None


def inspect_goal(shelves: list[str], laps: int) -> InspectShelves.Goal:
    return InspectShelves.Goal(check_fields=True, shelves=shelves, laps=laps)


def move_box_goal(colour: str, sources: list[str], destination: str) -> MoveBox.Goal:
    return MoveBox.Goal(
        check_fields=True, colour=colour, sources=sources, destination=destination)


# Position (m) and heading (rad) in the map
# Raises ValueError if a number is not finite, and TypeError if it is none
def drive_goal(x: float, y: float, yaw: float) -> NavigateToPose.Goal:
    if not all(map(math.isfinite, (x, y, yaw))):
        raise ValueError(f'the position is not finite: {x}, {y}, {yaw}')
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x = float(x)
    goal.pose.pose.position.y = float(y)
    goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
    goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
    return goal


GOALS = {'drive': drive_goal, 'inspect': inspect_goal, 'move_box': move_box_goal}
