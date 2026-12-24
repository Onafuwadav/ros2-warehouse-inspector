# Recording of a run -> what went wrong in it, found by fixed rules

# Each rule has a limit and a time that it has to be broken for
# Times are those of the robot's clock, since a simulation can be slower than real time

import math
from collections.abc import Iterable
from dataclasses import dataclass, replace

import numpy as np

from app.models import IncidentKind
from app.recordings import Goal, Recording, Signal, convert

# Within this time AMCL corrected the robot's position by at least this much (s, m, rad)
JUMP_WINDOW_S = 10.0
JUMP_M = 0.3
JUMP_RAD = math.radians(20)
# On its way to a goal, the robot stayed within this distance and angle for this long
STUCK_S = 10.0
STUCK_M = 0.1
STUCK_RAD = math.radians(15)
# Less room than this around the robot, though it is not docking (m)
CLOSE_M = 0.03
# After docking failed or once it drives off, the robot is still close for this long (s)
LEAVE_S = 10.0
# All cores busy for this long, in real time, so that what steers the robot comes too late
BUSY_PERCENT = 95.0
BUSY_S = 5.0
# What happens again after less time than this is the same incident (s)
SAME_S = 5.0


# Stamps count from the start of the recording (s)
@dataclass
class Incident:
    kind: IncidentKind
    start_s: float
    end_s: float
    detail: str


# Actions of Nav2 that it only uses when a drive does not go on as planned
RECOVERIES = {
    'spin': 'turned on the spot',
    'backup': 'drove back a little',
    'drive_on_heading': 'drove on a little',
    'wait': 'waited',
}
DRIVE = 'navigate_to_pose'
DOCKING = ('dock_robot', 'undock_robot')


# intervals (start, end) in any order -> those with less than gap_s between them put together
def join(intervals: Iterable[tuple[float, float]], gap_s: float) -> list[tuple[float, float]]:
    joined: list[tuple[float, float]] = []
    for start, end in sorted(intervals):
        if joined and start - joined[-1][1] < gap_s:
            joined[-1] = (joined[-1][0], max(joined[-1][1], end))
        else:
            joined.append((start, end))
    return joined


# signal -> intervals in which it is below the limit without a break
def below(signal: Signal, limit: float) -> list[tuple[float, float]]:
    intervals, start = [], None
    for stamp, is_low in zip(signal.stamps, signal.values < limit, strict=True):
        if is_low and start is None:
            start = stamp
        elif not is_low and start is not None:
            intervals.append((start, stamp))
            start = None
    if start is not None:
        intervals.append((start, signal.stamps[-1]))
    return intervals


# pose (x, y, yaw) and the way from it as seen from there -> pose at the end of the way
def _go(pose: np.ndarray, way: np.ndarray) -> np.ndarray:
    cos, sin = math.cos(pose[2]), math.sin(pose[2])
    x, y, turn = way
    return np.array([pose[0] + cos * x - sin * y, pose[1] + sin * x + cos * y, pose[2] + turn])


# two poses (x, y, yaw) -> the second one as seen from the first
def _way(start: np.ndarray, end: np.ndarray) -> np.ndarray:
    cos, sin = math.cos(start[2]), math.sin(start[2])
    x, y = end[0] - start[0], end[1] - start[1]
    return np.array([cos * x + sin * y, cos * y - sin * x, end[2] - start[2]])


# rows of stamp, x, y, yaw, at least one, and a stamp -> pose at that time
def _pose_at(rows: np.ndarray, turns: np.ndarray, stamp: float) -> np.ndarray:
    return np.array(
        [
            np.interp(stamp, rows[:, 0], rows[:, 1]),
            np.interp(stamp, rows[:, 0], rows[:, 2]),
            np.interp(stamp, rows[:, 0], turns),
        ]
    )


# odometry and AMCL's positions, rows of stamp, x, y, yaw -> where these moved in another way
def find_position_jumps(odometry: np.ndarray, places: np.ndarray) -> list[Incident]:
    if not len(odometry):
        return []
    turns = np.unwrap(odometry[:, 3])
    driven = [_pose_at(odometry, turns, stamp) for stamp in places[:, 0]]

    # indexes of two places -> how far the second is from where the robot drove to (m, rad)
    def get_error(before: int, after: int) -> tuple[float, float]:
        expected = _go(places[before, 1:], _way(driven[before], driven[after]))
        x, y, yaw = places[after, 1:]
        off_m = math.hypot(x - expected[0], y - expected[1])
        return off_m, abs(math.remainder(yaw - expected[2], math.tau))

    # Last place before each correction, and the one that it led to
    jumps: list[tuple[int, int]] = []
    for after in range(len(places)):
        # A correction is only counted once
        first = jumps[-1][1] if jumps else 0
        for before in range(after - 1, first - 1, -1):
            # AMCL is silent while the robot stands, so the place before counts however old it is
            if before < after - 1 and places[after, 0] - places[before, 0] > JUMP_WINDOW_S:
                break
            off_m, off_rad = get_error(before, after)
            if off_m >= JUMP_M or off_rad >= JUMP_RAD:
                jumps.append((before, after))
                break
    found = []
    for start, end in join([(places[after, 0],) * 2 for _, after in jumps], SAME_S):
        inside = [jump for jump in jumps if start <= places[jump[1], 0] <= end]
        # All of them together, or the largest one if it jumped back
        off_m, off_rad = max(
            [get_error(inside[0][0], inside[-1][1]), *(get_error(*jump) for jump in inside)],
            key=lambda error: max(error[0] / JUMP_M, error[1] / JUMP_RAD),
        )
        found.append(
            Incident(
                IncidentKind.POSITION_JUMP,
                start,
                end,
                f"The robot's place on the map jumped by {off_m * 100:.0f} cm and "
                f'{math.degrees(off_rad):.0f} degrees',
            )
        )
    return found


# goal and end of the recording (s) -> when it ended, or the recording did
def _end(goal: Goal, end_s: float) -> float:
    return end_s if goal.end_s is None else goal.end_s


# odometry, goals and end of the recording (s) -> when it had a goal, but stayed where it was
def find_stuck(odometry: np.ndarray, goals: list[Goal], end_s: float) -> list[Incident]:
    stays = []
    for goal in goals:
        if goal.action != DRIVE:
            continue
        until = _end(goal, end_s)
        rows = odometry[(odometry[:, 0] >= goal.start_s) & (odometry[:, 0] <= until)]
        if not len(rows):
            continue
        since = rows[0]
        for row in [*rows, None]:
            if (
                row is not None
                and math.hypot(row[1] - since[1], row[2] - since[2]) <= STUCK_M
                and abs(math.remainder(row[3] - since[3], math.tau)) <= STUCK_RAD
            ):
                continue
            left = rows[-1][0] if row is None else row[0]
            if left - since[0] >= STUCK_S:
                stays.append((since[0], left))
            since = row
    return [
        Incident(
            IncidentKind.STUCK,
            start,
            end,
            f'The robot did not get on for {end - start:.0f} s, though it had a goal',
        )
        for start, end in join(stays, SAME_S)
    ]


def find_recoveries(goals: list[Goal], end_s: float) -> list[Incident]:
    used = [
        (goal.start_s, _end(goal, end_s), RECOVERIES[goal.action])
        for goal in goals
        if goal.action in RECOVERIES
    ]
    found = []
    for start, end in join([one[:2] for one in used], SAME_S):
        did = [what for begin, _, what in sorted(used) if start <= begin <= end]
        # Each only once, in the order in which they began
        found.append(
            Incident(
                IncidentKind.RECOVERY,
                start,
                end,
                f'Nav2 found no way on, so the robot {", ".join(dict.fromkeys(did))}',
            )
        )
    return found


# goals -> when the robot was docking, docked or undocking, where it has to be close
def _docked(goals: list[Goal], end_s: float) -> list[tuple[float, float]]:
    drives = [goal for goal in goals if goal.action == DRIVE]
    docks = [goal for goal in goals if goal.action == 'dock_robot']
    undocks = [goal for goal in goals if goal.action == 'undock_robot']
    intervals = []
    for dock in docks:
        since, until = dock.start_s, _end(dock, end_s)
        for drive in drives:
            # Docking begins with a drive to the front of the dock, on which nothing may be close
            if drive.start_s < until and _end(drive, end_s) > dock.start_s:
                since = max(since, min(_end(drive, end_s), until))
        if dock.was_aborted:
            intervals.append((since, until + LEAVE_S))
            continue
        # Docked until it has left, or has driven off without undocking
        left = [_end(undock, end_s) for undock in undocks if undock.start_s >= until]
        left += [drive.start_s + LEAVE_S for drive in drives if drive.start_s >= until]
        intervals.append((since, min(left, default=end_s)))
    for undock in undocks:
        is_first = all(undock.start_s <= other.start_s for other in docks + undocks)
        # It was docked already when the recording began
        since = 0.0 if is_first else undock.start_s
        until = _end(undock, end_s) + (LEAVE_S if undock.was_aborted else 0.0)
        intervals.append((since, until))
    return intervals


def find_too_close(room: Signal, goals: list[Goal], end_s: float) -> list[Incident]:
    free = Signal(room.stamps, room.values.copy())
    for start, end in _docked(goals, end_s):
        free.values[(room.stamps >= start) & (room.stamps <= end)] = math.inf
    found = []
    for start, end in join(below(free, CLOSE_M), SAME_S):
        least_m = free.values[(free.stamps >= start) & (free.stamps <= end)].min()
        found.append(
            Incident(
                IncidentKind.TOO_CLOSE,
                start,
                end,
                f'There was only {least_m * 100:.1f} cm of room around the robot'
                if least_m > 0
                else 'Something touched the robot',
            )
        )
    return found


# Nav2 also aborts a goal when it gets a new one of the same kind
def _was_replaced(goal: Goal, goals: list[Goal]) -> bool:
    return any(
        other.action == goal.action
        and goal.start_s < other.start_s <= goal.end_s
        and (other.end_s is None or other.end_s > goal.end_s)
        for other in goals
    )


def find_given_up(goals: list[Goal]) -> list[Incident]:
    what = {
        DRIVE: 'Nav2 gave up on a drive',
        'dock_robot': 'The robot could not dock',
        'undock_robot': 'The robot could not undock',
    }
    return [
        Incident(IncidentKind.GAVE_UP, goal.end_s, goal.end_s, what[goal.action])
        for goal in goals
        if goal.was_aborted and goal.action in what and not _was_replaced(goal, goals)
    ]


def find_overload(load: Signal) -> list[Incident]:
    busy = below(Signal(load.stamps, -load.values), -BUSY_PERCENT)
    return [
        Incident(
            IncidentKind.OVERLOADED,
            start,
            end,
            f'The computer was fully busy for {end - start:.0f} s',
        )
        for start, end in busy
        if end - start >= BUSY_S
    ]


# recording -> all incidents of its run, the first one first, with stamps of the recording again
def find_incidents(recording: Recording) -> list[Incident]:
    clock = recording.clock

    def to_robot(stamps: np.ndarray | float) -> np.ndarray:
        return convert(stamps, clock[:, 0], clock[:, 1])

    def to_recording(stamp: float) -> float:
        return float(convert(stamp, clock[:, 1], clock[:, 0]))

    empty = Signal(np.array([]), np.array([]))

    def signal(name: str) -> Signal:
        found = recording.signals.get(name, empty)
        return Signal(to_robot(found.stamps), found.values)

    odometry, places = recording.odometry.copy(), recording.places.copy()
    odometry[:, 0], places[:, 0] = to_robot(odometry[:, 0]), to_robot(places[:, 0])
    goals = [
        replace(
            goal,
            start_s=float(to_robot(goal.start_s)),
            end_s=None if goal.end_s is None else float(to_robot(goal.end_s)),
        )
        for goal in recording.goals
    ]
    end_s = float(to_robot(recording.length_s))
    found = [
        *find_position_jumps(odometry, places),
        *find_stuck(odometry, goals, end_s),
        *find_recoveries(goals, end_s),
        *find_too_close(signal('room'), goals, end_s),
        *find_given_up(goals),
    ]
    found = [
        *(
            replace(one, start_s=to_recording(one.start_s), end_s=to_recording(one.end_s))
            for one in found
        ),
        # The computer has only real time
        *find_overload(recording.signals.get('load', empty)),
    ]
    # What ended before the run belongs to the one before, whose recording has it too
    found = [one for one in found if one.end_s >= recording.began_s]
    return sorted(found, key=lambda one: one.start_s)
