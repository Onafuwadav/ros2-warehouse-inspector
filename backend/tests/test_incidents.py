# Tests of incidents.py: a drive as the robot recorded it -> what went wrong in it

import math
import uuid

import numpy as np
import pytest

from app.incidents import find_incidents, join
from app.models import IncidentKind, Kind
from app.recordings import Goal, Recording, Signal

SPEED = 0.25


# A drive along the x axis, seen 10 times a second, and all that may be wrong with it
class Drive:
    def __init__(self, length_s: float = 60.0, slowness: float = 1.0) -> None:
        self.length_s = length_s
        self.began_s = 0.0
        # Seconds of the recording for one on the robot's clock
        self.slowness = slowness
        self.stamps = np.arange(0.0, length_s + 0.05, 0.1)
        self.x = SPEED * self.stamps
        self.yaw = np.zeros_like(self.x)
        self.goals = [Goal('navigate_to_pose', 0.0, length_s)]
        self.signals: dict[str, Signal] = {}
        # Where the map's origin is seen from the odometry, for each second
        self.shifts = {0.0: (0.0, 0.0, 0.0)}

    # The robot stands still for a while, and then drives on
    def stop(self, start_s: float, end_s: float) -> None:
        still = (self.stamps >= start_s) & (self.stamps < end_s)
        self.x = np.cumsum(np.where(still, 0.0, SPEED * 0.1)) - SPEED * 0.1

    # From this time on AMCL's position differs by so much from what the wheels say (m, rad)
    def shift(self, stamp_s: float, x: float, y: float = 0.0, yaw: float = 0.0) -> None:
        self.shifts[stamp_s] = (x, y, yaw)

    def measure(self, name: str, *parts: tuple[float, float]) -> None:
        # parts are (until when, value), each measured 5 times a second
        stamps = np.arange(0.0, self.length_s, 0.2)
        ends = np.array([end for end, _ in parts])
        values = np.array([value for _, value in parts])
        self.signals[name] = Signal(stamps * self.slowness, values[np.searchsorted(ends, stamps)])

    def record(self) -> Recording:
        places = []
        for stamp in np.arange(0.0, self.length_s, 1.0):
            x, y, yaw = self.shifts[max(at for at in self.shifts if at <= stamp)]
            driven = np.interp(stamp, self.stamps, self.x)
            turned = np.interp(stamp, self.stamps, self.yaw)
            places.append((stamp * self.slowness, driven + x, y, turned + yaw))
        recorded = self.stamps * self.slowness
        for goal in self.goals:
            goal.start_s *= self.slowness
            goal.end_s = goal.end_s and goal.end_s * self.slowness
        return Recording(
            run_id=uuid.uuid4(),
            kind=Kind.INSPECT,
            start_ns=0,
            length_s=self.length_s * self.slowness,
            began_s=self.began_s,
            signals=self.signals,
            odometry=np.stack([recorded, self.x, np.zeros_like(self.x), self.yaw], axis=1),
            places=np.array(places),
            goals=self.goals,
            pictures=[],
            # The robot's clock does not begin at 0
            clock=np.stack([recorded, self.stamps + 1000.0], axis=1),
            is_cut_off=False,
        )

    # -> (kind, start, end) in whole seconds, and what they say
    def find(self) -> tuple[list[tuple], list[str]]:
        found = find_incidents(self.record())
        rows = [(one.kind, round(one.start_s), round(one.end_s)) for one in found]
        return rows, [one.detail for one in found]


@pytest.fixture
def drive() -> Drive:
    return Drive()


def test_a_normal_drive_has_no_incidents(drive):
    drive.measure('room', (100, 0.5))
    drive.measure('load', (100, 80.0))
    assert drive.find() == ([], [])


def test_a_recording_without_anything_in_it_has_no_incidents(drive):
    recording = drive.record()
    recording.odometry = recording.odometry[:0]
    recording.places = recording.places[:0]
    recording.clock = recording.clock[:0]
    assert find_incidents(recording) == []


def test_a_corrected_position_is_found(drive):
    drive.shift(30.0, 0.3, 0.4)
    rows, details = drive.find()
    assert rows == [(IncidentKind.POSITION_JUMP, 30, 30)]
    assert details == ["The robot's place on the map jumped by 50 cm and 0 degrees"]


def test_corrections_soon_after_each_other_are_one_incident(drive):
    drive.shift(10.0, 0.4)
    drive.shift(13.0, 0.9)
    drive.shift(30.0, 0.5)
    rows, details = drive.find()
    assert rows == [(IncidentKind.POSITION_JUMP, 10, 13), (IncidentKind.POSITION_JUMP, 30, 30)]
    assert ['90 cm' in details[0], '40 cm' in details[1]] == [True, True]


def test_a_jump_and_back_tells_the_larger_one(drive):
    drive.shift(30.0, 1.0)
    drive.shift(32.0, 0.0)
    rows, details = drive.find()
    assert rows == [(IncidentKind.POSITION_JUMP, 30, 32)]
    assert '100 cm' in details[0]


# AMCL says nothing while the robot stands, here for 20 s in which it is moved
def test_a_correction_after_a_pause_is_found(drive):
    drive.stop(20.0, 40.0)
    drive.goals = []
    drive.shift(35.0, 1.0)
    recording = drive.record()
    is_known = (recording.places[:, 0] <= 20) | (recording.places[:, 0] >= 40)
    recording.places = recording.places[is_known]
    (found,) = find_incidents(recording)
    assert (found.kind, found.start_s) == (IncidentKind.POSITION_JUMP, 40)


# 5.5 cm a second are more than 30 cm after 6 s
def test_a_correction_in_small_steps_is_found(drive):
    for step in range(1, 9):
        drive.shift(20.0 + step, 0.055 * step)
    assert drive.find()[0] == [(IncidentKind.POSITION_JUMP, 26, 26)]


def test_a_corrected_heading_is_found(drive):
    drive.shift(30.0, 0.0, 0.0, math.radians(30))
    rows, details = drive.find()
    assert [kind for kind, *_ in rows] == [IncidentKind.POSITION_JUMP]
    assert 'and 30 degrees' in details[0]


def test_small_or_slow_corrections_are_no_incident(drive):
    # 28 cm at once, and then 2 cm a second, back to where it was
    drive.shift(10.0, 0.28)
    for step in range(1, 15):
        drive.shift(25.0 + step, 0.28 - 0.02 * step)
    assert drive.find()[0] == []


# The difference is measured along the way of the robot, so it stays small when the robot turns
def test_turning_is_no_correction(drive):
    drive.yaw = np.linspace(0.0, 4 * math.pi, len(drive.x))
    drive.x = np.zeros_like(drive.x)
    drive.goals = []
    assert drive.find()[0] == []


def test_a_robot_that_does_not_get_on_is_found(drive):
    drive.stop(20.0, 35.0)
    rows, details = drive.find()
    ((kind, start, end),) = rows
    assert kind == IncidentKind.STUCK
    # Up to 10 cm of the way count as standing still
    assert start == pytest.approx(20, abs=1) and end == pytest.approx(35, abs=1)
    assert 'did not get on for 15 s' in details[0]


def test_a_robot_that_is_stuck_until_the_end_is_found(drive):
    drive.stop(40.0, 100.0)
    drive.goals[0].end_s = None
    assert [row[0] for row in drive.find()[0]] == [IncidentKind.STUCK]


def test_standing_still_for_a_reason_is_no_incident(drive):
    # Too short, and then without a goal, such as in front of a marker
    drive.stop(20.0, 28.0)
    assert drive.find()[0] == []
    drive = Drive()
    drive.stop(20.0, 40.0)
    drive.goals = [Goal('navigate_to_pose', 0.0, 20.0), Goal('navigate_to_pose', 40.0, 60.0)]
    drive.goals.append(Goal('inspect_shelves', 0.0, 60.0))
    assert drive.find()[0] == []


def test_turning_on_the_spot_is_not_stuck(drive):
    drive.x = np.zeros_like(drive.x)
    drive.yaw = 0.5 * drive.stamps
    assert drive.find()[0] == []


# 16 s of the recording are 8 s for the robot, whose simulation runs at half the speed
def test_times_are_those_of_the_robots_clock():
    drive = Drive(slowness=2.0)
    drive.stop(20.0, 28.0)
    assert drive.find()[0] == []
    drive = Drive(slowness=2.0)
    drive.stop(20.0, 32.0)
    ((kind, start, end),) = drive.find()[0]
    assert kind == IncidentKind.STUCK
    # But they are told as those of the recording
    assert start == pytest.approx(40, abs=2) and end == pytest.approx(64, abs=2)


# 6 s of real time are only 3 s for the robot, but the computer was busy for all of them
def test_load_is_measured_in_real_time():
    drive = Drive(slowness=2.0)
    drive.measure('load', (20.0, 50.0), (23.0, 100.0), (99.0, 50.0))
    rows, details = drive.find()
    assert rows == [(IncidentKind.OVERLOADED, 40, 46)]
    assert 'for 6 s' in details[0]


def test_recoveries_that_follow_each_other_are_one_incident(drive):
    drive.goals += [
        Goal('wait', 16.0, 21.0),
        Goal('spin', 10.0, 14.0),
        Goal('spin', 22.0, 24.0),
        Goal('backup', 50.0),
    ]
    rows, details = drive.find()
    assert rows == [(IncidentKind.RECOVERY, 10, 24), (IncidentKind.RECOVERY, 50, 60)]
    assert details == [
        'Nav2 found no way on, so the robot turned on the spot, waited',
        'Nav2 found no way on, so the robot drove back a little',
    ]


def test_too_little_room_is_found(drive):
    drive.measure(
        'room', (10, 0.5), (12, 0.02), (14, 0.4), (15, 0.0), (40, 0.5), (41, 0.01), (99, 1)
    )
    rows, details = drive.find()
    assert rows == [(IncidentKind.TOO_CLOSE, 10, 15), (IncidentKind.TOO_CLOSE, 40, 41)]
    assert details == [
        'Something touched the robot',
        'There was only 1.0 cm of room around the robot',
    ]


def test_endless_room_ends_being_too_close(drive):
    drive.measure('room', (10, 0.5), (12, 0.004), (50, math.inf), (99, 0.5))
    rows, details = drive.find()
    assert rows == [(IncidentKind.TOO_CLOSE, 10, 12)]
    assert 'only 0.4 cm' in details[0]


@pytest.mark.parametrize(
    'goals',
    [
        [Goal('dock_robot', 10.0, 20.0), Goal('undock_robot', 40.0, 45.0)],
        # The recording begins or ends while it is docked
        [Goal('undock_robot', 40.0, 45.0)],
        [Goal('dock_robot', 10.0, 20.0)],
        # The first try failed
        [
            Goal('dock_robot', 10, 15, was_aborted=True),
            Goal('dock_robot', 16, 20),
            Goal('undock_robot', 40, 45),
        ],
        # So did the first try to leave
        [
            Goal('dock_robot', 10, 20),
            Goal('undock_robot', 30, 35, was_aborted=True),
            Goal('undock_robot', 40, 45),
        ],
    ],
)
def test_a_docked_robot_may_be_close(drive, goals):
    drive.goals = goals
    drive.measure('room', (15, 0.5), (44, 0.01), (99, 0.5))
    assert IncidentKind.TOO_CLOSE not in [kind for kind, *_ in drive.find()[0]]


def test_it_may_not_be_close_after_it_has_left_the_dock(drive):
    drive.goals = [Goal('dock_robot', 10.0, 20.0), Goal('undock_robot', 30.0, 35.0)]
    drive.measure('room', (40, 0.01), (99, 0.5))
    # Before docking and after undocking
    assert [kind for kind, *_ in drive.find()[0]] == [IncidentKind.TOO_CLOSE] * 2


# Docking begins with the drive there, on which the robot must keep its distance
def test_it_may_not_be_close_on_its_way_to_the_dock(drive):
    drive.goals = [
        Goal('dock_robot', 5.0, 45.0),
        Goal('navigate_to_pose', 5.0, 35.0),
        Goal('undock_robot', 50.0, 55.0),
    ]
    drive.measure('room', (20, 0.5), (25, 0.0), (36, 0.5), (54, 0.0), (99, 0.5))
    assert drive.find()[0] == [(IncidentKind.TOO_CLOSE, 20, 25)]


@pytest.mark.parametrize(
    'goals',
    [
        [Goal('dock_robot', 0.0, 20.0, was_aborted=True)],
        [Goal('dock_robot', 0.0, 10.0), Goal('undock_robot', 15.0, 20.0, was_aborted=True)],
        # It left without undocking
        [Goal('dock_robot', 0.0, 10.0), Goal('navigate_to_pose', 20.0, 60.0)],
    ],
)
def test_it_may_only_be_close_for_a_while_after_it_failed_to_dock(drive, goals):
    drive.goals = goals
    drive.measure('room', (28, 0.0), (40, 0.5), (44, 0.0), (99, 0.5))
    found = [row for row in drive.find()[0] if row[0] == IncidentKind.TOO_CLOSE]
    assert found == [(IncidentKind.TOO_CLOSE, 40, 44)]


def test_only_the_first_undocking_can_have_begun_before_the_recording(drive):
    drive.goals = [
        Goal('dock_robot', 20.0, 30.0),
        Goal('undock_robot', 31.0, 33.0, was_aborted=True),
        Goal('undock_robot', 34.0, 40.0),
    ]
    drive.measure('room', (5, 0.5), (6, 0.0), (21, 0.5), (39, 0.0), (99, 0.5))
    found = [row for row in drive.find()[0] if row[0] == IncidentKind.TOO_CLOSE]
    assert found == [(IncidentKind.TOO_CLOSE, 5, 6)]


# The recording begins before the run, and the one of the run before has that part too
def test_what_ended_before_the_run_is_left_out(drive):
    drive.goals += [Goal('wait', 1.0, 2.0), Goal('spin', 20.0, 24.0), Goal('spin', 40.0, 44.0)]
    drive.began_s = 22.0
    assert drive.find()[0] == [(IncidentKind.RECOVERY, 20, 24), (IncidentKind.RECOVERY, 40, 44)]


# Times after the odometry has stopped are not all the same moment
def test_incidents_are_dated_without_odometry(drive):
    drive.goals = [Goal('navigate_to_pose', 0.0, 50.0, was_aborted=True)]
    drive.measure('room', (30, 0.5), (40, 0.0), (99, 0.5))
    recording = drive.record()
    recording.odometry = recording.odometry[:200]
    recording.clock = recording.clock[:200]
    recording.places = recording.places[:19]
    found = [(one.kind, round(one.start_s), round(one.end_s)) for one in find_incidents(recording)]
    assert found == [(IncidentKind.TOO_CLOSE, 30, 40), (IncidentKind.GAVE_UP, 50, 50)]


# Such as a click on the map while the robot is driving
def test_a_drive_that_was_replaced_was_not_given_up(drive):
    drive.goals = [
        Goal('navigate_to_pose', 0.0, 20.1, was_aborted=True),
        Goal('navigate_to_pose', 20.0, 40.0, was_aborted=True),
        Goal('navigate_to_pose', 41.0, 60.0),
    ]
    assert drive.find()[0] == [(IncidentKind.GAVE_UP, 40, 40)]


def test_what_was_given_up_is_found(drive):
    drive.goals = [
        Goal('navigate_to_pose', 0.0, 10.0, was_aborted=True),
        Goal('navigate_to_pose', 11.0, 20.0),
        Goal('dock_robot', 21.0, 30.0, was_aborted=True),
        Goal('undock_robot', 31.0, 40.0, was_aborted=True),
        # The backend has this from the robot itself
        Goal('inspect_shelves', 0.0, 45.0, was_aborted=True),
    ]
    rows, details = drive.find()
    assert rows == [(IncidentKind.GAVE_UP, at, at) for at in (10, 30, 40)]
    assert details == [
        'Nav2 gave up on a drive',
        'The robot could not dock',
        'The robot could not undock',
    ]


def test_a_computer_that_is_too_busy_is_found(drive):
    drive.measure('load', (10, 80.0), (13, 100.0), (20, 50.0), (27, 99.0), (99, 94.0))
    rows, details = drive.find()
    assert rows == [(IncidentKind.OVERLOADED, 20, 27)]
    assert details == ['The computer was fully busy for 7 s']


def test_incidents_come_in_order(drive):
    drive.measure('load', (30, 50.0), (99, 100.0))
    drive.goals.append(Goal('spin', 40.0, 45.0))
    drive.measure('room', (5, 0.5), (6, 0.0), (99, 1.0))
    drive.shift(20.0, 1.0)
    assert [kind for kind, *_ in drive.find()[0]] == [
        IncidentKind.TOO_CLOSE,
        IncidentKind.POSITION_JUMP,
        IncidentKind.OVERLOADED,
        IncidentKind.RECOVERY,
    ]


def test_intervals_are_put_together():
    assert join([], 5.0) == []
    assert join([(10, 12), (0, 4), (8, 9), (20, 30), (22, 25)], 5.0) == [(0, 12), (20, 30)]
