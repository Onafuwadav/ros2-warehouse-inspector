# Unit tests for the rule that keeps the robot from getting stuck beside something

import math

from inspector_learning.keep_clear import (
    AHEAD_S, CHOICES, DELAY_S, KEEP_M, keep_clear, MONITOR_POINTS, poses_ahead, room_at, room_kept)
import numpy as np
import pytest

AHEAD = np.array([0.26, 0.0])
# Largest change per second (m/s^2, rad/s^2), as in config/policy.yaml
MAX_ACCEL = np.array([2.5, 3.2])
HERE = np.zeros((1, 3))


# Points along a wall, this far to the left of the robot, 5 mm apart like those of the laser
def wall_on_the_left(distance_m):
    along = np.arange(-1.0, 1.0, 0.005)
    return np.stack([along, np.full(len(along), distance_m)], axis=1)


# Points along a wall this far ahead
def wall_ahead(distance_m):
    return wall_on_the_left(distance_m)[:, ::-1]


# Walls on both sides, with the robot this far to the left of the middle
def gap(width_m, offset_m=0.0):
    return np.concatenate([wall_on_the_left(width_m / 2 - offset_m),
                           wall_on_the_left(-width_m / 2 - offset_m)])


# points, command and the last one sent, which is the same if not given
# -> least room on the way of the command and at its end (m)
def room_of(points, command, last=None):
    last = command if last is None else last
    return room_kept(points, command[None], last, MAX_ACCEL).min()


# Worked out in small steps: the last command goes on for a while, then the speed changes slowly
@pytest.mark.parametrize('command, last', [
    ((0.26, 0.0), (0.26, 0.0)), ((0.26, 1.0), (0.26, 1.0)), ((-0.13, 1.0), (0.26, -1.0)),
    ((0.0, 0.0), (0.0, 1.82))])
def test_poses_ahead(command, last):
    x = y = yaw = 0.0
    speed, turning = last
    for i in range(10_000):
        if i * 1e-4 >= DELAY_S:
            speed += min(max(command[0] - speed, -2.5e-4), 2.5e-4)
            turning += min(max(command[1] - turning, -3.2e-4), 3.2e-4)
        x += speed * math.cos(yaw) * 1e-4
        y += speed * math.sin(yaw) * 1e-4
        yaw += turning * 1e-4
    poses = poses_ahead(np.array([command, (0.0, 0.0)]), np.array(last), MAX_ACCEL)
    assert poses.shape == (10, 2, 3)
    assert DELAY_S + AHEAD_S == pytest.approx(1.0)
    assert poses[-1, 0] == pytest.approx((x, y, yaw), abs=5e-3)


# The circle reaches 23 cm in every direction, the body 19.65 cm to the rear and 15.3 cm sideways
@pytest.mark.parametrize('point, pose, room', [
    ((0.5, 0.0), (0.0, 0.0, 0.0), 0.27), ((0.0, -0.5), (0.0, 0.0, 0.0), 0.27),
    ((0.5, 0.0), (0.1, 0.0, 0.0), 0.17), ((0.0, 0.5), (0.0, 0.1, 1.0), 0.17),
    ((0.1, 0.1), (0.0, 0.0, 0.0), 0.1414 - 0.23),
    # Behind a rear corner, which is outside of the circle, and the same turned to the left
    ((-0.2265, 0.193), (0.0, 0.0, 0.0), 0.05), ((-0.193, -0.2265), (0.0, 0.0, math.pi / 2), 0.05)])
def test_room_around_the_robot(point, pose, room):
    points = np.array([point] * MONITOR_POINTS)
    assert room_at(points, np.array([pose]))[0] == pytest.approx(room, abs=1e-4)


def test_room_counts_from_the_sixth_point():
    points = np.array([(0.3 + 0.1 * i, 0.0) for i in range(MONITOR_POINTS)])
    assert room_at(points, HERE) == pytest.approx([0.8 - 0.23])
    assert room_at(points[1:], HERE) == np.inf
    assert room_at(np.empty((0, 2)), HERE) == np.inf


# Something thin beside the way is passed in between, and must not be missed
def test_way_there_counts_too():
    post = np.array([(0.104, 0.28)] * MONITOR_POINTS)
    assert room_at(post, np.array([(0.26, 0.0, 0.0)]))[0] > 0.09
    assert room_of(post, AHEAD) == pytest.approx(0.05, abs=1e-3)


@pytest.mark.parametrize('points', [
    np.empty((0, 2)), wall_ahead(0.6), wall_on_the_left(0.3), gap(0.6)])
def test_command_with_enough_room_stays_as_it_is(points):
    assert np.array_equal(keep_clear(points, AHEAD, AHEAD, MAX_ACCEL), AHEAD)


def test_robot_slows_down_or_turns_away_before_a_wall():
    points = wall_ahead(0.45)
    command = keep_clear(points, AHEAD, AHEAD, MAX_ACCEL)
    assert room_of(points, AHEAD) < KEEP_M <= room_of(points, command, AHEAD)


@pytest.mark.parametrize('side', [1.0, -1.0])
def test_robot_leaves_a_wall_beside_it_and_still_drives_on(side):
    speed, turning = keep_clear(gap(0.6, side * 0.035), AHEAD, AHEAD, MAX_ACCEL)
    assert speed > 0.0
    assert -1.0 < side * turning < 0.0


# With so little time left it matters which way the robot is turning already
def test_turn_that_goes_on_for_a_while_counts():
    points = gap(0.6, 0.02)
    to_the_right = np.array([0.26, -0.5])
    assert np.array_equal(keep_clear(points, to_the_right, AHEAD, MAX_ACCEL), to_the_right)
    turning_left = np.array([0.26, 1.82])
    assert not np.array_equal(
        keep_clear(points, to_the_right, turning_left, MAX_ACCEL), to_the_right)


# The wall is closer than any command can put right in time
def test_robot_backs_away_from_a_wall_right_ahead():
    points = wall_ahead(0.18)
    standing = np.zeros(2)
    assert room_kept(points, CHOICES, standing, MAX_ACCEL)[0].max() < KEEP_M
    assert keep_clear(points, AHEAD, standing, MAX_ACCEL)[0] < 0.0


# No command keeps the distance in a gap like this, and driving on is as good as the best
def test_robot_drives_on_if_that_is_as_good_as_anything_else():
    points = gap(0.53)
    assert room_kept(points, CHOICES, AHEAD, MAX_ACCEL)[0].max() < KEEP_M
    assert keep_clear(points, AHEAD, AHEAD, MAX_ACCEL) == pytest.approx(AHEAD)


# The circle has 5 cm of room there, but the rear corners would have 3 cm
def test_robot_does_not_turn_round_in_a_gap():
    points = gap(0.56)
    turn, standing = np.array([0.0, 1.82]), np.zeros(2)
    assert room_of(points, turn, standing) < KEEP_M
    command = keep_clear(points, turn, standing, MAX_ACCEL)
    assert room_of(points, command, standing) >= KEEP_M
