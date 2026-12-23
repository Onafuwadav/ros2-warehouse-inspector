# Unit tests for the rule that keeps the robot from getting stuck beside something

import math

from inspector_learning.keep_clear import (
    CHOICES, KEEP_M, keep_clear, POINTS, poses_after, room_at, room_kept)
import numpy as np
import pytest

AHEAD = np.array([0.26, 0.0])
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


# Small steps along the arc have to end at the same place
@pytest.mark.parametrize('speed', [(0.26, 0.0), (0.26, 1.82), (-0.13, 1.0), (0.0, 1.0)])
def test_poses_after(speed):
    x = y = yaw = 0.0
    for _ in range(10_000):
        x += speed[0] * math.cos(yaw) * 0.8e-4
        y += speed[0] * math.sin(yaw) * 0.8e-4
        yaw += speed[1] * 0.8e-4
    assert poses_after(np.array([speed]), 0.8)[0] == pytest.approx((x, y, yaw), abs=1e-4)


# The circle reaches 23 cm in every direction, the body 19.65 cm to the rear and 15.3 cm sideways
@pytest.mark.parametrize('point, pose, room', [
    ((0.5, 0.0), (0.0, 0.0, 0.0), 0.27), ((0.0, -0.5), (0.0, 0.0, 0.0), 0.27),
    ((0.5, 0.0), (0.1, 0.0, 0.0), 0.17), ((0.0, 0.5), (0.0, 0.1, 1.0), 0.17),
    ((0.1, 0.1), (0.0, 0.0, 0.0), 0.1414 - 0.23),
    # Behind a rear corner, which is outside of the circle, and the same turned to the left
    ((-0.2265, 0.193), (0.0, 0.0, 0.0), 0.05), ((-0.193, -0.2265), (0.0, 0.0, math.pi / 2), 0.05)])
def test_room_around_the_robot(point, pose, room):
    points = np.array([point] * POINTS)
    assert room_at(points, np.array([pose]))[0] == pytest.approx(room, abs=1e-4)


def test_room_counts_from_the_sixth_point():
    points = np.array([(0.3 + 0.1 * i, 0.0) for i in range(POINTS)])
    assert room_at(points, HERE) == pytest.approx([0.8 - 0.23])
    assert room_at(points[1:], HERE) == np.inf
    assert room_at(np.empty((0, 2)), HERE) == np.inf


# Something thin beside the way is passed in between, and must not be missed
def test_way_there_counts_too():
    post = np.array([(0.104, 0.28)] * POINTS)
    assert room_at(post, poses_after(AHEAD[None], 0.8))[0] > 0.055
    assert room_kept(post, AHEAD[None])[0] == pytest.approx(0.05, abs=1e-3)


@pytest.mark.parametrize('points', [
    np.empty((0, 2)), wall_ahead(0.6), wall_on_the_left(0.3), gap(0.6)])
def test_command_with_enough_room_stays_as_it_is(points):
    assert np.array_equal(keep_clear(points, AHEAD), AHEAD)


def test_robot_slows_down_or_turns_away_before_a_wall():
    points = wall_ahead(0.4)
    command = keep_clear(points, AHEAD)
    assert room_kept(points, AHEAD[None])[0] < KEEP_M <= room_kept(points, command[None])[0]


@pytest.mark.parametrize('side', [1.0, -1.0])
def test_robot_leaves_a_wall_beside_it_and_still_drives_on(side):
    speed, turning = keep_clear(gap(0.6, side * 0.04), AHEAD)
    assert speed > 0.0
    assert side * turning < 0.0


# The wall is closer than any command can put right in time
def test_robot_backs_away_from_a_wall_right_ahead():
    points = wall_ahead(0.18)
    assert room_kept(points, CHOICES).max() < KEEP_M
    assert keep_clear(points, AHEAD)[0] < 0.0


# Its rear corners would come within 3 cm of the walls, though the circle has room
def test_robot_does_not_turn_round_in_a_gap():
    points = gap(0.56)
    turn = np.array([0.0, 1.82])
    assert room_kept(points, turn[None])[0] < KEEP_M
    assert room_kept(points, keep_clear(points, turn)[None])[0] >= KEEP_M
