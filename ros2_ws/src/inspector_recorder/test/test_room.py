# Tests of room.py: laser scan -> room around the robot

import math

from inspector_recorder.room import room_around
import pytest


# 8 beams 45 degrees apart starting straight ahead, all 3 m long except the given one
@pytest.mark.parametrize('beam, range_m, expected', [
    (0, 0.5325, 0.4), (2, 0.253, 0.1), (4, 0.1, 0.0),
    # Ends 0.2325 m ahead and 0.2325 m aside, so 0.1 m and 0.0795 m from the body's corner
    (1, 0.2325 * math.sqrt(2), math.hypot(0.1, 0.0795))])
def test_room_is_measured_from_the_robots_body(beam, range_m, expected):
    ranges = [3.0] * 8
    ranges[beam] = range_m
    assert room_around(ranges, 0.0, math.pi / 4) == pytest.approx(expected)


def test_room_without_echoes_is_infinite():
    assert room_around([math.inf, math.nan], 0.0, 1.0) == math.inf
    assert room_around([], 0.0, 1.0) == math.inf


# Its own arm column stands closer to the laser than it can measure
def test_the_robot_does_not_touch_itself():
    assert room_around([-math.inf, 1.1325], -0.1, 0.1) == pytest.approx(1.0)
