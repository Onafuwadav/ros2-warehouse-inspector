# Unit tests for turning laser, path and goal into the numbers the network sees

import math

from inspector_learning import observation as ob
import numpy as np
import pytest


# 360 ranges with nothing in sight, except a wall at distance_m over the given degrees
def scan_with(degrees, distance_m):
    ranges = np.full(360, np.inf)
    ranges[degrees] = distance_m
    return ranges


@pytest.mark.parametrize('degree, sector', [(0, 0), (9, 0), (10, 1), (90, 9), (359, 35)])
def test_scan_keeps_the_nearest_range_of_each_sector(degree, sector):
    bins = ob.bin_scan(scan_with([degree], 0.7))
    assert bins[sector] == pytest.approx(0.7)
    assert np.delete(bins, sector) == pytest.approx(3.5)


@pytest.mark.parametrize('value, expected', [
    (math.nan, 3.5), (math.inf, 3.5), (20.0, 3.5), (-math.inf, 3.5)])
def test_scan_limits_odd_ranges(value, expected):
    assert ob.bin_scan(np.full(360, value)) == pytest.approx(expected)


@pytest.mark.parametrize('count', [0, 35])
def test_scan_with_too_few_ranges_is_refused(count):
    with pytest.raises(ValueError):
        ob.bin_scan(np.ones(count))


def test_path_ahead_starts_beside_the_robot_and_stays_on_the_last_point():
    # The path runs along x to 2.0 m, and the robot stands 0.3 m to its left, looking along it
    path = np.stack([np.arange(0.0, 2.01, 0.05), np.zeros(41)], axis=1)
    ahead = ob.path_ahead(path, (1.0, 0.3, 0.0))
    assert ahead.shape == (16, 2)
    assert ahead[0] == pytest.approx([0.0, -0.3])
    assert ahead[5] == pytest.approx([0.5, -0.3])
    assert ahead[10:] == pytest.approx(np.tile([1.0, -0.3], (6, 1)))


def test_path_ahead_turns_with_the_robot():
    path = np.array([[0.0, 0.0], [0.0, 3.0]])
    # The robot looks along the path, which runs along y
    ahead = ob.path_ahead(path, (0.0, 0.0, math.pi / 2))
    assert ahead[15] == pytest.approx([1.5, 0.0], abs=1e-9)


def test_path_of_one_point_and_of_none():
    assert ob.path_ahead(np.array([[1.0, 0.0]]), (0.0, 0.0, 0.0))[-1] == pytest.approx([1.0, 0.0])
    with pytest.raises(ValueError):
        ob.path_ahead(np.empty((0, 2)), (0.0, 0.0, 0.0))


def test_goal_ahead_takes_the_short_way_round():
    goal = ob.goal_ahead((1.0, 1.0, -3.0), (1.0, 0.0, 3.0))
    # Facing 3 rad the goal is back and to the right, and 0.28 rad further left
    assert goal == pytest.approx([math.sin(3.0), math.cos(3.0), 2 * math.pi - 6.0])


# keyword overrides -> observation of a robot in the open, on a straight path to a far goal
def make(scan=None, path=None, goal=(2.0, 0.0, 1.0)):
    straight = np.stack([np.arange(16) * 0.1, np.zeros(16)], axis=1)
    return ob.observe(np.full(36, 3.5) if scan is None else scan,
                      straight if path is None else path, goal)


def test_observation_layout():
    seen = make(goal=(2.0, 0.0, 1.0))
    assert seen.shape == (ob.OBSERVATION_SIZE,)
    assert seen[:36] == pytest.approx(0.2 / 3.5)
    # x of the path points, and their y
    assert seen[36:54:2] == pytest.approx(np.array([0, 1, 2, 3, 4, 6, 8, 10, 15]) / 15)
    assert seen[37:54:2] == pytest.approx(0.0)
    # Far from the goal its direction shows, and its heading does not
    assert seen[54:] == pytest.approx([1.0, 0.0, 0.0, 0.0])


@pytest.mark.parametrize('distance_m, nearness', [
    (0.2, 1.0), (0.4, 0.5), (0.1, 2.0), (0.0, 2.0)])
def test_nearer_obstacles_read_higher(distance_m, nearness):
    assert make(scan=np.full(36, distance_m))[:36] == pytest.approx(nearness)


def test_goal_heading_fades_in_near_the_goal():
    # At 0.15 m, half of the 0.3 m where the heading starts to count
    seen = make(goal=(0.0, 0.15, math.pi / 2))
    assert seen[54:] == pytest.approx([0.0, 0.5, 0.5, 0.0], abs=1e-6)
    assert make(goal=(0.0, 0.0, math.pi / 2))[54:] == pytest.approx([0, 0, 1, 0], abs=1e-6)


def test_mirrored_is_what_the_mirrored_scene_looks_like():
    rng = np.random.default_rng(1)
    ranges = rng.uniform(0.2, 3.0, 360)
    path = np.stack([np.arange(16) * 0.1, rng.uniform(-0.5, 0.5, 16)], axis=1)
    flip = np.array([1.0, -1.0])
    seen = ob.observe(ob.bin_scan(ranges), path, (0.1, 0.05, 0.4))
    other = ob.observe(ob.bin_scan(ranges[::-1]), path * flip, (0.1, -0.05, -0.4))
    assert ob.mirrored(seen) == pytest.approx(other)
    assert ob.mirrored(ob.mirrored(seen)) == pytest.approx(seen)
