# Tests the training environment: what a drive is, how it ends and what the robot is paid for

import math

from demo_files import CONFIG_DIR
from gymnasium.utils.env_checker import check_env
from inspector_learning.observation import (
    bin_scan, goal_ahead, MAX_SPEED, OBSERVATION_SIZE, observe, path_ahead)
import numpy as np
import pytest
import warehouse_env
from warehouse_env import Drive, WarehouseEnv
import warehouse_sim
import yaml


# environment, start and goal -> the same with that drive under way, without errors or delay
def begin(env, start, goal, position_error_m=0.0, delay_steps=0):
    env._draw_drive = lambda: Drive(
        np.array(start, dtype=float), np.array(goal, dtype=float), position_error_m, delay_steps)
    env.reset(seed=1)
    return env


# environment and action -> what the steps gave until the drive was over, or after so many steps
def drive_on(env, action, steps=1000):
    rows = []
    for _ in range(steps):
        rows.append(env.step(np.array(action)))
        if rows[-1][2] or rows[-1][3]:
            break
    return rows


@pytest.fixture
def env():
    return WarehouseEnv()


# Without the errors in the heading and the laser that every drive has
@pytest.fixture(autouse=True)
def exact_robot(monkeypatch):
    monkeypatch.setattr(warehouse_env, 'HEADING_ERROR_RAD', 0.0)
    monkeypatch.setattr(warehouse_env, 'LASER_NOISE_M', 0.0)


def test_environment_keeps_to_the_rules_of_gymnasium(env):
    check_env(env, skip_render_check=True)


def test_the_same_seed_gives_the_same_drive(env):
    runs = []
    for seed in (3, 3, 4):
        first, _ = env.reset(seed=seed)
        runs.append(np.concatenate([first] + [row[0] for row in drive_on(env, (1.0, 0.3), 30)]))
    assert np.array_equal(runs[0], runs[1])
    assert not np.array_equal(runs[0], runs[2])


def test_drives_differ_and_some_start_in_hard_places(env):
    errors, delays, tight, near = set(), set(), 0, 0
    drawn, rerouted = [], []
    draw = env._draw_rerouted

    def record():
        drawn.append(draw())
        return drawn[-1]
    env._draw_rerouted = record
    for seed in range(200):
        drawn.clear()
        env.reset(seed=seed)
        at_start, at_goal = env._warehouse.distance_to_boxes([env.drive.start[:2],
                                                              env.drive.goal[:2]])
        assert at_start >= warehouse_env.TIGHT_M[0] and at_goal >= warehouse_env.CLEARANCE_M
        if drawn and np.array_equal(drawn[-1], env.drive.start):
            rerouted.append(env.drive.start)
            assert at_start <= warehouse_env.REROUTED_M[1]
        else:
            tight += at_start < warehouse_env.CLEARANCE_M
        near += np.abs(env.drive.start[:2] - env.drive.goal[:2]).max() <= warehouse_env.NEAR_M
        assert 0.0 <= env.drive.position_error_m <= warehouse_env.POSITION_ERROR_M
        errors.add(env.drive.position_error_m > warehouse_env.POSITION_ERROR_M / 2)
        delays.add(env.drive.delay_steps)
    assert errors == {True, False}
    assert delays == set(range(warehouse_env.MAX_DELAY_STEPS + 1))
    assert 15 < tight < 45
    assert 10 < near < 35
    assert 25 < len(rerouted) < 55
    # Some of these stand in a gap of a row, which reaches from 1.5 m to 10.5 m in x
    assert any(1.5 < x < 10.5 and 0.9 < abs(y) < 1.5 for x, y, _ in rerouted)


def test_crossings_go_to_the_other_side_of_the_shelves():
    env = WarehouseEnv(position_error_m=0.03, crossings=True)
    for seed in range(20):
        env.reset(seed=seed)
        # The shelves stand between 0.9 m and 1.5 m from the middle of the room
        sides = sorted(abs(place[1]) for place in (env.drive.start, env.drive.goal))
        assert sides[0] < 0.9 and sides[1] > 1.5
        assert env.drive.position_error_m == 0.03


def test_drive_to_the_goal_is_a_success(env):
    begin(env, (-0.5, 0.0, 0.0), (0.5, 0.0, 0.0))
    rows = drive_on(env, (1.0, 0.0))
    observation, reward, terminated, truncated, info = rows[-1]
    assert terminated and not truncated and info['is_success']
    # 95 cm at 0.26 m/s, and one step more to get up to speed
    assert info['time_s'] == pytest.approx(3.8, abs=0.15)
    assert observation.shape == (OBSERVATION_SIZE,)
    # Paid for the metre, and for the goal, less the time
    total = sum(row[1] for row in rows)
    expected = (warehouse_env.PROGRESS_REWARD * 0.95 + warehouse_env.GOAL_REWARD
                - len(rows) * warehouse_env.TIME_COST)
    assert total == pytest.approx(expected, abs=0.1)


# Rolls 8 cm past the goal while it turns, which Nav2 forgives only until the next path
@pytest.mark.parametrize('new_path, reached', [(False, True), (True, False)])
def test_place_is_remembered_until_the_next_path(env, new_path, reached):
    begin(env, (0.0, 0.0, 1.0), (0.0, 0.0, 0.0))
    env.step(np.zeros(2))
    env._pose = np.array([0.0, 0.08, 0.1])
    env._steps = 9 if new_path else 1
    assert env.step(np.zeros(2))[4]['is_success'] == reached


def test_heading_counts_too(env):
    begin(env, (-0.5, 0.0, 0.0), (0.5, 0.0, 1.5))
    rows = drive_on(env, (1.0, 0.0), 37)
    assert not rows[-1][2]
    rows = drive_on(env, (0.0, 0.5))
    assert rows[-1][4]['is_success']
    assert env._pose[2] == pytest.approx(1.5 - warehouse_env.GOAL_RAD, abs=0.1)


def test_goal_counts_as_reached_when_nav2_says_so():
    settings = yaml.safe_load((CONFIG_DIR / 'nav2_params.yaml').read_text())
    checker = settings['controller_server']['ros__parameters']['general_goal_checker']
    assert checker['stateful']
    assert checker['xy_goal_tolerance'] == warehouse_env.GOAL_M
    assert checker['yaw_goal_tolerance'] == warehouse_env.GOAL_RAD


# What the robot is paid for goes by where it is, and what it sees by where it believes it is
def test_position_error_misleads_the_robot_only(env):
    begin(env, (2.4, 0.5, 0.0), (5.0, 0.0, 0.0))
    error = np.array([0.08, -0.06, 0.1])
    env._error = error
    # So that the next step brings a new path
    env._steps = warehouse_env.PLAN_STEPS - 1
    before = env._warehouse.to_go((2.4, 0.5), (5.0, 0.0))
    observation, reward, _, _, info = env.step(np.zeros(2))
    believed = np.array([2.4, 0.5, 0.0]) + error
    assert env._path == pytest.approx(env._warehouse.plan(believed[:2], (5.0, 0.0)))
    sectors = bin_scan(env._warehouse.scan((2.4, 0.5, 0.0)))
    ahead = path_ahead(env._path, believed)
    goal = goal_ahead((5.0, 0.0, 0.0), believed)
    assert observation == pytest.approx(observe(sectors, ahead, goal))
    # The shelf begins 0.9 m from the middle of the room, and the robot stood still
    assert info['least_room_m'] == pytest.approx(0.4 - warehouse_env.ROBOT_RADIUS_M)
    assert env._to_go == before
    assert reward == pytest.approx(-warehouse_env.TIME_COST)


@pytest.mark.parametrize('room_m, share', [(0.13, 0.0), (0.09, 0.0625), (0.06, 0.25)])
def test_being_close_to_a_shelf_costs(env, room_m, share):
    begin(env, (2.4, 0.9 - warehouse_env.ROBOT_RADIUS_M - room_m, 0.0), (5.0, 0.0, 0.0))
    reward = env.step(np.zeros(2))[1]
    assert reward == pytest.approx(-warehouse_env.TIME_COST - warehouse_env.ROOM_COST * share)


def test_drive_ends_after_the_time_limit(env):
    begin(env, (-0.5, 0.0, 0.0), (0.5, 0.0, 0.0))
    # Turning on the spot
    rows = drive_on(env, (0.0, 1.0))
    assert rows[-1][3] and not rows[-1][2] and not rows[-1][4]['is_success']
    assert len(rows) == warehouse_env.TIME_LIMIT_S / warehouse_env.STEP_S


# Without the rule that keeps the robot clear of everything
@pytest.fixture
def reckless(monkeypatch):
    monkeypatch.setattr(warehouse_env, 'keep_clear', lambda points, wanted, last, accel: wanted)


def test_touching_a_shelf_ends_the_drive_and_costs(env, monkeypatch, reckless):
    # The collision monitor would stop the robot before that
    monkeypatch.setattr(warehouse_env, 'slow_down', lambda ranges, speed, moved: speed)
    begin(env, (2.4, 0.4, math.pi / 2), (2.4, 2.3, 0.0))
    rows = drive_on(env, (1.0, 0.0))
    assert rows[-1][2] and not rows[-1][4]['is_success']
    assert rows[-1][1] < -warehouse_env.FAILURE_COST
    assert rows[-1][4]['least_room_m'] <= 0.0
    # The last steps before it were dearer than those with room to spare
    assert rows[-2][1] < rows[3][1]


def test_collision_monitor_stops_the_robot_before_a_shelf(env, reckless):
    begin(env, (2.4, 0.4, math.pi / 2), (2.4, 2.3, 0.0))
    rows = drive_on(env, (1.0, 0.0))
    assert rows[-1][4]['least_room_m'] > 0.0
    # It never gets away from there, so the drive has failed
    assert rows[-1][2] and not rows[-1][3] and not rows[-1][4]['is_success']
    assert rows[-1][1] < -warehouse_env.FAILURE_COST
    assert len(rows) * warehouse_env.STEP_S < 10.0


# The robot stands at an angle in the map, but what counts is how it moved by its own axes
def test_collision_monitor_knows_the_motion_since_the_scan(env, monkeypatch):
    seen = []

    def record(ranges, speed, moved):
        seen.append(moved)
        return np.array([0.2, 1.0])
    monkeypatch.setattr(warehouse_env, 'slow_down', record)
    begin(env, (0.0, 0.0, 2.0), (5.0, 0.0, 0.0))
    drive_on(env, (1.0, 1.0), 4)
    # A new scan comes after every other step
    step = (0.02 * math.cos(0.05), 0.02 * math.sin(0.05), 0.1)
    assert np.array(seen) == pytest.approx(np.array([(0.0, 0.0, 0.0), step] * 2))


@pytest.mark.parametrize('action', [(0.0, 0.0), (0.0, 0.01)])
def test_robot_that_stands_still_is_stuck(env, action):
    begin(env, (0.0, 0.0, 0.0), (5.0, 0.0, 0.0))
    steps = round(warehouse_env.STUCK_S / warehouse_env.STEP_S)
    drive_on(env, action, steps - 1)
    # A short move, and the count starts over
    drive_on(env, (1.0, 0.0), 2)
    rows = drive_on(env, action)
    assert rows[-1][2] and not rows[-1][4]['is_success']
    assert rows[-1][1] < -warehouse_env.FAILURE_COST
    assert steps <= len(rows) <= steps + 1


# Straight at a shelf, whatever the network wants, the collision monitor never gets to block it
@pytest.mark.parametrize('delay_steps', [0, warehouse_env.MAX_DELAY_STEPS])
@pytest.mark.parametrize('turning', [0.0, 0.4, -0.4])
def test_robot_keeps_clear_of_a_shelf(env, monkeypatch, delay_steps, turning):
    blocked = []

    def watch(ranges, speed, moved):
        slowed = warehouse_sim.slow_down(ranges, speed, moved)
        blocked.append(speed.any() and not slowed.any())
        return slowed
    monkeypatch.setattr(warehouse_env, 'slow_down', watch)
    begin(env, (2.4, 0.4, math.pi / 2), (2.4, 2.3, 0.0), delay_steps=delay_steps)
    rows = drive_on(env, (1.0, turning), 300)
    assert len(blocked) == len(rows) and not any(blocked)
    # It did come near the shelf
    assert 0.0 < rows[-1][4]['least_room_m'] < 0.15


def test_rule_gets_the_points_as_seen_now_and_the_last_command(env, monkeypatch):
    seen = []

    def record(points, wanted, last, max_accel):
        seen.append((points, wanted, last, max_accel))
        return wanted
    monkeypatch.setattr(warehouse_env, 'keep_clear', record)
    begin(env, (0.0, 0.0, 2.0), (5.0, 0.0, 0.0))
    ranges, poses = env._ranges, []
    for _ in range(2):
        poses.append(env._pose.copy())
        env.step(np.array([1.0, 0.5]))
    # Both steps use the scan from the start, whose points stay where they are in the map
    angles = 2.0 + warehouse_sim.BEAMS
    laser = warehouse_sim.LASER_AHEAD_M * np.exp(2.0j)
    in_map = laser + ranges * np.exp(1j * angles)
    for (points, wanted, _, max_accel), (x, y, yaw) in zip(seen, poses, strict=True):
        found = complex(x, y) + (points[:, 0] + 1j * points[:, 1]) * np.exp(1j * yaw)
        assert np.abs(found - in_map).max() < 1e-9
        assert wanted == pytest.approx(MAX_SPEED * (1.0, 0.5))
        assert np.array_equal(max_accel, env._max_accel)
    assert poses[1][2] > poses[0][2]
    # 2.5 m/s2 and 3.2 rad/s2 for a tenth of a second
    assert [list(last) for _, _, last, _ in seen] == [[0.0, 0.0], pytest.approx([0.25, 0.32])]


# Steers along a line beside the middle of the gap, as with an error in its own position
@pytest.mark.parametrize('delay_steps', [2, warehouse_env.MAX_DELAY_STEPS])
@pytest.mark.parametrize('beside_m', [-0.09, 0.0, 0.09])
def test_robot_gets_through_a_gap(env, monkeypatch, delay_steps, beside_m):
    monkeypatch.setattr(warehouse_env, 'LASER_NOISE_M', 0.01)
    # The gap between two shelves is 0.6 m wide, from y = 0.9 to 1.5
    begin(env, (3.6, 0.4, math.pi / 2), (3.6, 3.0, 0.0), delay_steps=delay_steps)
    for _ in range(150):
        x, y, yaw = env._pose
        if y > 1.9:
            break
        aim = math.atan2(0.4, 3.6 + beside_m - x)
        assert not env.step(np.array([1.0, 1.5 * (aim - yaw) / MAX_SPEED[1]]))[2]
    assert env._pose[1] > 1.9


def test_speed_is_limited_like_on_the_robot(env):
    begin(env, (0.0, 0.0, 0.0), (5.0, 0.0, 0.0))
    env.step(np.array([5.0, 5.0]))
    # 2.5 m/s2 and 3.2 rad/s2 for a tenth of a second
    assert env._speed == pytest.approx([0.25, 0.32])
    drive_on(env, (5.0, 5.0), 10)
    assert env._speed == pytest.approx(MAX_SPEED)


def test_commands_reach_the_wheels_late(env):
    begin(env, (0.0, 0.0, 0.0), (5.0, 0.0, 0.0), delay_steps=2)
    for moved in (False, False, True):
        env.step(np.array([1.0, 0.0]))
        assert (env._pose[0] > 0.0) == moved


def test_position_error_changes_only_on_the_way(env, monkeypatch):
    monkeypatch.setattr(warehouse_env, 'HEADING_ERROR_RAD', 0.02)
    begin(env, (0.0, 0.0, 0.0), (5.0, 0.0, 0.0), position_error_m=0.05)
    first = env._error.copy()
    assert first.all()
    drive_on(env, (0.0, 0.0), 20)
    assert np.array_equal(env._error, first)
    assert env._believed == pytest.approx(first)
    errors = []
    for _ in range(20_000):
        env._move(MAX_SPEED)
        errors.append(env._error.copy())
    assert np.std(errors, axis=0) == pytest.approx([0.05, 0.05, 0.02], rel=0.15)
    assert np.abs(np.mean(errors, axis=0)).max() < 0.02
    # From one step to the next it hardly changes
    assert np.abs(np.diff(errors, axis=0)).mean() < 0.01


def test_every_drive_starts_with_another_position_error(env):
    errors = []
    for seed in range(300):
        begin(env, (0.0, 0.0, 0.0), (5.0, 0.0, 0.0), position_error_m=0.05)
        env.reset(seed=seed)
        errors.append(env._error[:2])
    assert np.std(errors) == pytest.approx(0.05, rel=0.15)


def test_path_is_planned_anew_every_second(env):
    begin(env, (0.0, 0.0, 0.0), (5.0, 0.0, 0.0))
    first = env._path
    drive_on(env, (1.0, 0.0), 9)
    assert env._path is first
    env.step(np.array([1.0, 0.0]))
    assert math.dist(env._path[0], env._pose[:2]) < 0.05


def test_scans_are_noisy_and_come_every_other_step(env, monkeypatch):
    monkeypatch.setattr(warehouse_env, 'LASER_NOISE_M', 0.01)
    begin(env, (0.0, 0.0, 0.0), (5.0, 0.0, 0.0))
    noise = env._ranges - env._warehouse.scan(env._pose)
    assert np.std(noise) == pytest.approx(0.01, rel=0.2)
    first = env._ranges
    env.step(np.zeros(2))
    assert env._ranges is first
    env.step(np.zeros(2))
    assert env._ranges is not first


def test_changing_the_turning_speed_costs(env):
    rewards = []
    for turning in (0.0, 0.1):
        begin(env, (0.0, 0.0, 0.0), (5.0, 0.0, 0.0), delay_steps=1)
        rewards.append(env.step(np.array([0.0, turning]))[1])
        # The same turning speed again is free
        assert env.step(np.array([0.0, turning]))[1] == pytest.approx(-warehouse_env.TIME_COST)
    assert rewards[0] - rewards[1] == pytest.approx(warehouse_env.TURN_CHANGE_COST * 0.05)
