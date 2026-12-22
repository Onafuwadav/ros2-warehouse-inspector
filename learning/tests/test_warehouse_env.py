# Tests the training environment: what a drive is, how it ends and what the robot is paid for

import math

from gymnasium.utils.env_checker import check_env
from inspector_learning.observation import MAX_SPEED, OBSERVATION_SIZE
import numpy as np
import pytest
import warehouse_env
from warehouse_env import Drive, WarehouseEnv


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


@pytest.fixture(autouse=True)
def steady_robot(monkeypatch):
    monkeypatch.setattr(warehouse_env, 'HEADING_ERROR_RAD', 0.0)


def test_environment_keeps_to_the_rules_of_gymnasium(env):
    check_env(env, skip_render_check=True)


def test_the_same_seed_gives_the_same_drive(env):
    runs = []
    for seed in (3, 3, 4):
        first, _ = env.reset(seed=seed)
        runs.append(np.concatenate([first] + [row[0] for row in drive_on(env, (1.0, 0.3), 30)]))
    assert np.array_equal(runs[0], runs[1])
    assert not np.array_equal(runs[0], runs[2])


def test_drives_differ_and_some_start_in_a_tight_spot(env):
    errors, delays, tight = set(), set(), 0
    for seed in range(100):
        env.reset(seed=seed)
        at_start, at_goal = env._warehouse.distance_to_boxes([env.drive.start[:2],
                                                              env.drive.goal[:2]])
        assert at_start >= warehouse_env.TIGHT_M[0] and at_goal >= warehouse_env.CLEARANCE_M
        tight += at_start < warehouse_env.CLEARANCE_M
        assert 0.0 <= env.drive.position_error_m <= warehouse_env.POSITION_ERROR_M
        errors.add(env.drive.position_error_m > warehouse_env.POSITION_ERROR_M / 2)
        delays.add(env.drive.delay_steps)
    assert errors == {True, False}
    assert delays == {0, 1, 2}
    assert 10 < tight < 30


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


# Like Nav2, which only looks at the heading once the robot has been at the place
def test_heading_counts_too(env):
    begin(env, (-0.5, 0.0, 0.0), (0.5, 0.0, 1.5))
    rows = drive_on(env, (1.0, 0.0), 37)
    assert not rows[-1][2]
    rows = drive_on(env, (0.0, 0.5))
    assert rows[-1][4]['is_success']
    assert env._pose[2] == pytest.approx(1.5 - warehouse_env.GOAL_RAD, abs=0.1)


def test_drive_ends_after_the_time_limit(env):
    begin(env, (-0.5, 0.0, 0.0), (0.5, 0.0, 0.0))
    rows = drive_on(env, (0.0, 0.0))
    assert rows[-1][3] and not rows[-1][2] and not rows[-1][4]['is_success']
    assert len(rows) == warehouse_env.TIME_LIMIT_S / warehouse_env.STEP_S


def test_touching_a_shelf_ends_the_drive_and_costs(env, monkeypatch):
    # Without the collision monitor, which would stop the robot before that
    monkeypatch.setattr(warehouse_env, 'slow_down', lambda ranges, speed: speed)
    begin(env, (2.4, 0.4, math.pi / 2), (2.4, 2.3, 0.0))
    rows = drive_on(env, (1.0, 0.0))
    assert rows[-1][2] and not rows[-1][4]['is_success']
    assert rows[-1][1] < -warehouse_env.TOUCH_COST
    assert rows[-1][4]['least_room_m'] <= 0.0
    # The last steps before it were dearer than those with room to spare
    assert rows[-2][1] < rows[3][1]


def test_collision_monitor_stops_the_robot_before_a_shelf(env):
    begin(env, (2.4, 0.4, math.pi / 2), (2.4, 2.3, 0.0))
    rows = drive_on(env, (1.0, 0.0))
    assert not rows[-1][2] and rows[-1][3]
    assert rows[-1][4]['least_room_m'] > 0.0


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


def test_position_error_wanders_with_the_given_spread(env):
    begin(env, (0.0, 0.0, 0.0), (5.0, 0.0, 0.0), position_error_m=0.05)
    errors = []
    for _ in range(20_000):
        env._sense()
        errors.append(env._error[:2].copy())
    assert np.std(errors) == pytest.approx(0.05, rel=0.15)
    assert abs(np.mean(errors)) < 0.02
