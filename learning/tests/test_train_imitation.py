# Unit tests for training on demos, on made-up drives whose right answer is known

# Start from root with the workspace sourced:
#   python3 -m pytest learning/tests/test_train_imitation.py

import math

import common
from inspector_learning.observation import goal_ahead, MAX_SPEED, OBSERVATION_SIZE
from inspector_learning.policy import Policy
import numpy as np
import pytest
import torch
import train_imitation as ti


# Demos of a driver that turns towards the path, in proportion to how far it lies to the side
def make_demos(drives, rows_per_drive=100):
    rng = np.random.default_rng(1)
    count = drives * rows_per_drive
    side = rng.uniform(-0.5, 0.5, count)
    along = np.arange(16) * 0.1
    path = np.stack([np.tile(along, (count, 1)), side[:, None] * along / 1.5], axis=2)
    command = np.stack([np.full(count, 0.26), 2.0 * side], axis=1)
    return {
        'stamp': np.arange(count) * 0.1, 'drive': np.repeat(np.arange(drives), rows_per_drive),
        'scan': np.full((count, 36), 3.5), 'path': path,
        'goal': np.tile([3.0, 0.0, 0.0], (count, 1)), 'command': command}


def test_load_demos_numbers_the_drives_through(tmp_path):
    files = [tmp_path / 'a.npz', tmp_path / 'b.npz']
    np.savez(files[0], **make_demos(2, 3))
    np.savez(files[1], **make_demos(3, 1))
    demos = common.load_demos(files)
    assert list(demos['drive']) == [0, 0, 0, 1, 1, 1, 2, 3, 4]
    assert demos['path'].shape == (9, 16, 2)
    with pytest.raises(FileNotFoundError):
        common.load_demos([tmp_path / 'missing.npz'])


@pytest.mark.parametrize('goal, forward, turning', [
    ((0.2, 0.0, 1.0), 0.24, 0.0), ((-0.2, 0.0, 1.0), -0.24, 0.0),
    ((0.0, 0.2, 0.0), 0.048, 1.0), ((-0.1, 0.01, 0.0), None, -2.0 * math.atan(0.1)),
    ((0.04, 0.0, 0.3), 0.0, 0.6), ((0.04, 0.0, -3.0), 0.0, -1.0)])
def test_approach_goes_to_the_point_then_turns_to_the_heading(goal, forward, turning):
    speed, turn = ti.approach(np.array([goal]))[0]
    assert turn == pytest.approx(turning)
    if forward is not None:
        assert speed == pytest.approx(forward)


# Drives a perfect robot by the rule, from all around the goal
def test_approach_ends_on_the_goal():
    rng = np.random.default_rng(1)
    for angle in np.linspace(-math.pi, math.pi, 24):
        x, y = 0.29 * math.cos(angle), 0.29 * math.sin(angle)
        yaw, goal_yaw = rng.uniform(-math.pi, math.pi, 2)
        for _ in range(400):
            seen = goal_ahead((0.0, 0.0, goal_yaw), (x, y, yaw))
            speed, turn = ti.approach(seen[None])[0]
            x += 0.05 * speed * math.cos(yaw)
            y += 0.05 * speed * math.sin(yaw)
            yaw += 0.05 * turn
        assert math.hypot(x, y) < 0.05
        assert abs(math.remainder(goal_yaw - yaw, 2 * math.pi)) < 0.05


def test_nav2_teaches_all_but_the_last_stretch():
    demos = make_demos(1, 2)
    demos['goal'] = np.array([[0.31, 0.0, 1.0], [0.29, 0.0, 1.0]])
    demos['command'] = np.array([[0.1, 0.7], [0.1, 0.7]])
    assert ti.teacher(demos) == pytest.approx(np.array([[0.1, 0.7], [0.26, 0.0]]))


@pytest.mark.parametrize('ahead, command, headway', [
    ((0.2, 0.0), (0.2, 0.0), True), ((0.2, 0.0), (0.02, 0.05), False),
    ((0.2, 0.0), (-0.1, 0.0), False), ((-0.2, 0.0), (-0.1, 0.0), True),
    ((0.0, 0.2), (0.0, 0.6), True), ((0.0, 0.2), (0.0, -0.6), False),
    # Turning to the path does not make up for backing away from it
    ((0.2, 0.05), (-0.1, 0.15), False)])
def test_nav2_is_only_copied_while_it_makes_headway(ahead, command, headway):
    demos = make_demos(1, 1)
    demos['path'][0, ti.AHEAD_POINT] = ahead
    demos['goal'][0] = [2.0, 0.0, 0.0]
    demos['command'][0] = command
    assert ti.makes_headway(demos).tolist() == [headway]
    taught = ti.teacher(demos)[0]
    if headway:
        assert taught == pytest.approx(command)
    else:
        assert taught == pytest.approx(ti.follow(np.array([ahead]))[0])
    # Beside the goal the rule for the last stretch comes first either way
    demos['goal'][0] = [0.1, 0.0, 0.0]
    assert ti.teacher(demos)[0] == pytest.approx(ti.approach(demos['goal'])[0])


@pytest.mark.parametrize('point, forward, turning', [
    ((0.2, 0.0), 0.15, 0.0), ((0.0, 0.2), 0.0, 1.0), ((0.0, -0.2), 0.0, -1.0),
    ((-0.2, 0.0), 0.0, 1.0), ((0.2, 0.0607), 0.0764, 0.5894)])
def test_follow_turns_first_and_then_drives(point, forward, turning):
    assert ti.follow(np.array([point]))[0] == pytest.approx([forward, turning], abs=2e-3)


def test_moved_goals_cover_the_last_stretch_only():
    demos = make_demos(1, 50)
    demos['goal'][:20] = [0.1, 0.0, 0.0]
    demos['scan'][:20] = 1.5
    moved = ti.moved_goals(demos, 1)
    assert len(moved['goal']) == 20 * ti.GOAL_COPIES
    # Only the samples near a goal were used, and their path now leads to the new goal
    assert (moved['scan'] == 1.5).all()
    distance = np.hypot(*moved['goal'][:, :2].T)
    assert distance.max() < 0.3
    assert distance.min() < 0.05
    assert moved['path'][:, -1] == pytest.approx(moved['goal'][:, :2])
    assert moved['path'][:, 0] == pytest.approx(0.0)
    demos['goal'][:] = 3.0
    assert moved['path'].shape[1:] == ti.moved_goals(demos, 1)['path'].shape[1:]


def test_whole_drives_are_held_back():
    drives = np.repeat(np.arange(20), 5)
    test = ti.held_back(drives, 1)
    assert test.sum() == 15
    assert not set(drives[test]) & set(drives[~test])
    assert ti.held_back(np.array([4, 4, 9]), 1).any()
    with pytest.raises(ValueError):
        ti.held_back(np.zeros(5), 1)


def test_mirror_turns_the_other_way():
    observations, commands = ti.training_pairs(make_demos(1, 4))
    both, answers = ti.with_mirror(observations, commands)
    assert both.shape == (8, OBSERVATION_SIZE)
    assert answers[4:] == pytest.approx(commands * [1.0, -1.0])


def test_network_learns_the_driver_and_runs_the_same_on_the_robot(tmp_path):
    observations, commands = ti.training_pairs(make_demos(10))
    test = ti.held_back(make_demos(10)['drive'], 1)
    network = ti.train(observations[~test], commands[~test], 40, 1)
    forward, turning = ti.mean_error(network, observations[test], commands[test])
    # The driver's turns are 0.5 rad/s on average
    assert forward < 0.01
    assert turning < 0.05

    path = tmp_path / 'models' / 'trained.onnx'
    ti.export(network, path)
    with torch.no_grad():
        expected = np.clip(network(torch.from_numpy(observations[:20])).numpy(), -1, 1) * MAX_SPEED
    policy = Policy(path)
    assert np.array([policy.act(o) for o in observations[:20]]) == pytest.approx(
        expected, abs=1e-4)


def test_training_repeats_with_the_seed():
    observations, commands = ti.training_pairs(make_demos(2))
    a, b, c = (ti.train(observations, commands, 1, seed).members[0][0].weight.detach().numpy()
               for seed in (1, 1, 2))
    assert (a == b).all()
    assert (a != c).any()
