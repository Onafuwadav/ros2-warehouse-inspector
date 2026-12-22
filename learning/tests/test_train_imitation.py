# Unit tests for training on demos, on made-up drives whose right answer is known

# Start from root with the workspace sourced:
#   python3 -m pytest learning/tests/test_train_imitation.py

import math

import demo_files
from inspector_learning.observation import goal_ahead, MAX_SPEED, OBSERVATION_SIZE
from inspector_learning.policy import Policy
import numpy as np
import pytest
import torch
import train_imitation as ti
import yaml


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
    demos = demo_files.load_demos(files)
    assert list(demos['drive']) == [0, 0, 0, 1, 1, 1, 2, 3, 4]
    assert demos['path'].shape == (9, 16, 2)
    with pytest.raises(FileNotFoundError):
        demo_files.load_demos([tmp_path / 'missing.npz'])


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
    ((0.2, 0.05), (-0.1, 0.15), False),
    # A point almost behind the robot is as well reached by turning right as left
    ((-0.2, 0.01), (0.0, -0.6), True), ((-0.2, 0.01), (0.0, 0.6), True)])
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


def test_moved_goals_stay_clear_of_shelves():
    demos = make_demos(1, 200)
    demos['goal'][:, :2] = 0.1
    # A wall 0.3 m to the left, in the sectors around 90 degrees
    demos['scan'][:, 8:10] = 0.3
    demos['scan'][:, 0] = 0.27
    goals = ti.moved_goals(demos, 1)['goal']
    assert 0 < len(goals) < 200 * ti.GOAL_COPIES
    # The laser is 0.064 m behind the middle, so the nearest echo ahead is 0.206 m away
    assert np.hypot(goals[:, 0] - 0.205, goals[:, 1] - 0.0235).min() >= 0.219
    assert goals[:, 1].max() < 0.2


def test_rule_for_the_goal_ends_within_what_nav2_accepts():
    config = demo_files.CONFIG_DIR / 'nav2_params.yaml'
    controller = yaml.safe_load(config.read_text())['controller_server']['ros__parameters']
    tolerance = controller['general_goal_checker']['xy_goal_tolerance']
    assert tolerance - 0.01 < ti.AT_GOAL_M < tolerance


# Files with demos in a folder of their own, and what the script is started with
@pytest.fixture
def run_main(tmp_path, monkeypatch):
    monkeypatch.setattr(ti, 'DEMOS_DIR', tmp_path)
    for name, drives in (('demo_01', 2), ('demo_02', 2), ('one_drive', 1)):
        np.savez(tmp_path / f'{name}.npz', **make_demos(drives, 20))

    def run(*arguments):
        monkeypatch.setattr('sys.argv', ['train_imitation.py', *arguments])
        ti.main()
    return run


def test_script_trains_on_several_files(run_main, tmp_path, capsys):
    model = tmp_path / 'new' / 'model.onnx'
    run_main('demo_01', 'demo_02', '--epochs', '1', '--output', str(model))
    assert Policy(model).act(np.zeros(OBSERVATION_SIZE, dtype=np.float32)).shape == (2,)
    assert [file.name for file in model.parent.iterdir()] == ['model.onnx']
    printed = capsys.readouterr().out
    assert '80 samples' in printed
    assert str(tmp_path) not in printed


@pytest.mark.parametrize('arguments, reason', [
    (('demo_01', 'demo_01'), 'only be used once'), (('one_drive',), 'at least two drives'),
    (('demo_01', 'demo_09'), 'no demo file for demo_09'),
    (('demo_01', '--epochs', '0'), 'at least 1'), (('../demo_01',), 'invalid')])
def test_script_refuses_what_it_cannot_train_on(run_main, capsys, arguments, reason):
    with pytest.raises(SystemExit):
        run_main(*arguments)
    assert reason in capsys.readouterr().err


def test_script_refuses_an_output_it_cannot_write(run_main, tmp_path, monkeypatch, capsys):
    # A test cannot take away its own rights when it runs as root, so the last folder only says so
    monkeypatch.setattr(ti.os, 'access', lambda path, mode: path != tmp_path / 'locked')
    for output, reason in ((tmp_path, 'must be a file'),
                           (tmp_path / 'demo_01.npz' / 'model.onnx', 'cannot save to --output'),
                           (tmp_path / ('n' * 300), 'cannot save to --output'),
                           (tmp_path / 'locked' / 'model.onnx', 'that can be written to')):
        with pytest.raises(SystemExit):
            run_main('demo_01', '--output', str(output))
        printed = capsys.readouterr().err
        assert reason in printed
        assert str(tmp_path) not in printed


def test_script_reports_a_model_that_cannot_be_saved(run_main, tmp_path, monkeypatch):
    for error, reason in ((RuntimeError('OpenCV cannot read it'), 'OpenCV cannot read it'),
                          (OSError(28, 'No space left', str(tmp_path)), 'No space left'),
                          (OSError('no reason known'), 'no reason known')):
        def refuse(network, path, error=error):
            raise error
        monkeypatch.setattr(ti, 'export', refuse)
        with pytest.raises(SystemExit) as ended:
            run_main('demo_01', '--epochs', '1', '--output', str(tmp_path / 'model.onnx'))
        assert str(ended.value) == f'the network was not saved: {reason}'


def test_failed_export_keeps_the_old_model(tmp_path, monkeypatch):
    path = tmp_path / 'model.onnx'
    path.write_text('the old one')

    def refuse(file):
        raise RuntimeError('cannot be read')
    monkeypatch.setattr(ti, 'Policy', refuse)
    observations, commands = ti.training_pairs(make_demos(1, 4))
    with pytest.raises(RuntimeError, match='OpenCV cannot read it'):
        ti.export(ti.train(observations, commands, 1, 1), path)
    assert path.read_text() == 'the old one'
    assert list(tmp_path.iterdir()) == [path]


def test_whole_drives_are_held_back():
    drives = np.repeat(np.arange(20), 5)
    test = ti.held_back(drives, 1)
    assert test.sum() == 15
    assert not set(drives[test]) & set(drives[~test])
    few = ti.held_back(np.array([4, 4, 9]), 1)
    assert few.any() and not few.all()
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
