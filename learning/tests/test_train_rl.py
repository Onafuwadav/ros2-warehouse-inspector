# Tests the training by trial and error, with few robots and steps

import math
from multiprocessing.pool import ThreadPool
import signal
import types

from inspector_learning.observation import MAX_SPEED, OBSERVATION_SIZE
from inspector_learning.policy import Policy
import network as net
import numpy as np
import pytest
import torch
import train_rl
from train_rl import KeepBest, Score, SteeringPolicy
import warehouse_env
from warehouse_env import WarehouseEnv


@pytest.fixture
def small(monkeypatch):
    for name, value in (('ROBOTS', 2), ('ROLLOUT_STEPS', 32), ('BATCH', 32), ('EPOCHS', 2),
                        ('CRITIC_STEPS', 64), ('CHECK_STEPS', 128), ('CHECK_DRIVES', 2),
                        ('CHECK_WORKERS', 1)):
        monkeypatch.setattr(train_rl, name, value)


def make_policy() -> SteeringPolicy:
    env = WarehouseEnv()
    return SteeringPolicy(env.observation_space, env.action_space, lambda left: 1e-3,
                          start=train_rl.IMITATION)


def test_training_starts_with_the_network_from_the_file():
    policy = make_policy()
    env = WarehouseEnv()
    robot = Policy(train_rl.IMITATION)
    for seed in range(5):
        observation, _ = env.reset(seed=seed)
        action, _ = policy.predict(observation, deterministic=True)
        assert action * MAX_SPEED == pytest.approx(robot.act(observation), abs=1e-4)


# Everything that learns has to be known to the optimizer, or it would silently stay as it is
def test_optimizer_has_the_layers_that_are_used():
    policy = make_policy()
    known = {id(p) for group in policy.optimizer.param_groups for p in group['params']}
    used = [*policy.action_net.parameters(), *policy.value_net.parameters(), policy.log_std]
    assert {id(p) for p in used} == known


def test_only_the_critic_learns_at_first():
    policy = make_policy()
    observations = torch.zeros(4, OBSERVATION_SIZE)
    for learns in (False, True):
        policy.let_network_learn(learns)
        policy.optimizer.zero_grad()
        values, log_prob, _ = policy.evaluate_actions(observations, torch.ones(4, 2))
        (values.sum() + log_prob.sum()).backward()
        assert all(p.grad is not None for p in policy.value_net.parameters())
        assert all((p.grad is not None) == learns for p in policy.action_net.parameters())
        assert (policy.log_std.grad is not None) == learns


# Stand-in for a network that always gives the same command
class Always(torch.nn.Module):

    def __init__(self, *action):
        super().__init__()
        self.action = action

    def forward(self, observations):
        return torch.tensor([self.action] * len(observations))


def test_drives_are_scored(monkeypatch):
    monkeypatch.setattr(train_rl, 'CHECK_DRIVES', 5)
    with ThreadPool(2) as workers:
        score = train_rl.check(workers, Always(0.0, 0.0), 1, position_error_m=0.0, crossings=True)
        assert (score.arrived, score.failed) == (0.0, 1.0)
        assert math.isnan(score.time_s)
        # A robot that stands still pays for the time until that counts as stuck, and for failing
        steps = warehouse_env.STUCK_S / warehouse_env.STEP_S
        assert score.reward == pytest.approx(
            -warehouse_env.TIME_COST * steps - warehouse_env.FAILURE_COST, abs=0.1)
        good = train_rl.check(workers, net.load(train_rl.IMITATION), 1, position_error_m=0.0,
                              crossings=True)
    assert good.arrived == 1.0
    assert 15.0 < good.time_s < 60.0
    assert good.reward > score.reward


def test_the_best_network_is_kept(monkeypatch, tmp_path):
    # Reward and share of drives that fail, where the fourth is fast but fails more often
    scores = iter([(1.0, 0.02), (0.5, 0.0), (2.0, 0.02), (3.0, 0.03)])
    saved = []

    def score(*_):
        reward, failed = next(scores)
        return Score(0.9, failed, 20.0, 0.1, reward)
    monkeypatch.setattr(train_rl, 'check', score)
    monkeypatch.setattr(train_rl, 'save', lambda network, path: saved.append((network, path)))
    keeper = KeepBest(None, tmp_path / 'model.onnx')
    keeper.model = types.SimpleNamespace(policy=types.SimpleNamespace())
    for step, name in enumerate(('first', 'second', 'third', 'fourth')):
        keeper.model.policy.action_net = name
        keeper.num_timesteps = step
        keeper.check()
    assert saved == [('first', tmp_path / 'model.onnx'), ('third', tmp_path / 'model.onnx')]


def test_network_is_let_go_and_checked_in_time(monkeypatch):
    monkeypatch.setattr(train_rl, 'CRITIC_STEPS', 100)
    monkeypatch.setattr(train_rl, 'CHECK_STEPS', 150)
    learns, checks = [], []
    keeper = KeepBest(None, None)
    keeper.model = types.SimpleNamespace(
        policy=types.SimpleNamespace(let_network_learn=learns.append))
    keeper.check = lambda: checks.append(keeper.num_timesteps)
    for step in range(0, 500, 50):
        keeper.num_timesteps = step
        keeper._on_rollout_start()
    keeper._on_training_end()
    assert learns == [False, False] + [True] * 8
    assert checks == [0, 150, 300, 450, 450]


def test_learning_rate_falls_to_zero():
    assert train_rl.learning_rate(1.0) == train_rl.LEARNING_RATE
    assert train_rl.learning_rate(0.0) == train_rl.learning_rate(-0.01) == 0.0


def test_large_costs_are_learned_from_in_full(small, monkeypatch, tmp_path):
    rewards = []

    # Stand-in for PPO that only looks at how a failure with a large cost would reach it
    class LookOnly:

        def __init__(self, policy, robots, **settings):
            rewards.append(robots.normalize_reward(np.array([-1000.0])))

        def learn(self, steps, callback):
            pass
    monkeypatch.setattr(train_rl, 'PPO', LookOnly)
    train_rl.train(train_rl.IMITATION, 256, 1, tmp_path / 'model.onnx', None)
    assert rewards[0] == pytest.approx(-1000.0, rel=1e-3)


def test_script_trains_on_and_compares(small, monkeypatch, tmp_path, capfd):
    checks = []

    # Every network is better than the one before, so that the last one is saved
    def score(workers, network, first_seed, **settings):
        checks.append((network.members[0][0].weight.detach().clone(), first_seed, settings))
        return Score(1.0, 0.0, 20.0, 0.1, len(checks))
    monkeypatch.setattr(train_rl, 'check', score)
    output = tmp_path / 'new' / 'model.onnx'
    monkeypatch.setattr('sys.argv', ['train_rl.py', '--steps', '256', '--output', str(output)])
    train_rl.main()
    before, after = (net.load(path) for path in (train_rl.IMITATION, output))
    # How the network levels its numbers is no part of what it learns
    assert torch.equal(before.mean, after.mean)
    old, new = (network.members[0][0].weight for network in (before, after))
    assert not torch.allclose(old, new, atol=1e-6)

    final = checks[-2 * len(train_rl.FINAL_ERRORS_M):]
    assert [settings['position_error_m'] for _, _, settings in final] == [0.02, 0.02, 0.05, 0.05]
    for weights, first_seed, _ in checks[:-len(final)]:
        # No drive may have a part in the choice and in the comparison at the end
        assert first_seed + train_rl.CHECK_DRIVES <= train_rl.FINAL_SEED
    for (weights, first_seed, _), expected in zip(final, (old, new, old, new), strict=True):
        assert first_seed == train_rl.FINAL_SEED
        assert torch.allclose(weights, expected, atol=1e-6)
    printed = capfd.readouterr().out
    assert printed.count('before: ') == printed.count('after: ') == len(train_rl.FINAL_ERRORS_M)
    assert 'wrote model.onnx' in printed
    assert str(tmp_path) not in printed


@pytest.mark.parametrize('arguments, reason', [
    (('--steps', '1000'), 'must be more than'), (('--start', 'missing.onnx'), 'cannot read'),
    (('--output', '.'), 'must be a file')])
def test_script_refuses_what_it_cannot_use(monkeypatch, capsys, arguments, reason):
    monkeypatch.setattr(train_rl, 'train', None)
    monkeypatch.setattr('sys.argv', ['train_rl.py', *arguments])
    with pytest.raises(SystemExit):
        train_rl.main()
    assert reason in capsys.readouterr().err


# Ended halfway by Ctrl+C, a helper process could block the end of the script
def test_helpers_leave_ctrl_c_to_the_script():
    before = signal.getsignal(signal.SIGINT)
    try:
        train_rl.make_robot()
        assert signal.getsignal(signal.SIGINT) == signal.SIG_IGN
    finally:
        signal.signal(signal.SIGINT, before)
