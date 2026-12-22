# Tests the training by trial and error, with few robots and steps

import math
from multiprocessing.pool import ThreadPool

from inspector_learning.observation import MAX_SPEED, OBSERVATION_SIZE
from inspector_learning.policy import Policy
import network as net
import numpy as np
import pytest
import torch
import train_rl
from train_rl import KeepBest, Score, SteeringPolicy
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
        assert score.arrived == score.touched == 0.0
        assert math.isnan(score.time_s)
        # A robot that stands still pays for every step, and next to nothing for room
        assert -13.0 < score.reward < -11.5
        good = train_rl.check(workers, net.load(train_rl.IMITATION), 1, position_error_m=0.0,
                              crossings=True)
    assert good.arrived == 1.0
    assert 15.0 < good.time_s < 60.0
    assert good.reward > score.reward


def test_the_best_network_is_kept(monkeypatch, tmp_path):
    rewards = iter([1.0, 0.5, 2.0])
    saved = []
    monkeypatch.setattr(train_rl, 'check', lambda *_: Score(1.0, 0.0, 20.0, 0.1, next(rewards)))
    monkeypatch.setattr(train_rl, 'save', lambda network, path: saved.append((network, path)))
    keeper = KeepBest(None, tmp_path / 'model.onnx')
    keeper.model = type('Model', (), {'policy': type('Policy', (), {})()})()
    for name in ('first', 'second', 'third'):
        keeper.model.policy.action_net = name
        keeper.check()
    assert saved == [('first', tmp_path / 'model.onnx'), ('third', tmp_path / 'model.onnx')]


def test_script_trains_on_and_compares(small, monkeypatch, tmp_path, capfd):
    # Any network counts as better, so that the last one is saved
    monkeypatch.setattr(train_rl.KeepBest, 'check',
                        lambda self: net.save(self.model.policy.action_net, self._output))
    output = tmp_path / 'new' / 'model.onnx'
    monkeypatch.setattr('sys.argv', ['train_rl.py', '--steps', '256', '--output', str(output)])
    train_rl.main()
    before, after = (net.load(path).state_dict() for path in (train_rl.IMITATION, output))
    assert not np.allclose(before['members.0.4.weight'], after['members.0.4.weight'], atol=1e-6)
    # How the network levels its numbers is no part of what it learns
    assert np.array_equal(before['mean'], after['mean'])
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
