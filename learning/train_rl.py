# Trains the steering network further by trial and error (PPO), in a flat copy of the warehouse

# Starts from the network that copies Nav2, writes learning/models/reinforcement.onnx or --output
# Install learning/requirements.txt first, and build and source the workspace

# Usage from the repo root:
#   python3 learning/train_rl.py --seed 1

import argparse
import math
import multiprocessing
import pathlib
import signal
from typing import NamedTuple

from demo_files import MODELS_DIR, REPO_ROOT
from inspector_learning.observation import OBSERVATION_SIZE
from network import check_output, load, Network, save
import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.policies import ActorCriticPolicy
from stable_baselines3.common.vec_env import SubprocVecEnv, VecNormalize
import torch
from torch import nn
from warehouse_env import WarehouseEnv

IMITATION = REPO_ROOT / 'ros2_ws' / 'src' / 'inspector_learning' / 'models' / 'imitation.onnx'
# Simulated robots that drive at the same time, each in a process of its own
ROBOTS = 16
# Steps of every robot between two updates of the network
ROLLOUT_STEPS = 512
BATCH = 1024
EPOCHS = 6
LEARNING_RATE = 2e-4
# An update stops early once the network has moved 1.5 times this far from the last one (KL)
LARGEST_UPDATE = 0.01
# How much a reward one step later counts, which looks about 10 s ahead
DISCOUNT = 0.99
# Spread of the speeds that are tried around the network's answer, as a share of MAX_SPEED
TRIED_SPREAD = 0.15
CRITIC_HIDDEN = 256
# At first only the critic learns, because one that knows nothing yet would ruin the network
CRITIC_STEPS = 150_000
# Every so many steps the network drives without trying things, and the best one is kept
CHECK_STEPS = 200_000
CHECK_DRIVES = 400
CHECK_WORKERS = 4
# Seeds of these drives, and of those that nothing is chosen by
CHECK_SEED = 1_000_000
FINAL_SEED = 2_000_000
# Spread of the error in the robot's own position in the drives at the end (m)
FINAL_ERRORS_M = (0.02, 0.05)


# How a network did over many drives, with the time and room as means
class Score(NamedTuple):
    arrived: float
    failed: float
    time_s: float
    least_room_m: float
    reward: float

    def __str__(self) -> str:
        return (f'{self.arrived:.1%} arrived, {self.failed:.1%} touched something or got stuck, '
                f'{self.time_s:.1f} s, {100 * self.least_room_m:.1f} cm of room, '
                f'reward {self.reward:.2f}')


# Ctrl+C reaches every process, and helpers that it ends halfway would block the end of the script
def ignore_ctrl_c():
    signal.signal(signal.SIGINT, signal.SIG_IGN)


def make_robot() -> WarehouseEnv:
    ignore_ctrl_c()
    return WarehouseEnv()


# share of the training that is left -> learning rate, which falls to zero
# The last block of steps may run over the end, where that share is negative
def learning_rate(left: float) -> float:
    return LEARNING_RATE * max(left, 0.0)


# network, seed of each drive and settings of the environment -> rows for Score, one per drive
def drive(network: Network, seeds: range, settings: dict) -> list:
    torch.set_num_threads(1)
    env = WarehouseEnv(**settings)
    rows = []
    for seed in seeds:
        observation, _ = env.reset(seed=seed)
        total, over = 0.0, False
        while not over:
            with torch.no_grad():
                action = network(torch.from_numpy(observation[None])).numpy()[0]
            observation, reward, terminated, truncated, info = env.step(action)
            total += reward
            over = terminated or truncated
        arrived = info['is_success']
        rows.append((arrived, terminated and not arrived,
                     info['time_s'] if arrived else math.nan, info['least_room_m'], total))
    return rows


# worker processes, network, first seed and settings of the environment -> Score
def check(workers, network: Network, first_seed: int, **settings) -> Score:
    seeds = range(first_seed, first_seed + CHECK_DRIVES)
    jobs = [(network, seeds[i::CHECK_WORKERS], settings) for i in range(CHECK_WORKERS)]
    rows = np.array(sum(workers.starmap(drive, jobs), []), dtype=float)
    arrived = rows[:, 0] == 1.0
    # No drive that arrived has no time either
    time_s = rows[arrived, 2].mean() if arrived.any() else math.nan
    return Score(rows[:, 0].mean(), rows[:, 1].mean(), time_s, *rows[:, 3:].mean(axis=0))


# Hands the observation on as it is, because the network and the critic have layers of their own
class PassOn(nn.Module):

    latent_dim_pi = latent_dim_vf = OBSERVATION_SIZE

    def forward(self, observations: torch.Tensor) -> tuple:
        return observations, observations

    def forward_actor(self, observations: torch.Tensor) -> torch.Tensor:
        return observations

    def forward_critic(self, observations: torch.Tensor) -> torch.Tensor:
        return observations


# The network from a file as the driver, with a new critic that learns to tell how well it goes
class SteeringPolicy(ActorCriticPolicy):

    def __init__(self, *args, start: pathlib.Path, **kwargs):
        self._start = start
        super().__init__(*args, **kwargs)

    def _build_mlp_extractor(self):
        self.mlp_extractor = PassOn()

    def _build(self, lr_schedule):
        super()._build(lr_schedule)
        self.action_net = load(self._start)
        self.value_net = nn.Sequential(
            nn.Linear(OBSERVATION_SIZE, CRITIC_HIDDEN), nn.Tanh(),
            nn.Linear(CRITIC_HIDDEN, CRITIC_HIDDEN), nn.Tanh(),
            nn.Linear(CRITIC_HIDDEN, 1))
        # The one made before belongs to the layers that were just replaced
        self.optimizer = self.optimizer_class(
            self.parameters(), lr=lr_schedule(1), **self.optimizer_kwargs)

    # False holds the network and the spread of its speeds as they are, and only the critic learns
    def let_network_learn(self, learns: bool):
        self.action_net.requires_grad_(learns)
        self.log_std.requires_grad_(learns)


# Lets the network go once the critic knows enough, and saves the best network so far
# One that touches things or gets stuck more often than the network at the start is never the best
class KeepBest(BaseCallback):

    def __init__(self, workers, output: pathlib.Path):
        super().__init__()
        self._workers = workers
        self._output = output
        self._best = -math.inf
        self._most_failed = 1.0
        self._next_check = 0

    def _on_step(self) -> bool:
        return True

    def _on_rollout_start(self):
        self.model.policy.let_network_learn(self.num_timesteps >= CRITIC_STEPS)
        if self.num_timesteps >= self._next_check:
            self._next_check += CHECK_STEPS
            self.check()

    def _on_training_end(self):
        self.check()

    def check(self):
        network = self.model.policy.action_net
        score = check(self._workers, network, CHECK_SEED)
        if self.num_timesteps == 0:
            self._most_failed = score.failed
        better = score.reward > self._best and score.failed <= self._most_failed
        print(f"step {self.num_timesteps}: {score}{', best so far' if better else ''}", flush=True)
        if better:
            self._best = score.reward
            save(network, self._output)


# Network file to start from, steps in all, seed, file for the best network, and worker processes
def train(start: pathlib.Path, steps: int, seed: int, output: pathlib.Path, workers):
    # Without the usual limit, which would hide how dear a failure is
    robots = VecNormalize(SubprocVecEnv([make_robot] * ROBOTS), norm_obs=False,
                          clip_reward=math.inf, gamma=DISCOUNT)
    try:
        model = PPO(
            SteeringPolicy, robots, learning_rate=learning_rate,
            n_steps=ROLLOUT_STEPS, batch_size=BATCH, n_epochs=EPOCHS, gamma=DISCOUNT,
            target_kl=LARGEST_UPDATE, seed=seed, device='cpu',
            policy_kwargs={'start': start, 'log_std_init': math.log(TRIED_SPREAD)})
        model.learn(steps, callback=KeepBest(workers, output))
    finally:
        robots.close()


def main():
    parser = argparse.ArgumentParser(description='Train the steering network by trial and error')
    parser.add_argument('--start', type=pathlib.Path, default=IMITATION,
                        help='ONNX file of train_imitation.py to go on from')
    parser.add_argument('--steps', type=int, default=3_000_000)
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--output', type=pathlib.Path, default=MODELS_DIR / 'reinforcement.onnx')
    args = parser.parse_args()
    if args.steps <= CRITIC_STEPS:
        parser.error(f'--steps must be more than the {CRITIC_STEPS} for the critic alone')
    try:
        before = load(args.start)
    except ValueError as e:
        parser.error(str(e))
    # Checked now, because the network would be lost if it could not be saved after the training
    check_output(parser, args.output)

    # A new process for each worker, because a copy of this one could hang in PyTorch
    with multiprocessing.get_context('forkserver').Pool(CHECK_WORKERS, ignore_ctrl_c) as workers:
        train(args.start, args.steps, args.seed, args.output, workers)
        print('Drives to the other side of the shelves, with seeds not used to train or choose:')
        for error in FINAL_ERRORS_M:
            for name, network in (('before', before), ('after', load(args.output))):
                score = check(workers, network, FINAL_SEED, position_error_m=error, crossings=True)
                print(f'{100 * error:.0f} cm spread of the position error, {name}: {score}')
    print(f'wrote {args.output.name}')


if __name__ == '__main__':
    main()
