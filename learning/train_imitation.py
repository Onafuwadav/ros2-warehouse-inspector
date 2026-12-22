# Trains the network that copies Nav2's steering, from demo files to an ONNX model

# Reads learning/demos/<run-id>.npz and writes learning/models/imitation.onnx, or --output
# Install learning/requirements.txt first, and build and source the workspace

# Usage from the repo root:
#   python3 learning/train_imitation.py demo_01 dagger_01

import argparse
import os
import pathlib

from demo_files import DEMOS_DIR, load_demos, MODELS_DIR, run_name
from inspector_learning.observation import (
    MAX_SPEED, mirrored, NEAR_GOAL_M, OBSERVATION_SIZE, observe, path_ahead, SCAN_BINS)
from inspector_learning.policy import Policy
import numpy as np
import torch
from torch import nn

HIDDEN = 128
# Networks that are trained side by side, and whose answers are averaged
MEMBERS = 5
# Closer to the goal than this Nav2 often stalls, so approach() is the teacher there (m)
# The same as where the network starts to see the goal's heading, because approach() needs that
LAST_STRETCH_M = NEAR_GOAL_M
# From here on only the heading is left to correct, just inside Nav2's xy_goal_tolerance (m)
AT_GOAL_M = 0.045
# Point of the path the robot should get nearer to or turn to (0.2 m), further ones cut corners
AHEAD_POINT = 2
# Least headway of a command worth copying, within one second (m, rad)
HEADWAY = (0.03, 0.1)
# Speed that follow() teaches, slow enough for a gap 8 cm wider than the robot on each side (m/s)
FOLLOW_SPEED = 0.15
# Made-up goals per sample of the last stretch
GOAL_COPIES = 8
# Radius of the robot, and how far ahead of its middle the laser is (m)
ROBOT_RADIUS_M = 0.22
LASER_AHEAD_M = -0.064
# Share of the drives held back to measure the error on
HELD_BACK = 0.15
BATCH = 512
LEARNING_RATE = 1e-3
WEIGHT_DECAY = 1e-4


# Several small networks that answer with their average, which is steadier than one alone
class Network(nn.Module):

    # mean, spread: of each number in the training observations, so the network sees them level
    def __init__(self, mean: np.ndarray, spread: np.ndarray):
        super().__init__()
        self.register_buffer('mean', torch.tensor(mean, dtype=torch.float32))
        self.register_buffer('scale', torch.tensor(1.0 / spread, dtype=torch.float32))
        self.members = nn.ModuleList(nn.Sequential(
            nn.Linear(OBSERVATION_SIZE, HIDDEN), nn.Tanh(),
            nn.Linear(HIDDEN, HIDDEN), nn.Tanh(),
            nn.Linear(HIDDEN, 2)) for _ in range(MEMBERS))

    # observations (n x OBSERVATION_SIZE) -> list with the answer of every member
    def answers(self, observations: torch.Tensor) -> list:
        level = (observations - self.mean) * self.scale
        return [member(level) for member in self.members]

    # observations (n x OBSERVATION_SIZE) -> forward and turning speed as a share of MAX_SPEED
    def forward(self, observations: torch.Tensor) -> torch.Tensor:
        return sum(self.answers(observations)) / MEMBERS


# places (n x 2) and the scan at each row, as the robot sees them -> True where the robot fits
def has_room(places: np.ndarray, scans: np.ndarray) -> np.ndarray:
    middle = (np.arange(SCAN_BINS) + 0.5) * 2 * np.pi / SCAN_BINS
    x = scans * np.cos(middle) + LASER_AHEAD_M
    y = scans * np.sin(middle)
    return np.hypot(x - places[:, :1], y - places[:, 1:]).min(axis=1) >= ROBOT_RADIUS_M


# demos -> demos of the last stretch with the goal moved to random places around the robot
# Drives pass the goal in few ways, and the network can get stuck in the ones it never saw
def moved_goals(demos: dict, seed: int) -> dict:
    rng = np.random.default_rng(seed)
    near = np.hypot(*demos['goal'][:, :2].T) < LAST_STRETCH_M
    copies = {
        name: np.repeat(values[near], GOAL_COPIES, axis=0) for name, values in demos.items()}
    count = len(copies['goal'])
    distance = rng.uniform(0.0, LAST_STRETCH_M, count)
    direction, heading = rng.uniform(-np.pi, np.pi, (2, count))
    x, y = distance * np.cos(direction), distance * np.sin(direction)
    copies['goal'] = np.stack([x, y, heading], axis=1)
    # A goal inside a shelf would teach the robot to drive into it
    room = has_room(copies['goal'][:, :2], copies['scan'])
    copies = {name: values[room] for name, values in copies.items()}
    copies['path'] = np.array([
        path_ahead(np.linspace((0.0, 0.0), goal, 5), (0.0, 0.0, 0.0))
        for goal in copies['goal'][:, :2]]).reshape(len(copies['goal']), *demos['path'].shape[1:])
    return copies


# demos from load_demos -> observations, and the speeds to learn as a share of MAX_SPEED
def training_pairs(demos: dict) -> tuple:
    rows = zip(demos['scan'], demos['path'], demos['goal'], strict=True)
    observations = np.array([observe(*row) for row in rows])
    return observations, (teacher(demos) / MAX_SPEED).astype(np.float32)


# goals seen by the robot (n x 3) -> speeds that drive onto the goal, then turn to its heading
def approach(goals: np.ndarray) -> np.ndarray:
    x, y, heading = goals.T
    distance = np.hypot(x, y)
    # A goal behind the robot is reached backwards
    direction = np.where(x < 0.0, -1.0, 1.0)
    bearing = np.arctan2(direction * y, np.abs(x))
    # Slower while the goal is off to the side, but never standing still short of it
    forward = direction * (distance + 0.04) * np.maximum(0.2, 1.0 - np.abs(bearing) / 0.6)
    arrived = distance < AT_GOAL_M
    return np.stack([
        np.where(arrived, 0.0, np.clip(forward, -MAX_SPEED[0], MAX_SPEED[0])),
        np.clip(2.0 * np.where(arrived, heading, bearing), -1.0, 1.0)], axis=1)


# path points seen by the robot (n x 2) -> speeds that turn to them, and drive once they are ahead
def follow(points: np.ndarray) -> np.ndarray:
    bearing = np.arctan2(points[:, 1], points[:, 0])
    forward = FOLLOW_SPEED * np.maximum(0.0, 1.0 - np.abs(bearing) / 0.6)
    return np.stack([forward, np.clip(2.0 * bearing, -1.0, 1.0)], axis=1)


# demos -> True where Nav2's command brings the robot along its path
def makes_headway(demos: dict) -> np.ndarray:
    point = demos['path'][:, AHEAD_POINT]
    speed, turn = demos['command'].T
    # Where the command would take the robot in one second
    step = np.stack([speed * np.cos(turn / 2), speed * np.sin(turn / 2)], axis=1)
    nearer = np.hypot(*point.T) - np.hypot(*(point - step).T)
    bearing = np.arctan2(point[:, 1], point[:, 0])
    # The shorter way round, also for a point behind the robot
    left = np.abs(np.remainder(bearing - turn + np.pi, 2 * np.pi) - np.pi)
    turned = np.abs(bearing) - left
    # Turning only counts while the robot is not backing away as well
    return (nearer >= HEADWAY[0]) | ((turned >= HEADWAY[1]) & (nearer > -HEADWAY[0] / 2))


# demos -> the speeds to learn: approach() on the last stretch, follow() where Nav2 is stuck
# Nav2 can hesitate for many seconds before a narrow gap, and copying that ends in a stall
def teacher(demos: dict) -> np.ndarray:
    last_stretch = np.hypot(*demos['goal'][:, :2].T) < LAST_STRETCH_M
    speeds = np.where(makes_headway(demos)[:, None], demos['command'],
                      follow(demos['path'][:, AHEAD_POINT]))
    return np.where(last_stretch[:, None], approach(demos['goal']), speeds)


# drive number of each row -> True for the rows of the drives held back, whole drives only
# Raises ValueError with fewer than two drives, because one of each kind is needed
def held_back(drives: np.ndarray, seed: int) -> np.ndarray:
    numbers = np.unique(drives)
    if len(numbers) < 2:
        raise ValueError('need at least two drives to train on')
    count = max(1, round(HELD_BACK * len(numbers)))
    return np.isin(drives, np.random.default_rng(seed).permutation(numbers)[:count])


# observations and commands -> both with their mirror image added
def with_mirror(observations: np.ndarray, commands: np.ndarray) -> tuple:
    return (np.concatenate([observations, mirrored(observations)]),
            np.concatenate([commands, commands * np.array([1.0, -1.0], dtype=np.float32)]))


# training rows -> trained Network, the same one for the same seed on the same computer
def train(observations: np.ndarray, commands: np.ndarray, epochs: int, seed: int) -> Network:
    torch.manual_seed(seed)
    observations, commands = with_mirror(observations, commands)
    # A number that hardly changes would be blown up by its tiny spread
    network = Network(observations.mean(axis=0), np.maximum(observations.std(axis=0), 0.05))
    x, y = torch.from_numpy(observations), torch.from_numpy(commands)
    optimizer = torch.optim.AdamW(
        network.parameters(), lr=LEARNING_RATE, weight_decay=WEIGHT_DECAY)
    batches = -(-len(x) // BATCH)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, epochs * batches)
    for _ in range(epochs):
        for rows in torch.randperm(len(x)).split(BATCH):
            optimizer.zero_grad()
            # Every member learns by itself, so that no member leans on the others
            sum(nn.functional.smooth_l1_loss(answer, y[rows], beta=0.1)
                for answer in network.answers(x[rows])).backward()
            optimizer.step()
            schedule.step()
    return network.eval()


# observations and commands -> mean error of the forward (m/s) and turning speed (rad/s)
def mean_error(network: Network, observations: np.ndarray, commands: np.ndarray) -> np.ndarray:
    with torch.no_grad():
        answer = network(torch.from_numpy(observations)).numpy()
    return np.abs(np.clip(answer, -1.0, 1.0) - commands).mean(axis=0) * MAX_SPEED


# Writes the network as an ONNX file, raises RuntimeError if the robot could not read it
def export(network: Network, path: pathlib.Path):
    path.parent.mkdir(parents=True, exist_ok=True)
    # Replaced in one go, so an export that fails never leaves a broken model
    unfinished = path.with_suffix('.tmp.onnx')
    try:
        # The older exporter writes operators that OpenCV 4.6 on the robot can read
        torch.onnx.export(network, (torch.zeros(1, OBSERVATION_SIZE),), str(unfinished),
                          dynamo=False, opset_version=11, input_names=['observation'],
                          output_names=['speed'])
        try:
            Policy(unfinished)
        except RuntimeError:
            raise RuntimeError('OpenCV cannot read it') from None
        unfinished.replace(path)
    finally:
        unfinished.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description='Train the network that copies Nav2')
    parser.add_argument('demos', nargs='+', type=run_name, help='run ids of the demo files')
    parser.add_argument('--epochs', type=int, default=40)
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--output', type=pathlib.Path, default=MODELS_DIR / 'imitation.onnx')
    args = parser.parse_args()
    if args.epochs < 1:
        parser.error('--epochs must be at least 1')
    # The same drives twice would end up in the training and in the test
    if len(set(args.demos)) < len(args.demos):
        parser.error('each demo file can only be used once')
    files = [DEMOS_DIR / f'{run_id}.npz' for run_id in args.demos]
    missing = [file.stem for file in files if not file.exists()]
    if missing:
        parser.error(f"no demo file for {', '.join(missing)}")
    # Checked now, because the network would be lost if it could not be saved after the training
    try:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        usable = not args.output.is_dir() and os.access(args.output.parent, os.W_OK | os.X_OK)
    except OSError as e:
        parser.error(f'cannot save to --output: {e.strerror}')
    if not usable:
        parser.error('--output must be a file in a folder that can be written to')

    demos = load_demos(files)
    print(f"{len(demos['drive'])} samples, "
          f'{np.mean(~makes_headway(demos)):.0%} of them without headway by Nav2')
    try:
        test = held_back(demos['drive'], args.seed)
    except ValueError as e:
        parser.error(str(e))
    recorded = {name: values[~test] for name, values in demos.items()}
    unseen = {name: values[test] for name, values in demos.items()}
    moved = moved_goals(recorded, args.seed)
    observations, commands = training_pairs(
        {name: np.concatenate([recorded[name], moved[name]]) for name in demos})
    network = train(observations, commands, args.epochs, args.seed)
    for name, part in (('training', recorded), ('held back', unseen)):
        forward, turning = mean_error(network, *training_pairs(part))
        print(f"{name}: {len(part['goal'])} samples, "
              f'mean error {forward:.4f} m/s {turning:.3f} rad/s')
    try:
        export(network, args.output)
    except (RuntimeError, OSError) as e:
        reason = getattr(e, 'strerror', None) or e
        raise SystemExit(f'the network was not saved: {reason}') from None
    print(f'wrote {args.output.name}')


if __name__ == '__main__':
    main()
