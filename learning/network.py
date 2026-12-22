# The network that steers the robot, and its way to and from the ONNX file the robot runs

import os
import pathlib

from google.protobuf.message import DecodeError
from inspector_learning.observation import OBSERVATION_SIZE
from inspector_learning.policy import Policy
import numpy as np
import onnx
from onnx import numpy_helper
import torch
from torch import nn

HIDDEN = 128
# Networks that are trained side by side, and whose answers are averaged
MEMBERS = 5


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


# ONNX file from export() -> the network in it, ready to be trained further
# Raises ValueError if the file is missing or holds something else
def load(path: pathlib.Path) -> Network:
    try:
        weights = {weight.name: torch.tensor(numpy_helper.to_array(weight))
                   for weight in onnx.load(str(path)).graph.initializer}
        network = Network(np.zeros(OBSERVATION_SIZE), np.ones(OBSERVATION_SIZE))
        network.load_state_dict(weights)
    except (OSError, RuntimeError, DecodeError):
        raise ValueError(f'cannot read a network from {path.name}') from None
    return network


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


# Ends a script with a message if a network could not be saved to this path later
def check_output(parser, path: pathlib.Path):
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        usable = not path.is_dir() and os.access(path.parent, os.W_OK | os.X_OK)
    except OSError as e:
        parser.error(f'cannot save to --output: {e.strerror}')
    if not usable:
        parser.error('--output must be a file in a folder that can be written to')


# Like export(), but ends the script with a message if that fails
def save(network: Network, path: pathlib.Path):
    try:
        export(network, path)
    except (RuntimeError, OSError) as e:
        reason = getattr(e, 'strerror', None) or e
        raise SystemExit(f'the network was not saved: {reason}') from None
