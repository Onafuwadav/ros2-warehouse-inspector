# Folders and dataset reading shared by the learning scripts

import pathlib

import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
DEMOS_DIR = REPO_ROOT / 'learning' / 'demos'
CONFIG_DIR = REPO_ROOT / 'ros2_ws' / 'src' / 'inspector_bringup' / 'config'
MODEL_FILE = REPO_ROOT / 'ros2_ws' / 'src' / 'inspector_learning' / 'models' / 'imitation.onnx'
MAP_FILE = REPO_ROOT / 'ros2_ws' / 'src' / 'inspector_bringup' / 'maps' / 'warehouse.yaml'

# Columns of a demo file: the policy's inputs, and Nav2's command at that moment
FIELDS = ('stamp', 'drive', 'scan', 'path', 'goal', 'command')


# demo files -> dict of FIELDS, all files one after the other, drives numbered through
# Raises FileNotFoundError if a file is missing
def load_demos(files: list) -> dict:
    parts = {name: [] for name in FIELDS}
    drives = 0
    for file in files:
        with np.load(file) as data:
            for name in FIELDS:
                parts[name].append(data[name] + drives if name == 'drive' else data[name])
        drives = int(parts['drive'][-1].max()) + 1
    return {name: np.concatenate(values) for name, values in parts.items()}
