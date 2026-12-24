# Trained network and warehouse -> JSON for the dashboard's demo, and answers for its tests

# Usage, after a change of the network, the warehouse or how the robot steers:
#   PYTHONPATH=ros2_ws/src/inspector_learning python3 learning/export_simulation.py

import argparse
import base64
import json
import pathlib
import xml.etree.ElementTree as ElementTree

import cv2
from demo_files import CONFIG_DIR, POLICY_CONFIG, REPO_ROOT
from inspector_learning.keep_clear import keep_clear
from inspector_learning.observation import (
    bin_scan, goal_ahead, MAX_SPEED, observe, path_ahead, to_robot)
from inspector_learning.policy import limit_change, Policy
import numpy as np
import onnx
from onnx import numpy_helper
from warehouse_env import STEP_S
from warehouse_sim import laser_points, slow_down, Warehouse, WORLD_FILE
import yaml

DASHBOARD = REPO_ROOT / 'dashboard'
SIMULATION_FILE = DASHBOARD / 'public' / 'simulation.json'
ANSWERS_FILE = DASHBOARD / 'tests' / 'steering.json'
MODEL = REPO_ROOT / 'ros2_ws' / 'src' / 'inspector_learning' / 'models' / 'reinforcement.onnx'
MARKER_MODELS = WORLD_FILE.parents[1] / 'models'
# A marker's picture has this many black or white squares across, with the white edge around it
MARKER_SQUARES = 8

# Places (x, y, yaw), goals, last speeds and what the robot has moved since its last scan, which
# reach from the open aisle to so close beside a shelf that keep_clear and slow_down step in
SITUATIONS = (
    ((0.0, 0.0, 0.0), (2.4, 0.099, 1.5708), (0.0, 0.0), (0.0, 0.0, 0.0)),
    ((1.2, 0.05, 0.3), (9.6, -0.099, -1.5708), (0.26, 0.0), (0.026, 0.0, 0.01)),
    ((2.4, 0.3, 1.4), (2.4, 0.099, 1.5708), (0.1, -0.5), (0.01, 0.0, -0.05)),
    ((3.6, 0.7, 1.6), (4.8, 2.301, -1.5708), (0.2, 0.3), (0.02, 0.0, 0.03)),
    ((3.62, 1.2, 1.5), (2.4, 2.301, -1.5708), (0.26, 0.1), (0.026, 0.001, 0.01)),
    ((3.55, 0.9, 1.9), (2.4, 2.301, -1.5708), (0.26, 0.0), (0.026, 0.0, 0.0)),
    ((6.0, -1.2, -1.2), (7.2, -2.301, 1.5708), (0.15, -0.8), (0.015, 0.0, -0.08)),
    ((4.8, 0.64, 1.5708), (4.8, 2.301, -1.5708), (0.0, 0.0), (0.0, 0.0, 0.0)),
    ((9.6, 0.62, 0.4), (0.62, 1.9, 3.1416), (0.26, 0.6), (0.026, 0.001, 0.06)),
    ((7.0, 2.4, 3.0), (0.62, 1.9, 3.1416), (0.26, 0.0), (0.026, 0.0, 0.0)),
    ((0.5, -1.7, -2.8), (0.62, -1.9, 3.1416), (0.05, 1.0), (0.005, 0.0, 0.1)),
    ((2.41, 0.11, 1.0), (2.4, 0.099, 1.5708), (0.0, 1.2), (0.0, 0.0, 0.12)),
)


# x, y, yaw and height in the world -> x, y and height in the map, which starts at the robot
def to_map(place, spawn: dict) -> list:
    return [round(place[0] - spawn['x'], 4), round(place[1] - spawn['y'], 4), round(place[2], 4)]


# world file -> size, place and colour of everything that can be seen, but not the floor
# Raises ValueError for something that is drawn in a way the dashboard cannot draw
def read_solids(world_file: pathlib.Path, spawn: dict) -> list:
    solids = []
    for model in ElementTree.parse(world_file).iter('model'):
        model_pose = np.array(model.findtext('pose', '0 0 0 0 0 0').split(), dtype=float)
        for visual in model.iter('visual'):
            pose = model_pose + np.array(
                visual.findtext('pose', '0 0 0 0 0 0').split(), dtype=float)
            box = visual.findtext('geometry/box/size')
            radius = visual.findtext('geometry/cylinder/radius')
            if visual.find('geometry/plane') is not None:
                continue
            if np.any(pose[3:]) or (box is None and radius is None):
                raise ValueError(f"{model.get('name')} cannot be drawn")
            if box is not None:
                size = [float(length) for length in box.split()]
            else:
                size = [2 * float(radius)] * 2 + [
                    float(visual.findtext('geometry/cylinder/length'))]
            colour = visual.findtext('material/diffuse').split()[:3]
            solids.append({'round': box is None, 'size': size, 'at': to_map(pose, spawn),
                           'colour': [float(part) for part in colour]})
    return solids


# number of a marker -> its squares row by row from the top, 1 is white
# Raises FileNotFoundError without its picture
def read_marker(number: int) -> str:
    textures = MARKER_MODELS / f'aruco_marker_{number}' / 'materials' / 'textures'
    picture = cv2.imread(str(textures / f'aruco_{number}.png'), cv2.IMREAD_GRAYSCALE)
    if picture is None:
        raise FileNotFoundError(f'the picture of marker {number} is missing')
    middles = (np.arange(MARKER_SQUARES) + 0.5) / MARKER_SQUARES
    rows, columns = (np.floor(middles * length).astype(int) for length in picture.shape)
    return ''.join('1' if value > 127 else '0' for value in picture[np.ix_(rows, columns)].ravel())


# numbers -> 32 bit floats in base64, lowest byte first
def pack(numbers: np.ndarray) -> str:
    return base64.b64encode(np.asarray(numbers, dtype='<f4').tobytes()).decode()


# ONNX file from network.export() -> what goes in shifted and scaled, and the layers of each member
def read_network(model: pathlib.Path) -> dict:
    weights = {weight.name: numpy_helper.to_array(weight)
               for weight in onnx.load(str(model)).graph.initializer}
    members = []
    while f'members.{len(members)}.0.weight' in weights:
        name = f'members.{len(members)}'
        members.append([{'weights': pack(weights[f'{name}.{layer}.weight']),
                         'bias': pack(weights[f'{name}.{layer}.bias'])} for layer in (0, 2, 4)])
    return {'mean': pack(weights['mean']), 'scale': pack(weights['scale']), 'members': members}


# -> everything the browser needs besides the dashboard's own description of the warehouse
def describe_simulation() -> dict:
    def read(name: str) -> dict:
        return yaml.safe_load((CONFIG_DIR / name).read_text())

    markers = read('warehouse_markers.yaml')
    spawn = markers['spawn_pose']
    stock = read('stock.yaml')
    settings = yaml.safe_load(POLICY_CONFIG.read_text())['policy_node']['ros__parameters']
    return {
        'obstacles': Warehouse().boxes.tolist(),
        'solids': read_solids(WORLD_FILE, spawn),
        'markers': [{
            'id': marker['id'],
            'at': to_map([marker['pose'][axis] for axis in 'xyz'], spawn),
            'yaw': marker['pose']['yaw'],
            'squares': read_marker(marker['id']),
        } for marker in markers['markers']],
        'box_size': stock['size_m'],
        'colours': stock['colours'],
        'boxes': stock['boxes'],
        'slots': {station: [to_map(slot, spawn) for slot in slots]
                  for station, slots in read('box_slots.yaml').items()},
        'max_accel': settings['max_accel'],
        'network': read_network(MODEL),
    }


# path to use in each of SITUATIONS, or None to plan them -> what the steering gives there
def answer(paths: list | None = None) -> list:
    warehouse = Warehouse()
    policy = Policy(MODEL)
    max_accel = yaml.safe_load(
        POLICY_CONFIG.read_text())['policy_node']['ros__parameters']['max_accel']
    answers = []
    for number, (pose, goal, last, moved) in enumerate(SITUATIONS):
        # The browser gets the same rounded numbers
        ranges = np.round(warehouse.scan(pose), 4)
        path = paths[number] if paths else np.round(warehouse.plan(pose[:2], goal[:2]), 4)
        seen = observe(bin_scan(ranges), path_ahead(path, pose), goal_ahead(goal, pose))
        action = policy.act(seen)
        points = to_robot(laser_points(ranges), moved)
        kept = {name: keep_clear(points, np.array(wanted), np.array(last), max_accel).tolist()
                for name, wanted in (('action', action), ('ahead', (MAX_SPEED[0], 0.0)))}
        answers.append({
            'pose': pose, 'goal': goal, 'last': last, 'moved': moved,
            'ranges': ranges.tolist(), 'path': path.tolist(),
            'to_go': warehouse.to_go(pose[:2], goal[:2]),
            'observation': seen.tolist(), 'action': action.tolist(),
            'kept': kept['action'], 'kept_ahead': kept['ahead'],
            'limited': limit_change(action, last, max_accel, STEP_S).tolist(),
            'slowed': slow_down(ranges, np.array(last), moved).tolist(),
        })
    return answers


def main():
    argparse.ArgumentParser(description="Write the data of the demo's simulation").parse_args()
    for file, content in ((SIMULATION_FILE, describe_simulation()), (ANSWERS_FILE, answer())):
        file.write_text(json.dumps(content, separators=(',', ':')) + '\n')
        print(f'Wrote {file.relative_to(REPO_ROOT)}')


if __name__ == '__main__':
    main()
