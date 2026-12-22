# Checks that the config files the arm, the docking server and the simulation share agree

import importlib.util
import math
import pathlib
import subprocess
import xml.etree.ElementTree as ElementTree

import pytest
import yaml

PKG = pathlib.Path(__file__).resolve().parents[1]
CONFIG = PKG / 'config'


def load(name: str) -> dict:
    return yaml.safe_load((CONFIG / name).read_text())


CABINET = load('cabinet.yaml')
DOCKS = load('docks.yaml')['docks']
WORLD = load('warehouse_markers.yaml')
# The aisle side of every shelf, and the bays
STATIONS = {m['shelf']: m for m in WORLD['markers'] if m['side'] != 'wall'}


# point in the map -> x, y in the world, where the robot starts at the map's origin
def to_world(x: float, y: float) -> tuple:
    spawn = WORLD['spawn_pose']
    c, s = math.cos(spawn['yaw']), math.sin(spawn['yaw'])
    return spawn['x'] + c * x - s * y, spawn['y'] + s * x + c * y


def test_every_station_has_a_dock_and_slots():
    assert set(DOCKS) == set(load('box_slots.yaml')) == set(STATIONS)


@pytest.mark.parametrize('station', STATIONS)
def test_docked_robot_faces_the_marker(station):
    marker = STATIONS[station]
    assert int(DOCKS[station]['id']) == marker['id']
    x, y, yaw = DOCKS[station]['pose']
    ahead = CABINET['dock_distance_m']
    x, y = to_world(x + ahead * math.cos(yaw), y + ahead * math.sin(yaw))
    # The marker plate stands 1 mm off the cabinet
    assert math.hypot(x - marker['pose']['x'], y - marker['pose']['y']) < 0.002
    turn = yaw + WORLD['spawn_pose']['yaw'] - marker['pose']['yaw'] - math.pi
    assert math.cos(turn) == pytest.approx(1.0, abs=1e-6)


def test_docks_follow_a_robot_that_starts_turned(monkeypatch):
    path = PKG / 'tools' / 'generate_warehouse.py'
    spec = importlib.util.spec_from_file_location(path.stem, path)
    generator = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(generator)
    monkeypatch.setitem(generator.CABINET, 'dock_distance_m', 0.5)
    monkeypatch.setattr(generator, 'SPAWN', {'x': 1.0, 'y': 2.0, 'yaw': math.pi / 2})
    # Docked at (3.5, 5) looking along -x, seen from (1, 2) looking along +y
    assert generator.dock_pose(3.0, 5.0, 0.0) == pytest.approx((3.0, -2.5, math.pi / 2))


@pytest.mark.parametrize('station', STATIONS)
def test_boxes_stand_on_the_cabinet_beside_its_marker(station):
    marker = STATIONS[station]['pose']
    height = CABINET['height_m'] + load('stock.yaml')['size_m'][2] / 2
    into = marker['yaw'] + math.pi
    offsets = []
    for x, y, z in load('box_slots.yaml')[station]:
        dx, dy = x - marker['x'], y - marker['y']
        assert z == pytest.approx(height, abs=1e-3)
        assert dx * math.cos(into) + dy * math.sin(into) == pytest.approx(
            CABINET['slot_depth_m'], abs=0.002)
        offsets.append(-dx * math.sin(into) + dy * math.cos(into))
    assert offsets == pytest.approx(CABINET['slot_offsets_m'], abs=1e-3)


def test_docking_server_stops_at_the_docking_distance():
    server = load('nav2_params.yaml')['docking_server']['ros__parameters']
    assert server['cabinet']['external_detection_translation_x'] == -CABINET['dock_distance_m']
    assert {dock['type'] for dock in DOCKS.values()} == set(server['dock_plugins'])


def test_docking_waits_out_a_pause_in_the_camera_frames():
    server = load('nav2_params.yaml')['docking_server']['ros__parameters']
    # A pause between frames, and the delay of the frame before it (s)
    assert server['cabinet']['external_detection_timeout'] > 0.6 + 0.5


def test_fingers_get_their_limits_from_the_config():
    sdf = subprocess.run(['xacro', PKG / 'urdf' / 'inspector_waffle.sdf.xacro', 'arm:=true'],
                         stdout=subprocess.PIPE, text=True, check=True).stdout
    gripper = load('arm.yaml')['gripper']
    limits = {
        joint.get('element_id'): (float(joint.find('.//effort').text),
                                  float(joint.find('.//velocity').text))
        for joint in ElementTree.fromstring(sdf).iter('joint') if joint.get('element_id')}
    expected = (gripper['max_force'], gripper['max_speed'])
    assert limits['gripper_left_joint'] == limits['gripper_right_joint'] == expected


def test_boxes_start_in_different_slots_and_known_colours():
    stock = load('stock.yaml')
    slots = load('box_slots.yaml')
    starts = [(box['station'], box['slot']) for box in stock['boxes']]
    assert len(set(starts)) == len(starts)
    assert all(0 <= slot < len(slots[station]) for station, slot in starts)
    assert {box['colour'] for box in stock['boxes']} <= set(stock['colours'])
