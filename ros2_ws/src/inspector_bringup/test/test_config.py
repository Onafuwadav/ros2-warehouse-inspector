# Checks that the config files agree with each other, and that Nav2 starts with the right ones

import importlib.util
import math
import pathlib
import subprocess
import xml.etree.ElementTree as ElementTree

from inspector_learning.observation import MAX_SPEED
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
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


# launch arguments -> Nav2's parameters from navigation.launch.py, and if policy_node starts
def navigation(**arguments) -> tuple:
    source = PythonLaunchDescriptionSource(str(PKG / 'launch' / 'navigation.launch.py'))
    context = LaunchContext()
    entities = source.get_launch_description(context).entities
    for entity in entities:
        if hasattr(entity, 'default_value'):
            context.launch_configurations[entity.name] = arguments.get(
                entity.name, perform_substitutions(context, entity.default_value))
    # The simulation is wrapped in a group, so Nav2 is the only launch file at the top
    nav2, = (e for e in entities if isinstance(e, IncludeLaunchDescription))
    params_file = perform_substitutions(
        context, [dict(nav2.launch_arguments)['params_file']])
    policy, = (e for e in entities
               if isinstance(e, Node) and e.node_executable == 'policy_node')
    params = yaml.safe_load(pathlib.Path(params_file).read_text())
    return params, policy.condition.evaluate(context)


@pytest.mark.parametrize('arguments, topic, policy_runs', [
    ({}, 'cmd_vel_smoothed', False), ({'controller': 'policy'}, 'cmd_vel_policy', True),
    ({'controller': 'policy', 'arm': 'true'}, 'cmd_vel_policy', True)])
def test_robot_listens_to_the_chosen_controller(arguments, topic, policy_runs):
    params, runs = navigation(**arguments)
    assert params['collision_monitor']['ros__parameters']['cmd_vel_in_topic'] == topic
    assert runs == policy_runs
    # The arm's looser goal tolerance survives the change
    checker = params['controller_server']['ros__parameters']['general_goal_checker']
    assert checker['xy_goal_tolerance'] == (0.2 if 'arm' in arguments else 0.05)


def test_policy_drives_within_nav2s_limits():
    smoother = load('nav2_params.yaml')['velocity_smoother']['ros__parameters']
    policy = yaml.safe_load(
        (PKG.parent / 'inspector_learning' / 'config' / 'policy.yaml').read_text())
    # Nav2 also lists sideways motion, which this robot does not have
    assert list(MAX_SPEED) == [smoother['max_velocity'][0], smoother['max_velocity'][2]]
    assert policy['policy_node']['ros__parameters']['max_accel'] == [
        smoother['max_accel'][0], smoother['max_accel'][2]]
