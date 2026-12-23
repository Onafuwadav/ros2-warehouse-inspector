# Tests the flat warehouse: what the laser sees, the paths, and how the robot is slowed down

import math
import xml.etree.ElementTree as ElementTree

from demo_files import CONFIG_DIR, REPO_ROOT
from inspector_learning import keep_clear
import numpy as np
import pytest
import warehouse_sim
from warehouse_sim import LASER_AHEAD_M, load_boxes, slow_down, Warehouse
import yaml

BOX = ('<collision><pose>{} 0 0 {}</pose>'
       '<geometry><box><size>{}</size></box></geometry></collision>')


# Folder and collisions of one model that stands at the start of the robot -> world file
def write_world(folder, *collisions, turned=0):
    file = folder / 'world.sdf'
    file.write_text(f'<sdf><world><model name="shelf"><pose>-6 0 0 0 0 {turned}</pose><link>'
                    f"{''.join(collisions)}</link></model></world></sdf>")
    return file


# Room of 4 m by 2 m around the start of the robot, with walls 1 m thick
@pytest.fixture
def room(tmp_path):
    return Warehouse(write_world(
        tmp_path, BOX.format('2.5 0 0.5', 0, '1 4 1'), BOX.format('-2.5 0 0.5', 0, '1 4 1'),
        BOX.format('0 1.5 0.5', 0, '6 1 1'), BOX.format('0 -1.5 0.5', 0, '6 1 1')))


def test_only_what_the_laser_can_see_becomes_a_box(tmp_path):
    ball = '<collision><geometry><sphere><radius>1</radius></sphere></geometry></collision>'
    pillar = ('<collision><pose>0 3 0.5 0 0 0</pose><geometry><cylinder><radius>0.5</radius>'
              '<length>1</length></cylinder></geometry></collision>')
    world = write_world(
        # Twice the same box, and a smaller one inside
        tmp_path, BOX.format('1 2 0.5', 0, '0.5 1 1'), BOX.format('1 2 0.5', 0, '0.5 1 1'),
        BOX.format('1 2 0.5', 0, '0.1 0.1 2'),
        # Above and below the laser
        BOX.format('5 5 1.5', 0, '1 1 1'), BOX.format('6 6 0.05', 0, '1 1 0.1'), ball, pillar)
    assert sorted(load_boxes(world).tolist()) == [[-0.5, 2.5, 0.5, 3.5], [0.75, 1.5, 1.25, 2.5]]


def test_boxes_that_cannot_be_simulated_are_refused(tmp_path):
    with pytest.raises(ValueError, match='shelf stands at an angle'):
        load_boxes(write_world(tmp_path, BOX.format('0 0 0', 0, '1 1 1'), turned=0.5))
    world = write_world(tmp_path, BOX.format('0 0 0', 0, '1 1 1'))
    world.write_text(world.read_text().replace('<link>', '<link><pose>1 0 0 0 0 0</pose>'))
    with pytest.raises(ValueError, match='shelf has a link with a pose'):
        load_boxes(world)


def test_the_warehouse_has_all_its_shelves():
    boxes = Warehouse().boxes
    shelves = boxes[np.all(np.isclose(boxes[:, 2:] - boxes[:, :2], (1.8, 0.6)), axis=1)]
    assert len(shelves) == 8


def test_laser_measures_from_its_own_place(room):
    ranges = room.scan((0.5, 0.3, 0.0))
    # Straight ahead, behind, to the left and to the right
    assert ranges[0] == pytest.approx(1.5 - LASER_AHEAD_M, abs=1e-3)
    assert ranges[180] == pytest.approx(2.5 + LASER_AHEAD_M, abs=2e-3)
    assert ranges[90] == pytest.approx(0.7, abs=1e-3)
    assert ranges[270] == pytest.approx(1.3, abs=1e-3)
    # Turned to the left, the wall 2 m ahead is now on its right
    ranges = room.scan((0.0, 0.0, math.pi / 2))
    assert ranges[0] == pytest.approx(1.0 - LASER_AHEAD_M, abs=1e-3)
    assert ranges[270] == pytest.approx(2.0, abs=0.02)


def test_distance_to_boxes(room):
    assert room.distance_to_boxes([(0.0, 0.0), (1.5, 0.2), (2.5, 0.0)]) == pytest.approx(
        [1.0, 0.5, 0.0])


# Between all shelves the path keeps the robot off the boxes, and it takes the shortest way
def test_paths_keep_clear_of_the_boxes():
    warehouse = Warehouse()
    path = warehouse.plan((2.4, 0.1), (2.4, 2.3))
    assert path[-1] == pytest.approx((2.4, 2.3))
    assert math.dist(path[0], (2.4, 0.1)) < 0.05
    assert warehouse.distance_to_boxes(path).min() > 0.25
    length = np.hypot(*np.diff(path, axis=0).T).sum()
    # Through the gap beside the shelf that is 0.9 m from its middle
    assert 3.0 < length < 4.2
    assert length <= warehouse.to_go((2.4, 0.1), (2.4, 2.3)) < 1.6 * length
    assert warehouse.to_go((2.4, 2.3), (2.4, 2.3)) == 0.0


def test_no_way_through_a_wall(tmp_path):
    warehouse = Warehouse(write_world(
        tmp_path, BOX.format('0 0 0.5', 0, '0.1 4 1'), BOX.format('0 2 0.5', 0, '4 0.1 1'),
        BOX.format('0 -2 0.5', 0, '4 0.1 1'), BOX.format('2 0 0.5', 0, '0.1 4 1'),
        BOX.format('-2 0 0.5', 0, '0.1 4 1')))
    with pytest.raises(ValueError, match='no way'):
        warehouse.plan((-1.0, 0.0), (1.0, 0.0))


def test_routes_are_not_kept_forever(room, monkeypatch):
    monkeypatch.setattr(warehouse_sim, 'KEPT_ROUTES', 2)
    ways = [room.to_go((0.0, 0.0), (x, 0.0)) for x in (0.5, 1.0, 1.5, 0.5)]
    assert ways[0] == ways[3]
    assert len(room._routes) <= 2


# Speeds that lead away from the wall, or stop well before it, are left alone
@pytest.mark.parametrize('x, speed, share', [
    (0.0, (0.26, 0.0), 1.0), (1.7, (-0.26, 0.0), 1.0),
    # The front is 5 cm from the wall and gets there in 0.2 s, but only the first 0.1 s of these is
    # free, of the 1.2 s that are looked ahead
    (1.72, (0.26, 0.0), 1 / 12), (1.75, (0.26, 0.0), 0.0),
    # Too close already, so that it cannot even turn or back away
    (1.8, (0.26, 0.0), 0.0), (1.8, (0.0, 1.0), 0.0), (1.8, (-0.26, 0.0), 0.0)])
def test_robot_slows_down_before_a_wall(room, x, speed, share):
    slowed = slow_down(room.scan((x, 0.0, 0.0)), np.array(speed), np.zeros(3))
    assert slowed == pytest.approx(np.array(speed) * share, abs=1e-6)


# Scanned from 10 cm further away, or before a quarter turn, and now 5 cm from the wall
@pytest.mark.parametrize('scanned_at, moved', [
    ((1.62, 0.0, 0.0), (0.1, 0.0, 0.0)), ((1.72, 0.0, -math.pi / 2), (0.0, 0.0, math.pi / 2))])
def test_robot_slows_down_by_where_it_is_now(room, scanned_at, moved):
    slowed = slow_down(room.scan(scanned_at), np.array([0.26, 0.0]), moved)
    assert slowed == pytest.approx((0.26 / 12, 0.0), abs=1e-6)


# Free cells cost 50 and Nav2 adds up to 0.8 of the 252 that the edge of the robot costs
def test_way_beside_a_wall_is_dearer(room, tmp_path):
    assert room.to_go((-0.5, 0.0), (0.5, 0.0)) == pytest.approx(1.0)
    # In the middle of a corridor of 0.55 m the robot has 5.5 cm of room
    corridor = Warehouse(write_world(
        tmp_path, BOX.format('0 0.775 0.5', 0, '4 1 1'), BOX.format('0 -0.775 0.5', 0, '4 1 1')))
    cost = 50.0 + 0.8 * 252 * math.exp(-10.0 * 0.055)
    assert corridor.to_go((-0.5, 0.0), (0.5, 0.0)) == pytest.approx(cost / 50.0)


# The flat warehouse is only worth training in if it drives by Nav2's own numbers
def test_robot_and_costs_are_those_of_nav2():
    settings = yaml.safe_load((CONFIG_DIR / 'nav2_params.yaml').read_text())
    costmap = settings['global_costmap']['global_costmap']['ros__parameters']
    assert costmap['robot_radius'] == warehouse_sim.ROBOT_RADIUS_M
    assert costmap['inflation_layer']['inflation_radius'] == warehouse_sim.INFLATION_M
    assert costmap['inflation_layer']['cost_scaling_factor'] == warehouse_sim.COST_SCALING
    # Nav2 adds 1 cm to the robot by itself
    assert warehouse_sim.MONITOR_RADIUS_M == pytest.approx(costmap['robot_radius'] + 0.01)
    monitor = settings['collision_monitor']['ros__parameters']['FootprintApproach']
    assert monitor['time_before_collision'] == warehouse_sim.MONITOR_AHEAD_S
    assert monitor['simulation_time_step'] == warehouse_sim.MONITOR_STEP_S
    assert monitor['min_points'] == warehouse_sim.MONITOR_POINTS == keep_clear.POINTS
    assert keep_clear.CIRCLE_M == warehouse_sim.MONITOR_RADIUS_M


ROBOT_FILE = (
    REPO_ROOT / 'ros2_ws' / 'src' / 'inspector_bringup' / 'urdf' / 'inspector_waffle.sdf.xacro')


# collision with this name on the robot -> its place and its shape
def collision(name):
    found = next(c for c in ElementTree.parse(ROBOT_FILE).iter('collision')
                 if c.get('name') == name)
    return [float(v) for v in found.find('pose').text.split()], found.find('geometry')


def test_body_is_the_one_of_the_robot():
    place, shape = collision('base_collision')
    length = float(shape.find('box/size').text.split()[0])
    assert keep_clear.BODY_MIDDLE_M == pytest.approx(place[:2])
    wheel, shape = collision('wheel_left_collision')
    outside = wheel[1] + float(shape.find('cylinder/length').text) / 2
    assert keep_clear.HALF_BODY_M == pytest.approx((length / 2, outside))


def test_laser_is_the_one_on_the_robot():
    robot = ElementTree.parse(ROBOT_FILE)
    laser = next(s for s in robot.iter('sensor') if s.get('name') == 'hls_lfcd_lds')
    beams, first, last, largest, noise = (float(next(laser.iter(name)).text) for name in (
        'samples', 'min_angle', 'max_angle', 'max', 'stddev'))
    assert warehouse_sim.BEAMS == pytest.approx(np.linspace(first, last, int(beams)))
    assert (warehouse_sim.LASER_MAX_M, warehouse_sim.LASER_NOISE_M) == (largest, noise)
    ahead, _, height = (float(v) for v in laser.find('pose').text.split()[:3])
    assert (warehouse_sim.LASER_AHEAD_M, warehouse_sim.LASER_HEIGHT_M) == pytest.approx(
        (ahead, height))
