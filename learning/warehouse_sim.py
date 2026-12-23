# Flat stand-in for the Gazebo warehouse, fast enough for reinforcement learning

# Reads the Gazebo world file, and gives laser scans, planned paths and room around the robot

import math
import pathlib
import xml.etree.ElementTree as ElementTree

from demo_files import CONFIG_DIR, REPO_ROOT
from inspector_learning.keep_clear import MONITOR_POINTS, MONITOR_RADIUS_M
from inspector_learning.observation import to_robot
import numpy as np
from scipy.ndimage import uniform_filter1d
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
import yaml

WORLD_FILE = (
    REPO_ROOT / 'ros2_ws' / 'src' / 'inspector_bringup' / 'worlds' / 'warehouse.sdf')
# Height of the laser above the floor, and how far ahead of the robot's middle it is (m)
LASER_HEIGHT_M = 0.15
LASER_AHEAD_M = -0.064
LASER_MAX_M = 20.0
LASER_NOISE_M = 0.01
# Directions of the laser's beams, the last one ends just short of a full turn (rad)
BEAMS = np.linspace(0.0, 6.28, 360)

# Robot and costmap as in nav2_params.yaml (m, and 1/m)
ROBOT_RADIUS_M = 0.22
INFLATION_M = 0.3
COST_SCALING = 10.0
CELL_M = 0.05
# Cost of a free cell and share of the inflation on top, as in Nav2's planner
FREE_COST = 50.0
COST_FACTOR = 0.8
# Goals whose routes are kept, enough for all shelves
KEPT_ROUTES = 64
# Steps to neighbour cells, the knight's moves keep a path from zigzagging
MOVES = ((0, 1), (1, 0), (1, 1), (1, -1), (1, 2), (2, 1), (1, -2), (2, -1))

# How far ahead Nav2's collision monitor looks, and in what steps (s)
MONITOR_AHEAD_S = 1.2
MONITOR_STEP_S = 0.1


# text of a pose element, or None -> six numbers
def _pose(element) -> np.ndarray:
    return np.array((element.text if element is not None else '0 0 0 0 0 0').split(), dtype=float)


# world file -> x0, y0, x1, y1 in the map of all that the laser sees (m), round things as squares
# Raises ValueError for a link or model that is placed in a way that is not simulated
def load_boxes(world_file: pathlib.Path) -> np.ndarray:
    spawn = yaml.safe_load((CONFIG_DIR / 'warehouse_markers.yaml').read_text())['spawn_pose']
    # The map begins where the robot starts
    origin = np.array([spawn['x'], spawn['y']])
    boxes = set()
    for model in ElementTree.parse(world_file).iter('model'):
        if model.find('link/pose') is not None:
            raise ValueError(f"{model.get('name')} has a link with a pose of its own")
        for collision in model.iter('collision'):
            size = collision.find('geometry/box/size')
            radius = collision.find('geometry/cylinder/radius')
            if size is not None:
                size = np.array(size.text.split(), dtype=float)
            elif radius is not None:
                length = collision.find('geometry/cylinder/length')
                size = np.array([2 * float(radius.text)] * 2 + [float(length.text)])
            else:
                continue
            pose = _pose(model.find('pose')) + _pose(collision.find('pose'))
            if np.any(pose[3:]):
                raise ValueError(f"{model.get('name')} stands at an angle")
            if abs(pose[2] - LASER_HEIGHT_M) <= size[2] / 2:
                middle = pose[:2] - origin
                corners = [*(middle - size[:2] / 2), *(middle + size[:2] / 2)]
                boxes.add(tuple(round(float(corner), 6) for corner in corners))
    boxes = np.array(sorted(boxes))
    # What stands inside something larger cannot be seen or touched
    inside = [any(i != j and np.all(outer[:2] <= box[:2]) and np.all(box[2:] <= outer[2:])
                  for j, outer in enumerate(boxes)) for i, box in enumerate(boxes)]
    return boxes[~np.array(inside)]


class Warehouse:

    # Raises ValueError for a world that cannot be simulated, FileNotFoundError without one
    def __init__(self, world_file: pathlib.Path = WORLD_FILE):
        self.boxes = load_boxes(world_file)
        self._low = self.boxes[:, :2].min(axis=0)
        self._size = np.ceil((self.boxes[:, 2:].max(axis=0) - self._low) / CELL_M).astype(int)
        columns, rows = np.meshgrid(*(np.arange(count) for count in self._size))
        numbers = np.stack([columns.ravel(), rows.ravel()], axis=1)
        self._cells = self._low + (numbers + 0.5) * CELL_M
        distance = self.distance_to_boxes(self._cells)
        free = distance > ROBOT_RADIUS_M
        self._free = np.flatnonzero(free)
        self._graph = self._connect(free, distance)
        self._routes = {}

    # places (n x 2) -> distance of each to the nearest box (m), 0 inside one
    def distance_to_boxes(self, places) -> np.ndarray:
        places = np.atleast_2d(places)[:, None]
        outside = np.maximum(np.maximum(self.boxes[:, :2] - places, places - self.boxes[:, 2:]), 0)
        return np.hypot(outside[..., 0], outside[..., 1]).min(axis=1)

    # which cells are free, and their distance to a box (m) -> graph with the cost of every move
    def _connect(self, free: np.ndarray, distance: np.ndarray):
        inflated = np.where(distance < INFLATION_M,
                            252 * np.exp(-COST_SCALING * (distance - ROBOT_RADIUS_M)), 0.0)
        cost = FREE_COST + COST_FACTOR * inflated
        width, height = self._size
        numbers = np.arange(width * height).reshape(height, width)
        starts, ends, costs = [], [], []
        for up, right in MOVES:
            start = numbers[:height - up, max(0, -right):width - max(0, right)].ravel()
            end = numbers[up:, max(0, right):width - max(0, -right)].ravel()
            both = free[start] & free[end]
            start, end = start[both], end[both]
            starts.append(start)
            ends.append(end)
            costs.append((cost[start] + cost[end]) / 2 * math.hypot(up, right))
        graph = coo_matrix(
            (np.concatenate(costs), (np.concatenate(starts), np.concatenate(ends))),
            shape=(len(free), len(free)))
        return graph.tocsr()

    # place in the map -> number of the nearest free cell
    def _cell(self, place) -> int:
        column, row = np.floor((np.asarray(place) - self._low) / CELL_M).astype(int)
        number = row * self._size[0] + column
        if 0 <= column < self._size[0] and 0 <= row < self._size[1]:
            at = np.searchsorted(self._free, number)
            if at < len(self._free) and self._free[at] == number:
                return number
        return self._free[np.argmin(((self._cells[self._free] - place) ** 2).sum(axis=1))]

    # goal place -> cost to go and next cell towards it, for every cell
    def _route(self, goal) -> tuple:
        cell = self._cell(goal)
        if cell not in self._routes:
            if len(self._routes) >= KEPT_ROUTES:
                self._routes.clear()
            self._routes[cell] = dijkstra(
                self._graph, directed=False, indices=cell, return_predecessors=True)
        return self._routes[cell]

    # place and goal place in the map -> path between them (n x 2), like Nav2's planner gives it
    # Raises ValueError if there is no way
    def plan(self, place, goal) -> np.ndarray:
        cost, following = self._route(goal)
        cell = self._cell(place)
        if not math.isfinite(cost[cell]):
            raise ValueError('there is no way to the goal')
        cells = [cell]
        while following[cells[-1]] >= 0:
            cells.append(following[cells[-1]])
        path = self._cells[cells]
        path[-1] = goal
        if len(path) > 6:
            smooth = uniform_filter1d(path, 5, axis=0, mode='nearest')
            smooth[0], smooth[-1] = path[0], path[-1]
            path = smooth
        return path

    # place and goal place -> way left as the planner sees it, where a metre in the open is 1
    def to_go(self, place, goal) -> float:
        return self._route(goal)[0][self._cell(place)] * CELL_M / FREE_COST

    # x, y, yaw of the robot -> range of every beam (m), without noise
    def scan(self, pose) -> np.ndarray:
        x, y, yaw = pose
        laser = np.array([x + LASER_AHEAD_M * math.cos(yaw), y + LASER_AHEAD_M * math.sin(yaw)])
        low, high = self.boxes[:, :2] - laser, self.boxes[:, 2:] - laser
        enter, leave = -np.inf, np.inf
        # A beam that runs along a side gives an infinite distance, which compares as it should
        with np.errstate(divide='ignore', invalid='ignore'):
            for axis, along in enumerate((np.cos(yaw + BEAMS), np.sin(yaw + BEAMS))):
                first = np.multiply.outer(low[:, axis], 1 / along)
                second = np.multiply.outer(high[:, axis], 1 / along)
                enter = np.maximum(enter, np.minimum(first, second))
                leave = np.minimum(leave, np.maximum(first, second))
        ranges = np.where((enter <= leave) & (leave > 0), np.maximum(enter, 0.0), LASER_MAX_M)
        return np.minimum(ranges.min(axis=0), LASER_MAX_M)


# scan (m) -> its points as seen by the robot (n x 2, m)
def laser_points(ranges: np.ndarray) -> np.ndarray:
    return np.stack([ranges * np.cos(BEAMS) + LASER_AHEAD_M, ranges * np.sin(BEAMS)], axis=1)


# scan (m), speed (m/s, rad/s), x, y, yaw moved since the scan (m, rad) -> speed that Nav2 allows
# With something closer than MONITOR_RADIUS_M all motion is blocked, also away from it
def slow_down(ranges: np.ndarray, speed: np.ndarray, moved) -> np.ndarray:
    points = to_robot(laser_points(ranges), moved)
    # Points further away than the robot gets in that time cannot matter
    reach = MONITOR_RADIUS_M + abs(speed[0]) * MONITOR_AHEAD_S
    points = points[np.hypot(*points.T) <= reach]
    times = np.arange(round(MONITOR_AHEAD_S / MONITOR_STEP_S) + 2) * MONITOR_STEP_S
    steps = MONITOR_STEP_S * speed[0] * np.stack(
        [np.cos(times * speed[1]), np.sin(times * speed[1])], axis=1)
    places = np.concatenate([np.zeros((1, 2)), np.cumsum(steps[:-1], axis=0)])
    close = ((points - places[:, None]) ** 2).sum(axis=2) < MONITOR_RADIUS_M ** 2
    hits = np.flatnonzero(close.sum(axis=1) >= MONITOR_POINTS)
    # Nav2 counts the time before the step that touches
    return speed * (times[max(hits[0] - 1, 0)] / MONITOR_AHEAD_S) if len(hits) else speed
