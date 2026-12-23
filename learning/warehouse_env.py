# Gymnasium environment in which a robot learns to drive between the shelves of the warehouse

# One episode is one drive to a goal, with the observation and speeds that policy_node uses

import math
from typing import NamedTuple

from demo_files import CONFIG_DIR, POLICY_CONFIG
import gymnasium
from inspector_learning.keep_clear import keep_clear
from inspector_learning.observation import (
    bin_scan, goal_ahead, MAX_SPEED, OBSERVATION_SIZE, observe, path_ahead, to_robot)
from inspector_learning.policy import limit_change
import numpy as np
from warehouse_sim import LASER_NOISE_M, laser_points, ROBOT_RADIUS_M, slow_down, Warehouse
import yaml

STEP_S = 0.1
# Every so many steps there is a new laser scan, and a new path
SCAN_STEPS = 2
PLAN_STEPS = 10
# Longest drive, which then ends without having arrived (s), the longest way takes almost 70 s
TIME_LIMIT_S = 90.0
# A drive has failed when the robot stays where it is for this long (s), so within MOVED of a pose
STUCK_S = 5.0
# Metres and radians
MOVED = np.array([0.02, 0.02, 0.1])
# When Nav2 calls a goal reached (m, rad)
GOAL_M = 0.05
GOAL_RAD = 0.25
# Kinds of drives: to the other side of the shelves, mostly through a gap, or between any two
CROSSING_SHARE = 0.5
SHELVES_SHARE = 0.3
# Room around the goal of all other drives, and around the start of most of them (m)
CLEARANCE_M = 0.35
# Share of all drives that start right beside something, to learn how to get out of there
TIGHT_SHARE = 0.15
# Room around the robot's middle there, any closer the collision monitor may never let it go (m)
TIGHT_M = (0.26, 0.3)
# Share of all drives that start this close to the goal (m), to learn how to end a drive
NEAR_SHARE = 0.1
NEAR_M = 0.3
# Share of all drives that start on the way to somewhere else, like when Nav2 changes its mind
REROUTED_SHARE = 0.2
# Spread of the start around that way, and its distance to the nearest box (m)
REROUTED_SPREAD_M = 0.15
REROUTED_M = (TIGHT_M[0], 0.45)
# Spread of the start around a shelf's waypoint (m, rad)
START_SPREAD = np.array([0.05, 0.05, 0.15])
# Largest spread (standard deviation) of the error in the robot's own x and y, drawn for each drive
POSITION_ERROR_M = 0.05
HEADING_ERROR_RAD = 0.02
# Time at top speed in which the error becomes another one, it stays while the robot stands (s)
ERROR_TIME_S = 5.0
# Most steps between a command and the wheels, which stands for all that is late on the robot
MAX_DELAY_STEPS = 4

# What the robot earns for metres nearer and for the goal, and pays for touching or being stuck
PROGRESS_REWARD = 1.0
GOAL_REWARD = 2.0
FAILURE_COST = 10.0
# Cost of every step, and of being closer to a box than ROOM_M, most when it touches
TIME_COST = 0.02
ROOM_COST = 0.2
ROOM_M = 0.12
# Cost of changing the turning speed all the way
TURN_CHANGE_COST = 0.02


# start and goal of a drive as x, y, yaw in the map (m, rad), and what goes wrong on the way
class Drive(NamedTuple):
    start: np.ndarray
    goal: np.ndarray
    position_error_m: float
    delay_steps: int


class WarehouseEnv(gymnasium.Env):

    metadata = {'render_modes': []}

    # position_error_m: the same spread for every drive, instead of up to POSITION_ERROR_M
    # crossings: only drives to the other side of the shelves
    def __init__(self, position_error_m: float | None = None, crossings: bool = False):
        self.observation_space = gymnasium.spaces.Box(
            -np.inf, np.inf, (OBSERVATION_SIZE,), np.float32)
        self.action_space = gymnasium.spaces.Box(-1.0, 1.0, (2,), np.float32)
        self._position_error_m = position_error_m
        self._crossings = crossings
        self._warehouse = Warehouse()
        waypoints = yaml.safe_load(
            (CONFIG_DIR / 'inspection_waypoints.yaml').read_text())['waypoints']
        self._stops = {side: np.array([[w['x'], w['y'], w['yaw']] for w in waypoints
                                       if w['side'] == side]) for side in ('aisle', 'wall')}
        settings = yaml.safe_load(POLICY_CONFIG.read_text())['policy_node']['ros__parameters']
        self._max_accel = np.array(settings['max_accel'])

    # least and largest distance to the nearest box (m) -> place there with any heading
    def _draw_place(self, least_m: float, largest_m: float = math.inf) -> np.ndarray:
        boxes = self._warehouse.boxes
        low, high = boxes[:, :2].min(axis=0), boxes[:, 2:].max(axis=0)
        while True:
            place = self.np_random.uniform(low, high)
            if least_m <= self._warehouse.distance_to_boxes(place)[0] <= largest_m:
                return np.array([*place, self.np_random.uniform(-math.pi, math.pi)])

    # goal as x, y, yaw -> place beside it with any heading
    def _draw_near(self, goal: np.ndarray) -> np.ndarray:
        while True:
            place = goal[:2] + self.np_random.uniform(-NEAR_M, NEAR_M, 2)
            if self._warehouse.distance_to_boxes(place)[0] >= TIGHT_M[0]:
                return np.array([*place, self.np_random.uniform(-math.pi, math.pi)])

    # -> place close to a shelf on a way to its other side, with any heading
    def _draw_rerouted(self) -> np.ndarray:
        way = self._warehouse.plan(*(self.np_random.choice(self._stops[side])[:2]
                                     for side in ('aisle', 'wall')))
        while True:
            place = self.np_random.choice(way) + self.np_random.uniform(
                -REROUTED_SPREAD_M, REROUTED_SPREAD_M, 2)
            if REROUTED_M[0] <= self._warehouse.distance_to_boxes(place)[0] <= REROUTED_M[1]:
                return np.array([*place, self.np_random.uniform(-math.pi, math.pi)])

    # -> random drive of one of the kinds above
    def _draw_drive(self) -> Drive:
        kind = 0.0 if self._crossings else self.np_random.random()
        if kind < CROSSING_SHARE + SHELVES_SHARE:
            sides = ['aisle', 'wall']
            self.np_random.shuffle(sides)
            if kind >= CROSSING_SHARE:
                sides[1] = self.np_random.choice(sides)
            start, goal = (self.np_random.choice(self._stops[side]) for side in sides)
            start = start + self.np_random.uniform(-START_SPREAD, START_SPREAD)
        else:
            start, goal = self._draw_place(CLEARANCE_M), self._draw_place(CLEARANCE_M)
        other = 1.0 if self._crossings else self.np_random.random()
        if other < TIGHT_SHARE:
            start = self._draw_place(*TIGHT_M)
        elif other < TIGHT_SHARE + NEAR_SHARE:
            start = self._draw_near(goal)
        elif other < TIGHT_SHARE + NEAR_SHARE + REROUTED_SHARE:
            start = self._draw_rerouted()
        error = self._position_error_m
        if error is None:
            error = self.np_random.uniform(0.0, POSITION_ERROR_M)
        return Drive(start, goal, error, int(self.np_random.integers(MAX_DELAY_STEPS + 1)))

    # seed of the drives from here on, or None -> observation at the start of a new drive
    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.drive = self._draw_drive()
        self._pose = self.drive.start.copy()
        self._error_spread = np.array([self.drive.position_error_m] * 2 + [HEADING_ERROR_RAD])
        self._error = self.np_random.normal(0.0, self._error_spread)
        self._speed = np.zeros(2)
        self._commands = [np.zeros(2)] * self.drive.delay_steps
        self._turn = 0.0
        self._steps = self._still_steps = 0
        self._stood_at = self._pose.copy()
        self._at_goal = False
        self._least_room = math.inf
        self._sense()
        self._to_go = self._warehouse.to_go(self._pose[:2], self.drive.goal[:2])
        return self._observe(), {}

    # Updates the scan, the path and where the robot believes it is, as often as Nav2 does
    def _sense(self):
        self._believed = self._pose + self._error
        if self._steps % SCAN_STEPS == 0:
            self._scan_pose = self._pose.copy()
            ranges = self._warehouse.scan(self._pose)
            self._ranges = ranges + self.np_random.normal(0.0, LASER_NOISE_M, len(ranges))
            self._sectors = bin_scan(self._ranges)
        if self._steps % PLAN_STEPS == 0:
            self._path = self._warehouse.plan(self._believed[:2], self.drive.goal[:2])
            # Nav2's goal checker starts over with every new path
            self._at_goal = False
        self._goal = goal_ahead(self.drive.goal, self._believed)

    def _observe(self) -> np.ndarray:
        return observe(self._sectors, path_ahead(self._path, self._believed), self._goal)

    # speed of the wheels (m/s, rad/s) -> moves the robot, which changes its position error too
    def _move(self, speed: np.ndarray):
        middle = self._pose[2] + speed[1] * STEP_S / 2
        self._pose += STEP_S * np.array(
            [speed[0] * math.cos(middle), speed[0] * math.sin(middle), speed[1]])
        # Wanders around zero and keeps its spread
        kept = 1.0 - np.abs(speed / MAX_SPEED).max() * STEP_S / ERROR_TIME_S
        self._error = kept * self._error + self.np_random.normal(
            0.0, self._error_spread * math.sqrt(1.0 - kept ** 2))

    # forward and turning speed as a share of MAX_SPEED -> what Gymnasium asks for, one step later
    def step(self, action):
        action = np.clip(np.asarray(action, dtype=float), -1.0, 1.0)
        moved = goal_ahead(self._pose, self._scan_pose)
        # The same rule and limits as in policy_node
        wanted = keep_clear(to_robot(laser_points(self._ranges), moved), action * MAX_SPEED,
                            self._speed, self._max_accel)
        self._speed = limit_change(wanted, self._speed, self._max_accel, STEP_S)
        self._commands.append(self._speed)
        self._move(slow_down(self._ranges, self._commands.pop(0), moved))
        self._steps += 1
        self._still_steps += 1
        if (np.abs(self._pose - self._stood_at) > MOVED).any():
            self._stood_at, self._still_steps = self._pose.copy(), 0
        self._sense()

        room = self._warehouse.distance_to_boxes(self._pose[:2])[0] - ROBOT_RADIUS_M
        self._least_room = min(self._least_room, room)
        to_go = self._warehouse.to_go(self._pose[:2], self.drive.goal[:2])
        # Like Nav2, which until the next path does not ask for the place again
        self._at_goal |= math.hypot(*self._goal[:2]) < GOAL_M
        reached = self._at_goal and abs(self._goal[2]) < GOAL_RAD
        failed = room <= 0.0 or self._still_steps * STEP_S >= STUCK_S - 1e-9
        reward = (
            PROGRESS_REWARD * (self._to_go - to_go) - TIME_COST
            - ROOM_COST * max(0.0, 1.0 - max(room, 0.0) / ROOM_M) ** 2
            - TURN_CHANGE_COST * abs(action[1] - self._turn) / 2
            + GOAL_REWARD * reached - FAILURE_COST * failed)
        self._to_go, self._turn = to_go, action[1]
        over = self._steps * STEP_S >= TIME_LIMIT_S - 1e-9
        info = {'is_success': bool(reached and not failed), 'time_s': self._steps * STEP_S,
                'least_room_m': float(self._least_room)}
        return self._observe(), float(reward), bool(reached or failed), over, info
