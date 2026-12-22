# Turns what the robot senses into the numbers the network sees, for training and driving alike

import math

import numpy as np

SCAN_BINS = 36
# Obstacles further away than this do not matter to the steering (m)
SCAN_LIMIT_M = 3.5
# The path is handed on as points this far apart, from beside the robot up to PATH_LENGTH_M ahead
PATH_STEP_M = 0.1
PATH_LENGTH_M = 1.5
PATH_POINTS = round(PATH_LENGTH_M / PATH_STEP_M) + 1
# Of these the network sees these ones, closer together near the robot
SEEN_POINTS = (0, 1, 2, 3, 4, 6, 8, 10, 15)
# An obstacle at this distance reads as 1, and one twice as far as 0.5 (m)
CLOSE_M = 0.2
# Inside this the network steers to the goal itself, and turns to the goal's heading (m)
NEAR_GOAL_M = 0.3
# Forward (m/s) and turning (rad/s), the limits Nav2 drives with too
MAX_SPEED = np.array([0.26, 1.82])

OBSERVATION_SIZE = SCAN_BINS + 2 * len(SEEN_POINTS) + 4


# laser ranges (m) starting straight ahead -> nearest range in each of SCAN_BINS sectors (m)
# Raises ValueError if there are fewer ranges than sectors
def bin_scan(ranges) -> np.ndarray:
    ranges = np.asarray(ranges, dtype=np.float32)
    if len(ranges) < SCAN_BINS:
        raise ValueError(f'a scan needs at least {SCAN_BINS} ranges, got {len(ranges)}')
    # Minus infinite is closer than the laser can measure, which is only the robot's own arm column
    ranges = np.where(np.isfinite(ranges), np.clip(ranges, 0.0, SCAN_LIMIT_M), SCAN_LIMIT_M)
    return np.array([sector.min() for sector in np.array_split(ranges, SCAN_BINS)])


# points in the map (n x 2) and the robot's x, y, yaw there -> the points as the robot sees them
def to_robot(points: np.ndarray, pose) -> np.ndarray:
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (np.asarray(points, dtype=float) - (x, y)) @ np.array([[c, -s], [s, c]])


# path in the map (n x 2) and the robot's x, y, yaw -> PATH_POINTS points ahead, seen by the robot
# Past the end of the path they stay on its last point; raises ValueError for an empty path
def path_ahead(path: np.ndarray, pose) -> np.ndarray:
    if len(path) == 0:
        raise ValueError('the path is empty')
    points = to_robot(path, pose)
    points = points[np.argmin(np.hypot(*points.T)):]
    along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(points, axis=0).T))])
    wanted = np.arange(PATH_POINTS) * PATH_STEP_M
    return np.stack([np.interp(wanted, along, points[:, i]) for i in (0, 1)], axis=1)


# goal x, y, yaw in the map and the robot's pose there -> the goal's x, y, yaw seen by the robot
def goal_ahead(goal, pose) -> np.ndarray:
    x, y = to_robot(np.array([goal[:2]]), pose)[0]
    return np.array([x, y, math.remainder(goal[2] - pose[2], 2 * math.pi)])


# sectors from bin_scan, points from path_ahead, goal from goal_ahead -> OBSERVATION_SIZE numbers
# The robot's own speed is left out, because a network that sees it just learns to repeat it
def observe(scan, path, goal) -> np.ndarray:
    distance = math.hypot(goal[0], goal[1])
    offset = np.asarray(goal[:2]) / max(distance, NEAR_GOAL_M)
    # The goal's heading only matters on the last stretch
    nearness = max(0.0, 1.0 - distance / NEAR_GOAL_M)
    heading = nearness * np.array([math.sin(goal[2]), math.cos(goal[2])])
    return np.concatenate([
        # As nearness, a centimetre counts for more beside a shelf than far away
        CLOSE_M / np.maximum(scan, CLOSE_M / 2),
        np.asarray(path)[list(SEEN_POINTS)].ravel() / PATH_LENGTH_M,
        offset, heading,
    ]).astype(np.float32)


# observation -> the same scene in a mirror, where left and right trade places
def mirrored(observation: np.ndarray) -> np.ndarray:
    flipped = observation.copy()
    flipped[..., :SCAN_BINS] = observation[..., SCAN_BINS - 1::-1]
    # y of each path point and of the goal, and the sine of the goal's heading
    sideways = list(range(SCAN_BINS + 1, SCAN_BINS + 2 * len(SEEN_POINTS) + 2, 2))
    flipped[..., sideways + [OBSERVATION_SIZE - 2]] *= -1.0
    return flipped
