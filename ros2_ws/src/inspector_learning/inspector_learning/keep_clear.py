# Changes a command that would take the robot so close to something that it could get stuck there

# Nav2's collision monitor sees the robot as a circle, and blocks all motion, even backing away,
# once POINTS points of the laser are inside it. None of Nav2's recoveries gets it out of there

import itertools

from inspector_learning.observation import MAX_SPEED
import numpy as np

POINTS = 6
# Radius of that circle around base_footprint (m)
CIRCLE_M = 0.23
# Middle of the robot's body, whose rear corners stick out of the circle, and half its size (m)
BODY_MIDDLE_M = np.array([-0.064, 0.0])
HALF_BODY_M = np.array([0.1325, 0.153])
# Least room to keep around both of them (m)
KEEP_M = 0.04
# When the room is checked on the way ahead (s)
AHEAD_S = np.array([0.2, 0.4, 0.6, 0.8])
# Commands to choose from instead of the wanted one (m/s, rad/s)
CHOICES = MAX_SPEED * np.array(list(itertools.product(
    (1.0, 0.5, 0.0, -0.5), np.linspace(-1.0, 1.0, 9))))


# commands (n x 2) and time (s) -> x, y (m) and yaw (rad) after that time, seen by the robot now
def poses_after(speeds: np.ndarray, time_s: float) -> np.ndarray:
    turned = speeds[:, 1] * time_s
    # Length of the straight line to the end of the arc, which leads off at half the turn
    line = speeds[:, 0] * time_s * np.sinc(turned / (2.0 * np.pi))
    return np.stack([line * np.cos(turned / 2.0), line * np.sin(turned / 2.0), turned], axis=1)


# points around the robot (m x 2) and poses (n x 3) -> room that the robot has in each pose (m)
def room_at(points: np.ndarray, poses: np.ndarray) -> np.ndarray:
    if len(points) < POINTS:
        return np.full(len(poses), np.inf)
    away = points[None] - poses[:, None, :2]
    cos, sin = np.cos(poses[:, 2:]), np.sin(poses[:, 2:])
    seen = np.stack([cos * away[..., 0] + sin * away[..., 1],
                     cos * away[..., 1] - sin * away[..., 0]], axis=2)
    outside = np.maximum(np.abs(seen - BODY_MIDDLE_M) - HALF_BODY_M, 0.0)
    room = np.minimum(np.linalg.norm(outside, axis=2), np.linalg.norm(seen, axis=2) - CIRCLE_M)
    # Fewer points than that can be noise, and do not block the robot
    return np.partition(room, POINTS - 1, axis=1)[:, POINTS - 1]


# points around the robot (m x 2) and commands (n x 2) -> least room on the way of each (m)
def room_kept(points: np.ndarray, speeds: np.ndarray) -> np.ndarray:
    return np.min([room_at(points, poses_after(speeds, time_s)) for time_s in AHEAD_S], axis=0)


# points of the laser as seen by the robot (n x 2) and wanted command -> the command nearest to it
# that keeps KEEP_M of room, or the one that keeps the most if none does
def keep_clear(points: np.ndarray, wanted: np.ndarray) -> np.ndarray:
    # Anything beyond the reach of the rear corners does not matter
    corner = np.linalg.norm(np.abs(BODY_MIDDLE_M) + HALF_BODY_M)
    reach = MAX_SPEED[0] * AHEAD_S[-1] + corner + KEEP_M
    near = points[np.linalg.norm(points, axis=1) < reach]
    if room_kept(near, wanted[None])[0] >= KEEP_M:
        return wanted
    kept = room_kept(near, CHOICES)
    if kept.max() < KEEP_M:
        return CHOICES[kept.argmax()]
    change = np.linalg.norm((CHOICES - wanted) / MAX_SPEED, axis=1)
    return CHOICES[np.where(kept >= KEEP_M, change, np.inf).argmin()]
