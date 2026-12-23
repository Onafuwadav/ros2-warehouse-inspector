# Changes a command that would take the robot so close to something that it could get stuck there

# Nav2's collision monitor sees the robot as a circle, and blocks all motion, even backing away,
# once enough points of the laser are inside it. None of Nav2's recoveries gets it out of there

import itertools

from inspector_learning.observation import MAX_SPEED
from inspector_learning.policy import limit_change
import numpy as np

# Number of those points, and radius of that circle around base_footprint (m)
MONITOR_POINTS = 6
MONITOR_RADIUS_M = 0.23
# Middle of the robot's body, whose rear corners stick out of the circle (m)
BODY_MIDDLE_M = np.array([-0.064, 0.0])
# Half the length of the body, and half its width with the wheels (m)
HALF_BODY_M = np.array([0.1325, 0.153])
# Least room to keep around both of them (m)
KEEP_M = 0.04
# A command that leaves this much less room than the best one still counts as equally good (m)
SAME_ROOM_M = 0.005
# Time until a command reaches the wheels, for how long its way is followed then, and in steps (s)
DELAY_S = 0.2
AHEAD_S = 0.8
STEP_S = 0.1
# Commands to choose from instead of the wanted one (m/s, rad/s)
CHOICES = MAX_SPEED * np.array(list(itertools.product(
    (1.0, 0.5, 0.0, -0.5), np.linspace(-1.0, 1.0, 17))))


# commands (n x 2) and the last one sent (m/s, rad/s), and the largest change of each per second
# -> x, y (m) and yaw (rad) on the way of each command (steps x n x 3), seen by the robot now
def poses_ahead(commands: np.ndarray, last: np.ndarray, max_accel) -> np.ndarray:
    pose = np.zeros((len(commands), 3))
    speed = np.broadcast_to(last, commands.shape)
    poses = []
    for step in range(round((DELAY_S + AHEAD_S) / STEP_S)):
        before = speed
        if step >= round(DELAY_S / STEP_S):
            speed = limit_change(commands, before, max_accel, STEP_S)
        forward, turning = ((before + speed) / 2.0).T
        yaw = pose[:, 2] + turning * STEP_S / 2.0
        pose = pose + STEP_S * np.stack(
            [forward * np.cos(yaw), forward * np.sin(yaw), turning], axis=1)
        poses.append(pose)
    return np.array(poses)


# points around the robot (k x 2, m) and poses (n x 3; m, rad) -> room around it in each pose (m)
def room_at(points: np.ndarray, poses: np.ndarray) -> np.ndarray:
    if len(points) < MONITOR_POINTS:
        return np.full(len(poses), np.inf)
    away = points[None] - poses[:, None, :2]
    cos, sin = np.cos(poses[:, 2:]), np.sin(poses[:, 2:])
    seen = np.stack([cos * away[..., 0] + sin * away[..., 1],
                     cos * away[..., 1] - sin * away[..., 0]], axis=2)
    outside = np.maximum(np.abs(seen - BODY_MIDDLE_M) - HALF_BODY_M, 0.0)
    room = np.minimum(
        np.linalg.norm(outside, axis=2), np.linalg.norm(seen, axis=2) - MONITOR_RADIUS_M)
    # Fewer points than that can be noise, and do not block the robot
    return np.partition(room, MONITOR_POINTS - 1, axis=1)[:, MONITOR_POINTS - 1]


# points and commands as above -> least room on the way of each command, and room at its end (m)
def room_kept(points: np.ndarray, commands: np.ndarray, last, max_accel) -> np.ndarray:
    # Every other step is close enough
    ways = poses_ahead(commands, last, max_accel)[1::2]
    room = room_at(points, ways.reshape(-1, 3)).reshape(len(ways), -1)
    return np.array([room.min(axis=0), room[-1]])


# points of the laser as the robot sees them now (k x 2, m), wanted and last command, max_accel
# -> the command nearest to the wanted one that keeps KEEP_M of room, or about the most there is
def keep_clear(points: np.ndarray, wanted: np.ndarray, last, max_accel) -> np.ndarray:
    # Anything beyond the reach of the rear corners does not matter
    corner = np.linalg.norm(np.abs(BODY_MIDDLE_M) + HALF_BODY_M)
    reach = MAX_SPEED[0] * (DELAY_S + AHEAD_S) + corner + KEEP_M
    near = points[np.linalg.norm(points, axis=1) < reach]
    if room_kept(near, wanted[None], last, max_accel).min() >= KEEP_M:
        return wanted
    commands = np.vstack([wanted, CHOICES])
    good = np.full(len(commands), True)
    # The way comes first, but a robot that is too close already can only improve where it ends
    for room in room_kept(near, commands, last, max_accel):
        good &= room >= min(KEEP_M, room[good].max() - SAME_ROOM_M)
    change = np.linalg.norm((commands - wanted) / MAX_SPEED, axis=1)
    return commands[np.where(good, change, np.inf).argmin()]
