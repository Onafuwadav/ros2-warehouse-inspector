# Collects what Nav2 and the robot publish into the inputs of the policy

# Subscribes: scan, plan, follow_path/_action/status, and TF of the robot, laser and odometry

import math
from typing import NamedTuple

from action_msgs.msg import GoalStatus, GoalStatusArray
from inspector_learning.observation import bin_scan, goal_ahead, path_ahead
from nav_msgs.msg import Path
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

FOLLOWING = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)


# Everything observe() needs, all as seen by the robot
class Inputs(NamedTuple):
    scan: np.ndarray
    path: np.ndarray
    goal: np.ndarray


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class NavInputs:

    # A laser scan or robot position older than max_age_s (s) counts as missing
    def __init__(self, node: Node, max_age_s: float):
        self._node = node
        self._max_age_s = max_age_s
        self._scan = self._plan = self._path = None
        self._following = False
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, node)
        node.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        node.create_subscription(Path, 'plan', self._on_plan, 10)
        node.create_subscription(
            GoalStatusArray, 'follow_path/_action/status', self._on_status,
            qos_profile_action_status_default)

    # True while Nav2 has its controller follow a path, so not while it recovers or stands
    @property
    def following(self) -> bool:
        return self._following

    def _on_scan(self, msg: LaserScan):
        self._scan = msg

    def _on_plan(self, msg: Path):
        if msg.poses:
            self._plan = msg
            self._path = np.array([(p.pose.position.x, p.pose.position.y) for p in msg.poses])

    def _on_status(self, msg: GoalStatusArray):
        self._following = any(s.status in FOLLOWING for s in msg.status_list)

    def _age(self, stamp) -> float:
        return (self._node.get_clock().now() - Time.from_msg(stamp)).nanoseconds * 1e-9

    # -> Inputs, or the reason why there are none right now
    # Raises ValueError if the laser scan has too few ranges
    def read(self) -> Inputs | str:
        if self._scan is None or self._age(self._scan.header.stamp) > self._max_age_s:
            return 'no recent laser scan'
        if self._plan is None:
            return 'no path yet'
        try:
            tf = self._tf.lookup_transform(
                self._plan.header.frame_id, 'base_footprint', Time())
        except TransformException as e:
            return f'no robot position: {e}'
        # The newest position known can still be an old one
        if self._age(tf.header.stamp) > self._max_age_s:
            return 'no recent robot position'
        position = tf.transform.translation
        pose = (position.x, position.y, yaw_of(tf.transform.rotation))
        end = self._plan.poses[-1].pose
        return Inputs(
            scan=bin_scan(self._scan.ranges),
            path=path_ahead(self._path, pose),
            goal=goal_ahead((end.position.x, end.position.y, yaw_of(end.orientation)), pose))

    # -> points of the last laser scan as the robot sees them now (n x 2, m), or why there are none
    # Does not check how old the scan is, which read() does
    def points(self) -> np.ndarray | str:
        scan = self._scan
        if scan is None:
            return 'no recent laser scan'
        try:
            newest = Time.from_msg(self._tf.lookup_transform(
                'odom', 'base_footprint', Time()).header.stamp)
            # A scan can arrive before the position that belongs to it
            scanned = min(Time.from_msg(scan.header.stamp), newest)
            tf = self._tf.lookup_transform_full(
                'base_footprint', newest, scan.header.frame_id, scanned, 'odom')
        except TransformException as e:
            return f'no laser position: {e}'
        ranges = np.asarray(scan.ranges, dtype=float)
        angles = (scan.angle_min + scan.angle_increment * np.arange(len(ranges))
                  + yaw_of(tf.transform.rotation))
        # As in Nav2's collision monitor
        hit = (ranges >= scan.range_min) & (ranges <= scan.range_max)
        around = ranges[hit, None] * np.stack([np.cos(angles[hit]), np.sin(angles[hit])], axis=1)
        return around + (tf.transform.translation.x, tf.transform.translation.y)
