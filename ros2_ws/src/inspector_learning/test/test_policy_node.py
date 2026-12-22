# Unit tests for policy_node: who drives when, and when it stops

import math
import pathlib

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from inspector_learning.nav_inputs import yaw_of
from inspector_learning.policy_node import PolicyNode
from nav_msgs.msg import Path
import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan

MODEL = str(pathlib.Path(__file__).resolve().parents[1] / 'models' / 'imitation.onnx')


# Node with a network that always wants half speed ahead, and a list of what it publishes
@pytest.fixture
def node():
    rclpy.init()
    node = PolicyNode(parameter_overrides=[Parameter('model', value=MODEL)])
    node.sent = []
    node._pub.publish = lambda msg: node.sent.append((msg.linear.x, msg.angular.z))
    node.asked = []

    def act(observation):
        node.asked.append(observation)
        return np.array([0.13, 0.0])
    node._policy.act = act
    # The tests call _drive themselves, and allow for a full change of speed each time
    node._max_accel = np.array([1e9, 1e9])
    yield node
    node.destroy_node()
    rclpy.shutdown()


def set_following(node, *statuses):
    node._inputs._on_status(GoalStatusArray(
        status_list=[GoalStatus(status=status) for status in statuses]))


# Hands the node everything it needs, with a laser scan age_s old
def feed(node, age_s=0.0):
    stamp = (node.get_clock().now() - rclpy.duration.Duration(seconds=age_s)).to_msg()
    scan = LaserScan(ranges=[1.0] * 360)
    scan.header.stamp = stamp
    path = Path()
    path.header.frame_id = 'map'
    for i in range(41):
        pose = PoseStamped()
        pose.pose.position.x = 0.05 * i
        path.poses.append(pose)
    tf = TransformStamped()
    tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, 'map', 'base_footprint'
    tf.transform.rotation.w = 1.0
    node._inputs._on_scan(scan)
    node._inputs._on_plan(path)
    node._inputs._tf.set_transform(tf, 'test')


def twist(x):
    msg = Twist()
    msg.linear.x = x
    return msg


def test_network_drives_while_nav2_follows_a_path(node):
    set_following(node, GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_EXECUTING)
    feed(node)
    node._drive()
    assert node.sent == [pytest.approx((0.13, 0.0))]
    # Nav2's own command is ignored meanwhile
    node._on_nav2_command(twist(-0.05))
    assert len(node.sent) == 1
    seen = node.asked[0]
    assert seen[:36] == pytest.approx(0.2)
    # 1.5 m along the path is straight ahead, the goal is far
    assert seen[52:] == pytest.approx([1.0, 0.0, 1.0, 0.0, 0.0, 0.0])


@pytest.mark.parametrize('statuses', [(), (GoalStatus.STATUS_ABORTED,)])
def test_nav2_drives_during_recoveries(node, statuses):
    set_following(node, *statuses)
    feed(node)
    node._drive()
    assert node.sent == []
    node._on_nav2_command(twist(-0.05))
    assert node.sent == [(-0.05, 0.0)]


def test_old_or_missing_inputs_stop_the_robot(node):
    set_following(node, GoalStatus.STATUS_EXECUTING)
    node._drive()
    feed(node, age_s=5.0)
    node._drive()
    assert node.sent == [(0.0, 0.0)] * 2
    assert node.asked == []
    feed(node)
    # An empty path keeps the last one, since Nav2 is about to give up by itself
    node._inputs._on_plan(Path())
    node._drive()
    assert node.sent[-1] == pytest.approx((0.13, 0.0))


def test_refused_observation_stops_the_robot(node):
    def refuse(observation):
        raise ValueError('not finite')
    node._policy.act = refuse
    set_following(node, GoalStatus.STATUS_EXECUTING)
    feed(node)
    node._drive()
    assert node.sent == [(0.0, 0.0)]


def test_speed_builds_up_within_the_limit(node):
    node._max_accel = np.array([1.0, 1.0])
    set_following(node, GoalStatus.STATUS_EXECUTING)
    feed(node)
    node._last_time = node.get_clock().now() - rclpy.duration.Duration(seconds=0.05)
    node._drive()
    # At least the 0.05 m/s of 0.05 s, and less than the 0.13 m/s the network wants
    assert 0.05 <= node.sent[0][0] < 0.13


@pytest.mark.parametrize('params', [
    {'rate_hz': 0.0}, {'max_input_age_s': 0.0}, {'max_accel': [1.0]}, {'max_accel': [1.0, -1.0]}])
def test_bad_settings_stop_the_node(params):
    rclpy.init()
    try:
        with pytest.raises(ValueError):
            PolicyNode(parameter_overrides=[
                Parameter('model', value=MODEL), *[Parameter(k, value=v)
                                                   for k, v in params.items()]])
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize('yaw', [0.0, 1.0, -3.0])
def test_yaw_of(yaw):
    pose = PoseStamped().pose
    pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    assert yaw_of(pose.orientation) == pytest.approx(yaw)
