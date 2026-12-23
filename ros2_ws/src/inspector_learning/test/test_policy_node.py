# Unit tests for policy_node: who drives when, and when it stops

import math
import os
import pathlib
import signal
import types

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from inspector_learning import policy_node
from inspector_learning.nav_inputs import yaw_of
from inspector_learning.policy_node import PolicyNode
from nav_msgs.msg import Path
import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import LaserScan

MODEL = str(pathlib.Path(__file__).resolve().parents[1] / 'models' / 'reinforcement.onnx')


# Node with a network that always wants half speed ahead, and a list of what it publishes
# Its clock stands still until a test moves time_s
@pytest.fixture
def node():
    rclpy.init()
    node = PolicyNode(parameter_overrides=[Parameter('model', value=MODEL)])
    node.time_s = 100.0
    node.get_clock = lambda: types.SimpleNamespace(now=lambda: Time(
        nanoseconds=round(node.time_s * 1e9), clock_type=rclpy.clock.ClockType.ROS_TIME))
    node._last_time = node._nav2_time = Time(
        nanoseconds=0, clock_type=rclpy.clock.ClockType.ROS_TIME)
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


# frames, and where the second one is in the first (m, rad) -> transform without a time
def transform(parent, child, x=0.0, yaw=0.0):
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = parent, child
    tf.transform.translation.x = x
    tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return tf


# Hands the node everything it needs, with a laser scan and robot position this old (s)
def feed(node, scan_age_s=0.0, position_age_s=0.0):
    def stamp(age_s):
        return (node.get_clock().now() - rclpy.duration.Duration(seconds=age_s)).to_msg()
    node._nav2_time = node.get_clock().now()
    scan = LaserScan(
        ranges=[1.0] * 360, angle_increment=math.radians(1.0), range_min=0.12, range_max=20.0)
    scan.header.stamp, scan.header.frame_id = stamp(scan_age_s), 'base_scan'
    path = Path()
    path.header.frame_id = 'map'
    for i in range(41):
        pose = PoseStamped()
        pose.pose.position.x = 0.05 * i
        path.poses.append(pose)
    tf = transform('odom', 'base_footprint')
    tf.header.stamp = stamp(position_age_s)
    node._inputs._on_scan(scan)
    node._inputs._on_plan(path)
    node._inputs._tf.set_transform(tf, 'test')
    # The laser looks backwards from 10 cm behind the robot's middle
    node._inputs._tf.set_transform_static(
        transform('base_footprint', 'base_scan', -0.1, yaw=math.pi), 'test')
    node._inputs._tf.set_transform_static(transform('map', 'odom'), 'test')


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


def test_laser_points_are_those_around_the_robot(node):
    assert node._inputs.points() == 'no recent laser scan'
    feed(node)
    node._inputs._scan.ranges = [2.0, math.inf, -math.inf, math.nan, 0.0, 20.5] + [1.0] * 354
    node._inputs._scan.angle_min = math.pi / 2
    points = node._inputs.points()
    assert len(points) == 355
    # The first beam goes to the left of the laser, which is the right of the robot
    assert points[0] == pytest.approx((-0.1, -2.0))
    assert points[85] == pytest.approx((0.9, 0.0))
    node._inputs._scan.header.frame_id = 'elsewhere'
    assert 'no laser position' in node._inputs.points()


# The robot drove 5 cm and turned a quarter to the left after the scan
def test_laser_points_move_with_the_robot(node):
    feed(node, position_age_s=0.2)
    node._inputs._scan.header.stamp = (
        node.get_clock().now() - rclpy.duration.Duration(seconds=0.2)).to_msg()
    moved = transform('odom', 'base_footprint', 0.05, yaw=math.pi / 2)
    moved.header.stamp = node.get_clock().now().to_msg()
    node._inputs._tf.set_transform(moved, 'test')
    # It was 90 cm ahead, and is now 85 cm to the right
    assert node._inputs.points()[180] == pytest.approx((0.0, -0.85), abs=1e-6)


# Such a scan is taken as one from the last position known
def test_scan_newer_than_the_position_is_used(node):
    feed(node, position_age_s=0.05)
    assert node._inputs.points()[180] == pytest.approx((0.9, 0.0), abs=1e-6)


def test_network_cannot_drive_the_robot_into_a_wall(node):
    # Changes of speed take their time here, as on the robot
    node._max_accel = np.array([2.5, 3.2])
    set_following(node, GoalStatus.STATUS_EXECUTING)
    feed(node)
    ahead = [math.cos(math.radians(degrees - 180)) for degrees in range(360)]
    # A wall 25 cm ahead of the robot's middle
    node._inputs._scan.ranges = [
        0.35 / cos if cos > 0.2 else math.inf for cos in ahead]
    node._drive()
    assert node.asked and node.sent[0][0] < 0.0


def test_rule_gets_the_last_command_and_the_limits(node, monkeypatch):
    node._max_accel = np.array([1.0, 1.0])
    seen = []

    def record(points, wanted, last, max_accel):
        seen.append((len(points), tuple(wanted), tuple(last), tuple(max_accel)))
        return wanted
    monkeypatch.setattr(policy_node, 'keep_clear', record)
    set_following(node, GoalStatus.STATUS_EXECUTING)
    feed(node)
    for _ in range(2):
        node._drive()
        node.time_s += 0.02
    assert node.sent[0][0] == pytest.approx(0.1)
    assert seen == [(360, (0.13, 0.0), last, (1.0, 1.0)) for last in ((0.0, 0.0), node.sent[0])]


@pytest.mark.parametrize('statuses', [(), (GoalStatus.STATUS_ABORTED,)])
def test_nav2_drives_during_recoveries(node, statuses):
    set_following(node, *statuses)
    feed(node)
    node._drive()
    assert node.sent == []
    node._on_nav2_command(twist(-0.05))
    assert node.sent == [(-0.05, 0.0)]


@pytest.mark.parametrize('change, reason', [
    (lambda node: setattr(node._inputs, '_scan', None), 'no recent laser scan'),
    (lambda node: setattr(node._inputs, '_plan', None), 'no path yet'),
    (lambda node: node._inputs._tf.clear(), 'no robot position'),
    (lambda node: feed(node, scan_age_s=5.0), 'no recent laser scan'),
    (lambda node: feed(node, position_age_s=5.0), 'no recent robot position')])
def test_old_or_missing_inputs_stop_the_robot(node, change, reason):
    set_following(node, GoalStatus.STATUS_EXECUTING)
    feed(node)
    if 'recent robot' in reason:
        # The buffer would go on with the newer position from before
        node._inputs._tf.clear()
    change(node)
    assert reason in node._inputs.read()
    node._drive()
    assert node.sent == [(0.0, 0.0)]
    assert node.asked == []


def test_unknown_place_of_the_laser_stops_the_robot(node):
    set_following(node, GoalStatus.STATUS_EXECUTING)
    feed(node)
    node._inputs._scan.header.frame_id = 'elsewhere'
    assert not isinstance(node._inputs.read(), str)
    node._drive()
    assert node.sent == [(0.0, 0.0)]
    assert node.asked == []


def test_empty_path_keeps_the_last_one(node):
    set_following(node, GoalStatus.STATUS_EXECUTING)
    feed(node)
    # Nav2 is about to give up by itself then
    node._inputs._on_plan(Path())
    node._drive()
    assert node.sent[-1] == pytest.approx((0.13, 0.0))


# A laser scan that does not fit must not end the node, because the robot would drive on
def test_short_scan_stops_the_robot(node):
    set_following(node, GoalStatus.STATUS_EXECUTING)
    feed(node)
    node._inputs._scan.ranges = [1.0] * 10
    node._drive()
    assert node.sent == [(0.0, 0.0)]


def test_robot_stops_when_nav2s_controller_goes_silent(node):
    set_following(node, GoalStatus.STATUS_EXECUTING)
    for silence_s, driving in ((0.9, True), (1.1, False)):
        feed(node)
        node._nav2_time -= rclpy.duration.Duration(seconds=silence_s)
        node._drive()
        assert (node.sent[-1] != (0.0, 0.0)) == driving


def test_only_nav2s_controller_shows_that_it_is_alive(node):
    set_following(node, GoalStatus.STATUS_EXECUTING)
    feed(node)
    alive = node._nav2_time
    node.time_s += 0.5
    node._on_nav2_command(twist(0.1))
    assert node._nav2_time == alive
    node._on_controller_command(twist(0.1))
    assert (node._nav2_time - alive).nanoseconds == pytest.approx(0.5e9)


def test_silence_before_a_path_does_not_count(node):
    set_following(node)
    node._drive()
    set_following(node, GoalStatus.STATUS_ACCEPTED)
    nav2_time = node._nav2_time
    feed(node)
    node._nav2_time = nav2_time
    node._drive()
    assert node.sent == [pytest.approx((0.13, 0.0))]


def test_command_that_is_not_finite_stops_the_robot(node):
    set_following(node)
    node._on_nav2_command(twist(math.nan))
    assert node.sent == [(0.0, 0.0)]
    # And the next good one is not spoilt by it
    node._on_nav2_command(twist(-0.05))
    assert node.sent[-1] == (0.0, 0.0)
    node.time_s += 0.05
    node._on_nav2_command(twist(-0.05))
    assert node.sent[-1] == (-0.05, 0.0)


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
    # After standing for a while the first step is the one of two periods, 0.1 s
    node._drive()
    node.time_s += 0.02
    node._drive()
    node.time_s += 0.05
    node._drive()
    assert [speed for speed, _ in node.sent] == pytest.approx([0.1, 0.12, 0.13])
    # Nav2 takes over with the opposite in mind
    set_following(node, GoalStatus.STATUS_ABORTED)
    node.time_s += 0.05
    node._on_nav2_command(twist(-0.26))
    assert node.sent[-1][0] == pytest.approx(0.08)


# main() with its first wait replaced, returns what the robot was told and puts signals back
@pytest.fixture
def run_main(monkeypatch):
    before = signal.getsignal(signal.SIGTERM)

    def run(wait, *settings):
        sent = []
        monkeypatch.setattr(PolicyNode, '_send', lambda self, speed: sent.append(tuple(speed)))
        monkeypatch.setattr(
            policy_node.SingleThreadedExecutor, 'spin_once', lambda self, timeout_sec: wait())
        policy_node.main(['--ros-args'] + [
            word for setting in settings or [f'model:={MODEL}'] for word in ('-p', setting)])
        return sent
    yield run
    signal.signal(signal.SIGTERM, before)


@pytest.mark.parametrize('ask', [signal.SIGINT, signal.SIGTERM])
def test_robot_is_stopped_when_the_node_is_told_to_end(run_main, ask):
    assert run_main(lambda: os.kill(os.getpid(), ask)) == [(0.0, 0.0)]


@pytest.mark.parametrize('settings, reason', [
    (['model:=/nowhere/missing.onnx'], 'cannot use the model missing.onnx'),
    (['rate_hz:=20.0'], 'must name an ONNX file'),
    # A whole number is another type of parameter
    ([f'model:={MODEL}', 'rate_hz:=20'], 'rate_hz')])
def test_unusable_settings_end_the_node_with_a_reason(run_main, capfd, settings, reason):
    with pytest.raises(SystemExit) as ended:
        run_main(lambda: None, *settings)
    assert ended.value.code == 1
    printed = ''.join(capfd.readouterr())
    assert reason in printed
    assert '/nowhere' not in printed


def test_ctrl_c_while_starting_ends_quietly(run_main, monkeypatch):
    def interrupted(model):
        raise KeyboardInterrupt
    monkeypatch.setattr(policy_node, 'Policy', interrupted)
    assert run_main(lambda: None) == []


def test_error_while_driving_stops_the_robot_and_is_shown(run_main, monkeypatch):
    sent = []

    def fail():
        monkeypatch.setattr(PolicyNode, '_send', lambda self, speed: sent.append(tuple(speed)))
        raise RuntimeError('unexpected')
    with pytest.raises(RuntimeError, match='unexpected'):
        run_main(fail)
    assert sent == [(0.0, 0.0)]


@pytest.mark.parametrize('params', [
    {'rate_hz': 0.0}, {'max_input_age_s': 0.0}, {'max_nav2_silence_s': 0.0},
    {'max_accel': [1.0]}, {'max_accel': [1.0, -1.0]}])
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
