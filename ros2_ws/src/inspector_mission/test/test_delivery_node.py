# Integration tests: the real delivery_node, path in $DELIVERY_NODE, against fake Nav2 and arm

import math
import os

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TransformStamped
from inspector_interfaces.action import FoldArm, MoveBox, PickBox, PlaceBox
from inspector_interfaces.msg import MarkerDetection, MarkerDetectionArray
from nav2_msgs.action import DockRobot, UndockRobot
from node_harness import Harness, StubServer, wait_for
import pytest
from rclpy.action import GoalResponse
from tf2_ros import StaticTransformBroadcaster

DOCKS = """docks:
  shelf_A1: {pose: [2.4, 0.6, 1.5], id: "0"}
  shelf_A2: {pose: [4.8, 0.6, 1.5], id: "1"}
  loading_bay: {pose: [-0.1, 1.9, 3.0], id: "16"}
"""


ONE_SHELF = """docks:
  shelf_A1: {pose: [2.4, 0.6, 1.5], id: "0"}
  loading_bay: {pose: [-0.1, 1.9, 3.0], id: "16"}
"""


@pytest.fixture(params=[DOCKS])
def harness(tmp_path, request):
    path = tmp_path / 'docks.yaml'
    path.write_text(request.param)
    harness = Harness(
        os.environ['DELIVERY_NODE'], [f'docks_file:={path}', "colours:=['red', 'green']"],
        MoveBox, '/move_box')
    yield harness
    harness.close()


# fold_arm server that always succeeds at once, unless a test says otherwise
def serve_folding(harness):
    fold = harness.serve(FoldArm, 'fold_arm')
    # More deliveries than any test runs
    for index in range(10):
        fold.end(index, 'succeed')
    return fold


# Fake servers for everything a delivery needs
class Robot:

    def __init__(self, harness):
        self.dock = harness.serve(DockRobot, 'dock_robot')
        self.undock = harness.serve(UndockRobot, 'undock_robot')
        self.pick = harness.serve(PickBox, 'pick_box')
        self.place = harness.serve(PlaceBox, 'place_box')
        self.fold = serve_folding(harness)


@pytest.fixture
def robot(harness):
    return Robot(harness)


def order(destination='loading_bay', sources=('shelf_A1',), colour='red'):
    return MoveBox.Goal(colour=colour, sources=list(sources), destination=destination)


# Carries a red box from shelf_A1 to the loading bay's cabinet
def drive_box_to_bay(robot):
    robot.dock.goal(0)
    robot.dock.end(0, 'succeed')
    robot.pick.goal(0)
    robot.pick.end(0, 'succeed', outcome=PickBox.Result.PICKED, attempts=2)
    robot.undock.goal(0)
    robot.undock.end(0, 'succeed')
    assert robot.dock.goal(1).dock_id == 'loading_bay'
    robot.dock.end(1, 'succeed')
    robot.place.goal(0)


def test_rejected_without_nav2_and_the_arm(harness):
    assert not harness.send(order()).accepted


def test_box_is_carried_from_source_to_destination(harness, robot):
    delivery = harness.start(order())
    request = robot.dock.goal(0)
    assert request.use_dock_id
    assert request.dock_id == 'shelf_A1'
    drive_box_to_bay(robot)
    assert robot.pick.goal(0).colour == 'red'
    robot.place.end(0, 'succeed', outcome=PlaceBox.Result.PLACED)
    robot.undock.goal(1)
    robot.undock.end(1, 'succeed')

    outcome = harness.result_of(delivery)
    assert outcome.status == GoalStatus.STATUS_SUCCEEDED
    assert outcome.result.outcome == MoveBox.Result.DELIVERED
    assert outcome.result.colour == 'red'
    assert outcome.result.source == 'shelf_A1'
    assert outcome.result.destination == 'loading_bay'
    assert outcome.result.pick_attempts == 2


def test_orders_that_make_no_sense_are_rejected(harness, robot):
    # Accepted first, which shows that the rejections below are not for missing servers
    first = harness.start(order())
    robot.dock.goal(0)
    assert not harness.send(order()).accepted
    robot.dock.end(0, 'abort')
    harness.result_of(first)

    for wrong in (
            order(colour='blue'), order(destination='shelf_Z9'), order(destination=''),
            order(sources=['shelf_Z9']), order(destination='shelf_A1')):
        assert not harness.send(wrong).accepted
    harness.start(order())


@pytest.mark.parametrize('harness', [ONE_SHELF], indirect=True)
def test_order_with_no_shelf_to_search_is_rejected(harness, robot):
    # Accepted first, which shows that the rejection below is not for missing servers
    first = harness.start(order())
    robot.dock.goal(0)
    robot.dock.end(0, 'abort')
    harness.result_of(first)
    assert not harness.send(order(destination='shelf_A1', sources=[])).accepted


def test_every_other_shelf_is_searched_when_no_source_is_given(harness, robot):
    delivery = harness.start(order(destination='shelf_A1', sources=[]))
    assert robot.dock.goal(0).dock_id == 'shelf_A2'
    robot.dock.end(0, 'succeed')
    robot.pick.goal(0)
    robot.pick.end(0, 'abort', outcome=PickBox.Result.NOT_FOUND)
    robot.undock.goal(0)
    robot.undock.end(0, 'succeed')
    outcome = harness.result_of(delivery)
    assert outcome.status == GoalStatus.STATUS_ABORTED
    assert outcome.result.outcome == MoveBox.Result.NOT_FOUND
    assert len(robot.dock.handles) == 1


def test_box_goes_back_when_the_destination_is_full(harness, robot):
    delivery = harness.start(order())
    drive_box_to_bay(robot)
    robot.place.end(0, 'abort', outcome=PlaceBox.Result.NO_SPACE)
    robot.undock.goal(1)
    robot.undock.end(1, 'succeed')
    assert robot.dock.goal(2).dock_id == 'shelf_A1'
    robot.dock.end(2, 'succeed')
    robot.place.goal(1)
    robot.place.end(1, 'succeed', outcome=PlaceBox.Result.PLACED)
    robot.undock.goal(2)
    robot.undock.end(2, 'succeed')
    assert harness.result_of(delivery).result.outcome == MoveBox.Result.RETURNED


def test_docking_refused_by_nav2_counts_as_dock_failed(harness, robot):
    robot.dock.reply = GoalResponse.REJECT
    result = harness.result_of(harness.start(order())).result
    assert result.outcome == MoveBox.Result.DOCK_FAILED


def test_nothing_drives_while_the_arm_does_not_fold(harness, robot):
    robot.fold.end(0, 'abort', outcome=FoldArm.Result.NOT_FOLDED, message='stuck')
    result = harness.result_of(harness.start(order())).result
    assert (result.outcome, result.message) == (MoveBox.Result.ARM_FAILED, 'stuck')
    assert robot.dock.goals_asked == 0

    # Folds the second time, and then stays stretched out after the pick
    delivery = harness.start(order())
    robot.dock.goal(0)
    robot.dock.end(0, 'succeed')
    robot.pick.goal(0)
    robot.pick.end(0, 'abort', outcome=PickBox.Result.NOT_FOLDED, message='stuck')
    assert harness.result_of(delivery).result.outcome == MoveBox.Result.ARM_FAILED
    assert robot.undock.goals_asked == 0


def test_search_goes_on_after_a_refused_docking(harness, robot):
    robot.dock.reply = GoalResponse.REJECT
    outcome = harness.result_of(harness.start(order(sources=['shelf_A1', 'shelf_A2'])))
    assert outcome.result.outcome == MoveBox.Result.DOCK_FAILED
    assert robot.dock.goals_asked == 2


def test_cancel_stops_the_running_step_and_starts_no_other(harness, robot):
    delivery = harness.start(order())
    robot.dock.goal(0)
    harness.cancel(delivery)
    wait_for(lambda: robot.dock.handles[0].is_cancel_requested, 'docking to be cancelled')
    robot.dock.end(0, 'canceled')
    outcome = harness.result_of(delivery)
    assert outcome.status == GoalStatus.STATUS_CANCELED
    assert outcome.result.outcome == MoveBox.Result.CANCELED
    assert not robot.pick.handles


def test_cancel_reports_a_box_that_was_already_picked(harness, robot):
    delivery = harness.start(order())
    robot.dock.goal(0)
    robot.dock.end(0, 'succeed')
    robot.pick.goal(0)
    harness.cancel(delivery)
    wait_for(lambda: robot.pick.handles[0].is_cancel_requested, 'the pick to be cancelled')
    robot.pick.end(0, 'succeed', outcome=PickBox.Result.PICKED, attempts=1)
    outcome = harness.result_of(delivery)
    assert outcome.status == GoalStatus.STATUS_CANCELED
    assert outcome.result.source == 'shelf_A1'


def test_cancel_after_the_box_was_placed_counts_as_delivered(harness, robot):
    delivery = harness.start(order())
    drive_box_to_bay(robot)
    robot.place.end(0, 'succeed', outcome=PlaceBox.Result.PLACED)
    robot.undock.goal(1)
    harness.cancel(delivery)
    wait_for(lambda: robot.undock.handles[1].is_cancel_requested, 'undocking to be cancelled')
    robot.undock.end(1, 'canceled')
    outcome = harness.result_of(delivery)
    assert outcome.status == GoalStatus.STATUS_SUCCEEDED
    assert outcome.result.outcome == MoveBox.Result.DELIVERED


def test_cancel_before_nav2_accepts_still_stops_the_docking(harness, robot):
    robot.dock.may_accept.clear()
    delivery = harness.start(order())
    wait_for(lambda: robot.dock.goals_asked == 1, 'the docking request')
    harness.cancel(delivery)
    robot.dock.may_accept.set()
    robot.dock.goal(0)
    wait_for(lambda: robot.dock.handles[0].is_cancel_requested, 'docking to be cancelled')
    robot.dock.end(0, 'canceled')
    assert harness.result_of(delivery).status == GoalStatus.STATUS_CANCELED


def test_cancel_before_nav2_refuses_starts_no_other_docking(harness, robot):
    robot.dock.may_accept.clear()
    robot.dock.reply = GoalResponse.REJECT
    delivery = harness.start(order(sources=['shelf_A1', 'shelf_A2']))
    wait_for(lambda: robot.dock.goals_asked == 1, 'the docking request')
    harness.cancel(delivery)
    robot.dock.may_accept.set()
    assert harness.result_of(delivery).status == GoalStatus.STATUS_CANCELED
    assert robot.dock.goals_asked == 1


def test_delivery_fails_when_a_server_disappears(harness):
    dock = harness.serve(DockRobot, 'dock_robot')
    undock = harness.serve(UndockRobot, 'undock_robot')
    harness.serve(PlaceBox, 'place_box')
    serve_folding(harness)
    with StubServer('pick_box') as pick:
        delivery = harness.start(order())
        dock.goal(0)
        dock.end(0, 'succeed')
        pick.wait_for_goal()
    result = harness.result_of(delivery).result
    assert result.outcome == MoveBox.Result.ARM_FAILED
    assert result.message
    # Nobody knows whether the arm is still between the boxes
    assert undock.goals_asked == 0


def test_dock_pose_is_the_marker_with_the_heading_from_the_map(harness, robot):
    # Camera 1 m along the map's x axis, looking along the map's y axis
    broadcaster = StaticTransformBroadcaster(harness.node)
    camera = TransformStamped()
    camera.header.frame_id = 'map'
    camera.child_frame_id = 'camera'
    camera.transform.translation.x = 1.0
    camera.transform.rotation.x = -math.sqrt(0.5)
    camera.transform.rotation.w = math.sqrt(0.5)
    broadcaster.sendTransform(camera)

    poses = []
    harness.node.create_subscription(
        PoseStamped, 'detected_dock_pose', poses.append, 10, callback_group=harness.group)
    publisher = harness.node.create_publisher(MarkerDetectionArray, '/detections', 10)

    # The other marker is 9 m away, so mixing the two up would show
    # The first two sights of the right one have no usable pose
    seen = MarkerDetectionArray()
    seen.header.frame_id = 'camera'
    for marker_id, distance_m in ((1, 9.0), (0, -1.0), (0, math.nan), (0, 2.0)):
        marker = MarkerDetection(marker_id=marker_id, distance_m=distance_m)
        marker.pose.position.x = 0.5
        marker.pose.position.z = distance_m
        marker.pose.orientation.w = 1.0
        seen.detections.append(marker)

    delivery = harness.start(order())
    robot.dock.goal(0)

    def received():
        publisher.publish(seen)
        return poses

    wait_for(received, 'a dock pose')
    pose = poses[0]
    assert pose.header.frame_id == 'map'
    assert pose.pose.position.x == pytest.approx(1.5)
    assert pose.pose.position.y == pytest.approx(2.0)
    assert pose.pose.orientation.z == pytest.approx(math.sin(0.75))
    assert pose.pose.orientation.w == pytest.approx(math.cos(0.75))
    robot.dock.end(0, 'abort')
    harness.result_of(delivery)
