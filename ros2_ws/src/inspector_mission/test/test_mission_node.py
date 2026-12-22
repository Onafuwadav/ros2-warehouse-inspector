# Integration tests: the real mission_node, path in $MISSION_NODE, against a fake Nav2 server

import os
import time

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from inspector_interfaces.action import InspectShelves
from inspector_interfaces.msg import InspectionResult, RunEvent
from nav2_msgs.action import NavigateToPose
from node_harness import Harness, StubServer, TIMEOUT_S, wait_for
import pytest
from rclpy.action import GoalResponse

WAYPOINTS = """waypoints:
  - {shelf: shelf_A1, side: aisle, marker_id: 0, x: 1.0, y: 0.0, yaw: 0.0}
"""
SECOND_SIDE = '  - {shelf: shelf_A1, side: wall, marker_id: 8, x: 2.0, y: 0.0, yaw: 0.0}\n'
MISSION = InspectShelves.Goal(laps=1)


@pytest.fixture(params=[WAYPOINTS])
def harness(tmp_path, request):
    path = tmp_path / 'waypoints.yaml'
    path.write_text(request.param)
    harness = Harness(
        os.environ['MISSION_NODE'], [f'waypoints_file:={path}'], InspectShelves,
        '/inspect_shelves')
    yield harness
    harness.close()


def start_nav2(harness):
    return harness.serve(NavigateToPose, 'navigate_to_pose')


def test_mission_is_rejected_without_nav2(harness):
    assert not harness.send(MISSION).accepted


def test_drive_refused_by_nav2_counts_as_nav_failed(harness):
    start_nav2(harness).reply = GoalResponse.REJECT
    outcome = harness.result_of(harness.start(MISSION))
    assert outcome.status == GoalStatus.STATUS_SUCCEEDED
    assert [r.status for r in outcome.result.results] == [InspectionResult.NAV_FAILED]


@pytest.mark.parametrize('harness', [WAYPOINTS + SECOND_SIDE], indirect=True)
def test_mission_goes_on_after_a_refused_drive(harness):
    nav2 = start_nav2(harness)
    nav2.reply = GoalResponse.REJECT
    outcome = harness.result_of(harness.start(MISSION))
    assert [r.status for r in outcome.result.results] == [InspectionResult.NAV_FAILED] * 2
    assert nav2.goals_asked == 2


def test_operator_is_told_about_a_refused_drive(harness):
    start_nav2(harness).reply = GoalResponse.REJECT
    codes = []
    harness.node.create_subscription(
        RunEvent, 'run_events', lambda event: codes.append(event.code), 10)

    # Repeated, because events from before the node has found the subscription are lost
    def told():
        harness.result_of(harness.start(MISSION))
        return 'NAV_FAILED' in codes

    wait_for(told, 'the event')


def test_drive_counts_as_nav_failed_when_nav2_disappears(harness):
    with StubServer('navigate_to_pose') as nav2:
        mission = harness.start(MISSION)
        nav2.wait_for_goal()
    outcome = harness.result_of(mission)
    assert outcome.status == GoalStatus.STATUS_SUCCEEDED
    assert [r.status for r in outcome.result.results] == [InspectionResult.NAV_FAILED]


def test_cancel_before_nav2_accepts_still_stops_the_drive(harness):
    nav2 = start_nav2(harness)
    nav2.may_accept.clear()
    mission = harness.start(MISSION)
    wait_for(lambda: nav2.goals_asked == 1, 'the drive request')
    harness.cancel(mission)
    assert harness.result_of(mission).status == GoalStatus.STATUS_CANCELED

    nav2.may_accept.set()
    wait_for(lambda: nav2.handles and nav2.handles[0].is_cancel_requested, 'the drive to stop')


def test_drive_cancelled_by_someone_else_counts_as_nav_failed(harness):
    nav2 = start_nav2(harness)
    mission = harness.start(MISSION)
    wait_for(lambda: nav2.handles, 'the drive to start')

    # An empty request cancels every goal
    client = harness.node.create_client(
        CancelGoal, 'navigate_to_pose/_action/cancel_goal', callback_group=harness.group)
    assert client.wait_for_service(TIMEOUT_S)
    harness.wait(client.call_async(CancelGoal.Request()), 'the cancel reply')
    wait_for(lambda: nav2.handles[0].is_cancel_requested, 'the cancel request')
    nav2.end(0, 'canceled')

    outcome = harness.result_of(mission)
    assert outcome.status == GoalStatus.STATUS_SUCCEEDED
    assert [r.status for r in outcome.result.results] == [InspectionResult.NAV_FAILED]


def test_late_drive_result_does_not_touch_the_next_mission(harness):
    nav2 = start_nav2(harness)
    first = harness.start(MISSION)
    wait_for(lambda: len(nav2.handles) == 1, 'the first drive')
    harness.cancel(first)
    assert harness.result_of(first).status == GoalStatus.STATUS_CANCELED

    second = harness.start(MISSION)
    wait_for(lambda: len(nav2.handles) == 2, 'the second drive')
    # Would count as arriving at the second mission's shelf if it were not told apart
    nav2.end(0, 'succeed')
    # Gives that result time to arrive first; too short a wait could only hide a fault
    time.sleep(0.5)
    nav2.end(1, 'abort')
    outcome = harness.result_of(second)
    assert [r.status for r in outcome.result.results] == [InspectionResult.NAV_FAILED]
