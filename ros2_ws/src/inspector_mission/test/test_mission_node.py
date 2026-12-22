# Integration tests: the real mission_node, path in $MISSION_NODE, against a fake Nav2 server

import os
import subprocess
import threading
import time

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from inspector_interfaces.action import InspectShelves
from inspector_interfaces.msg import InspectionResult
from nav2_msgs.action import NavigateToPose
import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

# Only reached when something is broken
TIMEOUT_S = 20.0

WAYPOINTS = """waypoints:
  - {shelf: shelf_A1, side: aisle, marker_id: 0, x: 1.0, y: 0.0, yaw: 0.0}
"""


# condition to poll and its description -> returns once the condition is true
# Raises AssertionError after TIMEOUT_S
def wait_for(condition, what: str):
    deadline = time.monotonic() + TIMEOUT_S
    while not condition():
        assert time.monotonic() < deadline, f'timed out waiting for {what}'
        time.sleep(0.01)


# NavigateToPose server where the test decides when goals are accepted and how each one ends
class FakeNav2:

    def __init__(self, node, group):
        self.goals_asked = 0
        self.reply = GoalResponse.ACCEPT
        self.may_accept = threading.Event()
        self.may_accept.set()
        # Accepted goals in order, and goal index -> 'succeed', 'abort' or 'canceled'
        self.handles = []
        self.outcomes = {}
        self.server = ActionServer(
            node, NavigateToPose, 'navigate_to_pose', self._drive, callback_group=group,
            goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT)

    def _on_goal(self, _):
        self.goals_asked += 1
        self.may_accept.wait(TIMEOUT_S)
        return self.reply

    def _drive(self, handle):
        index = len(self.handles)
        self.handles.append(handle)
        wait_for(lambda: index in self.outcomes, f'an outcome for goal {index}')
        getattr(handle, self.outcomes[index])()
        return NavigateToPose.Result()


# Starts mission_node and gives the tests a node to act as Nav2 and as the operator
class Harness:

    def __init__(self, waypoints_file):
        # First, because if it fails close() never runs to stop the thread below
        self.process = subprocess.Popen(
            [os.environ['MISSION_NODE'], '--ros-args', '-p', f'waypoints_file:={waypoints_file}'])
        rclpy.init()
        self.node = rclpy.create_node('mission_node_test')
        self.group = ReentrantCallbackGroup()
        self.missions = ActionClient(
            self.node, InspectShelves, '/inspect_shelves', callback_group=self.group)
        self.nav2 = None
        self.executor = MultiThreadedExecutor(num_threads=8)
        self.executor.add_node(self.node)
        self.spinner = threading.Thread(target=self.executor.spin)
        self.spinner.start()

    def start_nav2(self):
        self.nav2 = FakeNav2(self.node, self.group)
        return self.nav2

    def wait(self, future, what: str):
        wait_for(future.done, what)
        return future.result()

    def send_mission(self):
        assert self.missions.wait_for_server(TIMEOUT_S)
        return self.wait(
            self.missions.send_goal_async(InspectShelves.Goal(laps=1)), 'the mission reply')

    # Repeated because mission_node rejects goals until it has discovered the fake Nav2
    def start_mission(self):
        handles = []

        def accepted():
            handles.append(self.send_mission())
            return handles[-1].accepted

        wait_for(accepted, 'an accepted mission')
        return handles[-1]

    def result_of(self, mission):
        return self.wait(mission.get_result_async(), 'the mission result')

    def close(self):
        self.process.terminate()
        self.process.wait(TIMEOUT_S)
        if self.nav2:
            # Lets drives the test left open return, so the executor can stop
            self.nav2.may_accept.set()
            for index in range(len(self.nav2.handles)):
                self.nav2.outcomes.setdefault(index, 'abort')
        self.executor.shutdown(TIMEOUT_S)
        self.spinner.join(TIMEOUT_S)
        self.node.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def harness(tmp_path):
    path = tmp_path / 'waypoints.yaml'
    path.write_text(WAYPOINTS)
    harness = Harness(path)
    yield harness
    harness.close()


def test_mission_is_rejected_without_nav2(harness):
    assert not harness.send_mission().accepted


def test_drive_refused_by_nav2_counts_as_nav_failed(harness):
    harness.start_nav2().reply = GoalResponse.REJECT
    outcome = harness.result_of(harness.start_mission())
    assert outcome.status == GoalStatus.STATUS_SUCCEEDED
    assert [r.status for r in outcome.result.results] == [InspectionResult.NAV_FAILED]


def test_cancel_before_nav2_accepts_still_stops_the_drive(harness):
    nav2 = harness.start_nav2()
    nav2.may_accept.clear()
    mission = harness.start_mission()
    wait_for(lambda: nav2.goals_asked == 1, 'the drive request')
    harness.wait(mission.cancel_goal_async(), 'the cancel reply')
    assert harness.result_of(mission).status == GoalStatus.STATUS_CANCELED

    nav2.may_accept.set()
    wait_for(lambda: nav2.handles and nav2.handles[0].is_cancel_requested, 'the drive to stop')


def test_drive_cancelled_by_someone_else_counts_as_nav_failed(harness):
    nav2 = harness.start_nav2()
    mission = harness.start_mission()
    wait_for(lambda: nav2.handles, 'the drive to start')

    # An empty request cancels every goal
    client = harness.node.create_client(
        CancelGoal, 'navigate_to_pose/_action/cancel_goal', callback_group=harness.group)
    assert client.wait_for_service(TIMEOUT_S)
    harness.wait(client.call_async(CancelGoal.Request()), 'the cancel reply')
    wait_for(lambda: nav2.handles[0].is_cancel_requested, 'the cancel request')
    nav2.outcomes[0] = 'canceled'

    outcome = harness.result_of(mission)
    assert outcome.status == GoalStatus.STATUS_SUCCEEDED
    assert [r.status for r in outcome.result.results] == [InspectionResult.NAV_FAILED]


def test_late_drive_result_does_not_touch_the_next_mission(harness):
    nav2 = harness.start_nav2()
    first = harness.start_mission()
    wait_for(lambda: len(nav2.handles) == 1, 'the first drive')
    harness.wait(first.cancel_goal_async(), 'the cancel reply')
    assert harness.result_of(first).status == GoalStatus.STATUS_CANCELED

    second = harness.start_mission()
    wait_for(lambda: len(nav2.handles) == 2, 'the second drive')
    # Would count as arriving at the second mission's shelf if it were not told apart
    nav2.outcomes[0] = 'succeed'
    # Gives that result time to arrive first; too short a wait could only hide a fault
    time.sleep(0.5)
    nav2.outcomes[1] = 'abort'
    outcome = harness.result_of(second)
    assert [r.status for r in outcome.result.results] == [InspectionResult.NAV_FAILED]
