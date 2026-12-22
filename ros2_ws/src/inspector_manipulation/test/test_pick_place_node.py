# Runs the real pick_place_node and MoveIt against a scripted arm, gripper and box detector

import importlib.util
import multiprocessing
import pathlib
import signal
import threading
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import Point
from inspector_interfaces.action import FoldArm, PickBox, PlaceBox
from inspector_interfaces.msg import BoxDetection
from inspector_interfaces.srv import DetectBoxes
from launch import LaunchDescription, LaunchService
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from moveit_msgs.srv import GetPlanningScene
import psutil
import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

LAUNCH_FILE = pathlib.Path(__file__).parents[1] / 'launch' / 'manipulation.launch.py'
NODES = ['move_group', 'pick_place_node']

# Only reached when something is broken
TIMEOUT_S = 60.0

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
FINGER_JOINTS = ['gripper_left_joint', 'gripper_right_joint']
# MoveIt waits for every joint of the robot
WHEEL_JOINTS = ['wheel_left_joint', 'wheel_right_joint']
# Finger positions (m) with a box between them, and with nothing
ON_BOX_M, SHUT_M = -0.001, -0.010

# Boxes on the shelf, colour and x, y (m); the red one is what the gripper takes and puts back
RED, GREEN = ('red', 0.37, 0.0), ('green', 0.37, 0.12)


# Starts only the nodes under test, set up the way the launch file does it
# Puts the name and exit code of each one in exits when it ends
def launch_nodes(exits):
    spec = importlib.util.spec_from_file_location('manipulation_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    everything = module.generate_launch_description().entities
    nodes = [node for node in everything if node.node_executable in NODES]

    def on_exit(event, _):
        exits.put((event.action.node_executable, event.returncode))

    service = LaunchService()
    service.include_launch_description(LaunchDescription([
        *nodes, *[RegisterEventHandler(OnProcessExit(target_action=node, on_exit=on_exit))
                  for node in nodes]]))
    service.run()


def wait_for(condition, what: str):
    deadline = time.monotonic() + TIMEOUT_S
    while not condition():
        assert time.monotonic() < deadline, f'timed out waiting for {what}'
        time.sleep(0.01)


# Everything around the nodes under test, with a clock that runs at twice the normal speed
class Robot:

    def __init__(self):
        # Spawned, because a fork would copy the threads of rclpy
        context = multiprocessing.get_context('spawn')
        self.exits = context.SimpleQueue()
        self.launch = context.Process(target=launch_nodes, args=(self.exits,))
        self.launch.start()
        rclpy.init()
        self.node = rclpy.create_node('pick_place_test')
        group = ReentrantCallbackGroup()
        self.time_ms = 0
        self.joints = dict.fromkeys(ARM_JOINTS, 0.0)
        self.finger_m = SHUT_M
        self.boxes = [RED, GREEN]
        # How each closing of the open gripper ends, True = on a box
        self.grasps = []
        self.detector_works = True
        self.jammed = False
        self.stuck = False
        self.moving = False
        # Movements that a cancel ended
        self.canceled_moves = 0

        self.clock = self.node.create_publisher(Clock, '/clock', 10)
        self.states = self.node.create_publisher(JointState, '/joint_states', 10)
        self.node.create_timer(0.01, self._tick, callback_group=group)
        self.controllers = [
            ActionServer(
                self.node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory',
                self._move, callback_group=group,
                cancel_callback=lambda _: CancelResponse.ACCEPT),
            ActionServer(
                self.node, GripperCommand, '/gripper_controller/gripper_cmd', self._grip,
                callback_group=group)]
        self.node.create_service(
            DetectBoxes, 'detect_boxes', self._detect, callback_group=group)
        self.scene = self.node.create_client(
            GetPlanningScene, 'get_planning_scene', callback_group=group)
        self.pick = ActionClient(self.node, PickBox, 'pick_box', callback_group=group)
        self.place = ActionClient(self.node, PlaceBox, 'place_box', callback_group=group)
        self.fold = ActionClient(self.node, FoldArm, 'fold_arm', callback_group=group)
        self.executor = MultiThreadedExecutor(num_threads=8)
        self.executor.add_node(self.node)
        self.spinner = threading.Thread(target=self.executor.spin)
        self.spinner.start()

    # Returns once all the nodes have found each other
    def wait_until_ready(self):
        wait_for(lambda: self.run(self.pick, PickBox.Goal(
            colour='purple')).result.outcome == PickBox.Result.NOT_FOUND, 'a first pick')

    def _tick(self):
        self.time_ms += 20
        clock = Clock()
        clock.clock.sec, clock.clock.nanosec = (
            self.time_ms // 1000, self.time_ms % 1000 * 1_000_000)
        self.clock.publish(clock)
        state = JointState(
            name=[*self.joints, *FINGER_JOINTS, *WHEEL_JOINTS],
            position=[*self.joints.values(), self.finger_m, self.finger_m, 0.0, 0.0])
        state.header.stamp = clock.clock
        self.states.publish(state)

    # Goes through the trajectory quickly, or never ends if stuck
    def _move(self, handle):
        trajectory = handle.request.trajectory
        self.moving = True
        points = list(trajectory.points)
        while points or self.stuck:
            if handle.is_cancel_requested:
                self.moving = False
                handle.canceled()
                self.canceled_moves += 1
                return FollowJointTrajectory.Result()
            if points:
                self.joints.update(zip(trajectory.joint_names, points.pop(0).positions))
            time.sleep(0.01)
        self.moving = False
        handle.succeed()
        return FollowJointTrajectory.Result()

    def _grip(self, handle):
        goal_m = handle.request.command.position
        if self.finger_m > ON_BOX_M and goal_m < ON_BOX_M:
            caught = self.grasps.pop(0)
            self.finger_m = ON_BOX_M if caught else SHUT_M
            self.boxes = [GREEN] if caught else [RED, GREEN]
        elif goal_m > ON_BOX_M and not self.jammed:
            self.finger_m = goal_m
            self.boxes = [RED, GREEN]
        # The joint states have to show it before the goal ends, like behind a real gripper
        time.sleep(0.05)
        handle.succeed()
        return GripperCommand.Result()

    def _detect(self, _, response):
        response.success = self.detector_works
        response.message = '' if self.detector_works else 'no camera frame arrived in time'
        response.boxes = [
            BoxDetection(colour=colour, position=Point(x=x, y=y, z=0.435))
            for colour, x, y in self.boxes]
        return response

    def wait(self, future, what: str):
        wait_for(future.done, what)
        return future.result()

    # Sends a goal -> its handle and the list its feedback goes to
    def start(self, client, goal):
        assert client.wait_for_server(TIMEOUT_S)
        stages = []
        future = client.send_goal_async(
            goal, feedback_callback=lambda message: stages.append(message.feedback.stage))
        return self.wait(future, 'the goal reply'), stages

    def end_of(self, handle):
        assert handle.accepted
        return self.wait(handle.get_result_async(), 'the result')

    def run(self, client, goal):
        return self.end_of(self.start(client, goal)[0])

    # Names of the obstacles and of what the gripper carries, as MoveIt knows them
    def known_objects(self) -> tuple:
        request = GetPlanningScene.Request()
        request.components.components = (
            request.components.WORLD_OBJECT_NAMES
            | request.components.ROBOT_STATE_ATTACHED_OBJECTS)
        scene = self.wait(self.scene.call_async(request), 'the planning scene').scene
        return ({o.id for o in scene.world.collision_objects},
                {a.object.id for a in scene.robot_state.attached_collision_objects})

    def process(self, name: str) -> psutil.Process:
        found = []

        def running():
            found[:] = [p for p in psutil.Process(self.launch.pid).children() if p.name() == name]
            return found

        wait_for(running, f'{name} to start')
        return found[0]

    def close(self):
        # move_group does not stop as long as it waits for the arm
        self.stuck = False
        wait_for(lambda: not self.moving, 'the arm to stop')
        # What Ctrl+C in a terminal does; launch ends once its nodes have
        for process in psutil.Process(self.launch.pid).children():
            process.send_signal(signal.SIGINT)
        self.launch.join(TIMEOUT_S)
        self.launch.kill()
        self.executor.shutdown(TIMEOUT_S)
        self.spinner.join(TIMEOUT_S)
        # The node leaves these behind, where the next robot's nodes would still find them
        for leftover in (*self.controllers, self.pick, self.place, self.fold):
            leftover.destroy()
        self.node.destroy_node()
        rclpy.shutdown()
        codes = {}
        while not self.exits.empty():
            name, code = self.exits.get()
            codes[name] = code
        # move_group is not checked, because the released one crashes while it stops
        assert codes['pick_place_node'] == 0


@pytest.fixture
def robot():
    robot = Robot()
    try:
        robot.wait_until_ready()
        yield robot
    finally:
        robot.close()


def test_moveit_knows_the_carried_box_until_it_is_placed(robot):
    robot.grasps = [True]
    reply = robot.run(robot.pick, PickBox.Goal(colour='red'))
    assert (reply.status, reply.result.outcome) == (
        GoalStatus.STATUS_SUCCEEDED, PickBox.Result.PICKED), reply.result.message
    assert reply.result.attempts == 1
    assert robot.known_objects() == (set(), {'carried_box'})

    handle, stages = robot.start(robot.place, PlaceBox.Goal())
    wait_for(lambda: 'LOWERING' in stages, 'the box to go down')
    wait_for(lambda: robot.known_objects()[0] == {'cabinet', 'board', 'box_0'}, 'obstacles')
    reply = robot.end_of(handle)
    assert (reply.status, reply.result.outcome) == (
        GoalStatus.STATUS_SUCCEEDED, PlaceBox.Result.PLACED), reply.result.message
    assert robot.known_objects() == (set(), set())


def test_a_missed_grasp_is_tried_again(robot):
    robot.grasps = [False, True]
    reply = robot.run(robot.pick, PickBox.Goal(colour='red'))
    assert (reply.result.outcome, reply.result.attempts) == (PickBox.Result.PICKED, 2)
    assert robot.run(robot.place, PlaceBox.Goal()).result.outcome == PlaceBox.Result.PLACED


def test_a_gripper_that_jams_keeps_the_box(robot):
    robot.grasps = [True]
    assert robot.run(robot.pick, PickBox.Goal(colour='red')).result.outcome == (
        PickBox.Result.PICKED)
    robot.jammed = True
    reply = robot.run(robot.place, PlaceBox.Goal())
    assert reply.result.outcome == PlaceBox.Result.ARM_FAILED
    assert 'did not open' in reply.result.message
    robot.jammed = False
    assert robot.run(robot.place, PlaceBox.Goal()).result.outcome == PlaceBox.Result.PLACED


def test_cancel_stops_a_movement_and_folds_the_arm(robot):
    robot.stuck = True
    handle, _ = robot.start(robot.pick, PickBox.Goal(colour='red'))
    wait_for(lambda: robot.moving, 'the arm to move')
    # The arm is busy, so nobody else gets it
    assert not robot.start(robot.place, PlaceBox.Goal())[0].accepted
    robot.wait(handle.cancel_goal_async(), 'the cancel reply')
    # Before letting go, or the movement could simply have ended by itself
    wait_for(lambda: robot.canceled_moves == 1, 'the movement to be cancelled')
    robot.stuck = False
    reply = robot.end_of(handle)
    assert (reply.status, reply.result.outcome) == (
        GoalStatus.STATUS_CANCELED, PickBox.Result.CANCELED)
    folded = dict(robot.joints)

    # The next goal is not affected, and folding ends in the same place
    assert robot.run(robot.pick, PickBox.Goal(colour='purple')).result.outcome == (
        PickBox.Result.NOT_FOUND)
    assert list(robot.joints.values()) == pytest.approx(list(folded.values()), abs=0.01)


def test_the_arm_folds_from_anywhere_and_when_it_already_is(robot):
    folded = list(robot.joints.values())
    robot.joints = dict(zip(ARM_JOINTS, [0.5, 0.3, -0.3, 0.2]))
    for _ in range(2):
        reply = robot.run(robot.fold, FoldArm.Goal())
        assert (reply.status, reply.result.outcome) == (
            GoalStatus.STATUS_SUCCEEDED, FoldArm.Result.FOLDED), reply.result.message
        assert list(robot.joints.values()) == pytest.approx(folded, abs=0.01)


def test_a_detector_error_ends_the_pick(robot):
    robot.detector_works = False
    reply = robot.run(robot.pick, PickBox.Goal(colour='red'))
    assert (reply.status, reply.result.outcome) == (
        GoalStatus.STATUS_ABORTED, PickBox.Result.ARM_FAILED)
    assert 'detector' in reply.result.message


def test_a_planner_that_dies_is_reported(robot):
    robot.stuck = True
    handle, _ = robot.start(robot.pick, PickBox.Goal(colour='red'))
    wait_for(lambda: robot.moving, 'the arm to move')
    robot.process('move_group').kill()
    assert robot.end_of(handle).result.outcome == PickBox.Result.NOT_FOLDED


def test_the_node_stops_during_a_movement(robot):
    robot.stuck = True
    robot.start(robot.pick, PickBox.Goal(colour='red'))
    wait_for(lambda: robot.moving, 'the arm to move')
    node = robot.process('pick_place_node')
    node.send_signal(signal.SIGINT)
    # How it ended is checked when the robot closes
    psutil.wait_procs([node], timeout=TIMEOUT_S)
    assert not node.is_running()
