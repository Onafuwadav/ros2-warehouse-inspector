# Tests of bridge_node with fake action servers and a fake backend around it

import base64
import math
import threading
import time

from action_msgs.msg import GoalStatus
import cv2
import domain_coordinator
from fake_backend import FakeBackend, KEY, wait_for
from geometry_msgs.msg import TransformStamped
from inspector_bridge import bridge_node, link
from inspector_bridge.bridge_node import BridgeNode
from inspector_bridge.cameras import TOPICS
from inspector_interfaces.action import InspectShelves, MoveBox
from inspector_interfaces.msg import InspectionResult, RunEvent
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import numpy as np
import pytest
from rcl_interfaces.msg import Log
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image
from tf2_ros import TransformBroadcaster


CAMERA_RATE_HZ = 20.0


# Action server where the test decides how each goal ends
class FakeServer:

    def __init__(self, node, action, name: str):
        self._action = action
        self.reply = GoalResponse.ACCEPT
        self.may_reply = threading.Event()
        self.may_reply.set()
        self.requests = []
        self.cancels = 0
        # Whether a cancel is accepted
        self.obeys = True
        # Called as soon as a goal runs, which others may hear of only later
        self.on_start = lambda: None
        self._may_end = threading.Event()
        self._how, self._result = 'abort', {}
        self._server = ActionServer(
            node, action, name, self._run, callback_group=ReentrantCallbackGroup(),
            goal_callback=self._on_goal, cancel_callback=self._on_cancel)

    # Ends the running goal with 'succeed' or 'abort' and these result fields
    def end(self, how: str, **result):
        self._how, self._result = how, result
        self._may_end.set()

    # Publishes the status of all goals again
    def say_status(self):
        self._server._handle.publish_status()

    def close(self):
        if self._server is not None:
            self._server.destroy()
            self._server = None

    def _on_goal(self, _):
        self.may_reply.wait(20.0)
        return self.reply

    def _on_cancel(self, _):
        self.cancels += 1
        if not self.obeys:
            return CancelResponse.REJECT
        self.end('canceled')
        return CancelResponse.ACCEPT

    def _run(self, handle):
        self.on_start()
        self.requests.append(handle.request)
        self._may_end.wait(20.0)
        self._may_end.clear()
        if self._how == 'canceled':
            wait_for(lambda: handle.is_cancel_requested, 'the cancel')
        getattr(handle, self._how)()
        return self._action.Result(**self._result)


# Spins the executor in a thread -> function that stops both
def spin(executor):
    is_done = threading.Event()

    def run():
        while not is_done.is_set():
            executor.spin_once(timeout_sec=0.1)

    def stop():
        is_done.set()
        thread.join(10.0)
        executor.shutdown(10.0)
    thread = threading.Thread(target=run)
    thread.start()
    return stop


# The rest of the robot: action servers, topics and position
class Robot:

    def __init__(self):
        self.node = rclpy.create_node('rest_of_the_robot')
        self.drive = FakeServer(self.node, NavigateToPose, 'navigate_to_pose')
        self.inspect = FakeServer(self.node, InspectShelves, '/inspect_shelves')
        self.move_box = FakeServer(self.node, MoveBox, '/move_box')
        self.servers = [self.drive, self.inspect, self.move_box]
        self._inspections = self.node.create_publisher(
            InspectionResult, '/inspection_results', 10)
        self._events = self.node.create_publisher(RunEvent, '/run_events', 10)
        self._odometry = self.node.create_publisher(Odometry, 'odom', 10)
        self.log = []
        # Also what was logged before this node was found
        self.node.create_subscription(
            Log, '/rosout', lambda msg: self.log.append(msg.msg),
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._cameras = {
            name: self.node.create_publisher(Image, topic, 10) for name, topic in TOPICS.items()}
        self._tf = TransformBroadcaster(self.node)
        self.operator = ActionClient(self.node, InspectShelves, '/inspect_shelves')
        # Position in the map (m) and heading (rad), x is None while it is unknown
        self.x, self.yaw = None, 0.0
        # Speed (m/s)
        self.speed = 0.0
        self.node.create_timer(0.02, self._move)
        self.bridge = None
        self._stop_spinning = lambda: None

    def start_bridge(self, url: str, buffer_size: int = 1000):
        self.bridge = BridgeNode(parameter_overrides=[
            Parameter('backend_url', value=url), Parameter('pose_rate_hz', value=20.0),
            Parameter('buffer_size', value=buffer_size),
            Parameter('camera_rate_hz', value=CAMERA_RATE_HZ)])
        executor = SingleThreadedExecutor()
        executor.add_node(self.bridge)
        self._stop_spinning = spin(executor)

    def stop_bridge(self):
        self._stop_spinning()
        self.bridge.close()
        self.bridge.destroy_node()

    def _move(self):
        if self.x is None:
            return
        tf = TransformStamped()
        tf.header.stamp = self.node.get_clock().now().to_msg()
        tf.header.frame_id, tf.child_frame_id = 'map', 'base_footprint'
        tf.transform.translation.x = self.x
        tf.transform.rotation.z = math.sin(self.yaw / 2.0)
        tf.transform.rotation.w = math.cos(self.yaw / 2.0)
        self._tf.sendTransform(tf)
        odometry = Odometry()
        odometry.twist.twist.linear.x = self.speed
        self._odometry.publish(odometry)

    def see(self, shelf: str, **fields):
        msg = InspectionResult(shelf=shelf, **fields)
        msg.header.stamp = self.node.get_clock().now().to_msg()
        self._inspections.publish(msg)

    # Sends an event that was stamped age_s ago
    def tell(self, source: str, code: str, age_s: float = 0.0):
        msg = RunEvent(source=source, code=code)
        msg.header.stamp = (self.node.get_clock().now() - Duration(seconds=age_s)).to_msg()
        self._events.publish(msg)

    # Whether somebody listens to this camera
    def is_watched(self, camera: str) -> bool:
        return self._cameras[camera].get_subscription_count() > 0

    # Publishes a picture in one colour (red, green, blue)
    def show(self, camera: str, colour: tuple = (0, 0, 0), encoding: str = 'rgb8'):
        self._cameras[camera].publish(Image(
            height=4, width=6, encoding=encoding, step=18, data=bytes(colour) * 24))

    # Starts a patrol that the backend knows nothing of
    def start_patrol(self):
        assert self.operator.wait_for_server(10.0)
        self.operator.send_goal_async(InspectShelves.Goal(laps=1))


# Keeps the goals of the tests away from a simulation on the same machine
@pytest.fixture(autouse=True, scope='module')
def own_domain():
    with domain_coordinator.domain_id() as domain, pytest.MonkeyPatch.context() as patch:
        patch.setenv('ROS_DOMAIN_ID', str(domain))
        yield


@pytest.fixture
def backend():
    backend = FakeBackend()
    yield backend
    backend.close()


@pytest.fixture
def robot(backend, monkeypatch):
    monkeypatch.setenv('ROBOT_KEY', KEY)
    monkeypatch.setattr(link, 'FIRST_WAIT_S', 0.1)
    monkeypatch.setattr(bridge_node, 'SERVER_TIMEOUT_S', 1.0)
    rclpy.init()
    robot = Robot()
    executor = MultiThreadedExecutor(8)
    executor.add_node(robot.node)
    stop = spin(executor)
    robot.start_bridge(backend.url)
    wait_for(lambda: all(server.server_is_ready() for server in robot.bridge._servers.values()),
             'the action servers')
    yield robot
    for server in robot.servers:
        server.end('abort')
    stop()
    robot.stop_bridge()
    for server in robot.servers:
        server.close()
    robot.operator.destroy()
    robot.node.destroy_node()
    rclpy.shutdown()


# Waits until the bridge has logged the text count times
def wait_for_log(robot, text: str, count: int):
    wait_for(lambda: sum(text in line for line in robot.log) >= count, f"'{text}' in the log")


def send_task(backend, task_id: int, kind: str, **params):
    backend.wait_for('ready')
    backend.send('task', task={'id': task_id, 'kind': kind, 'params': params})


# -> (type, status) of everything that tells how runs and tasks went
def history(backend) -> list[tuple]:
    return [(message['type'], message.get('status'))
            for message in backend.of_type('run_start', 'run_end', 'task_status')]


def test_drive(backend, robot):
    robot.x = 1.0
    assert backend.wait_for('ready')['run_id'] is None
    assert backend.wait_for('pose')['run_id'] is None
    send_task(backend, 7, 'drive', x=2.0, y=-1.0, yaw=math.pi)
    run = backend.wait_for('run_start')
    assert (run['kind'], run['task_id']) == ('drive', 7)
    robot.x = 2.0
    wait_for(lambda: any(
        message['run_id'] == run['run_id'] and message['data']['x'] == 2.0
        for message in backend.of_type('pose')), 'the position')
    goal = robot.drive.requests[0].pose.pose
    assert (goal.position.x, goal.position.y) == (2.0, -1.0)
    robot.drive.end('succeed')
    end = backend.wait_for('task_status', index=1)
    assert (end['task_id'], end['status']) == (7, 'succeeded')
    assert backend.wait_for('run_end')['run_id'] == run['run_id']
    assert history(backend) == [
        ('run_start', None), ('task_status', 'running'),
        ('run_end', 'succeeded'), ('task_status', 'succeeded')]


def test_patrol_started_on_the_robot(backend, robot):
    # Before any run, so it belongs to none
    robot.tell('mission_node', 'EARLY')
    backend.wait_for('ready')
    time.sleep(0.1)
    robot.inspect.on_start = lambda: robot.tell('mission_node', 'MISSION_STARTED')
    robot.start_patrol()
    run = backend.wait_for('run_start')
    assert (run['kind'], run['task_id']) == ('inspect', None)
    wait_for(lambda: robot.inspect.requests, 'the patrol')
    # The patrol drives too, and its drives are no runs of their own
    robot.see('shelf_A1', observed_marker_id=-1, status=InspectionResult.MISSING)
    # Left over from before the patrol
    robot.tell('mission_node', 'OLD', age_s=60.0)
    # Belongs to a delivery, of which there is none
    robot.tell('delivery_node', 'OTHER')
    robot.inspect.on_start = lambda: None
    # A task waits until the robot is free
    send_task(backend, 1, 'inspect', shelves=['shelf_B1'], laps=2)
    time.sleep(0.5)
    robot.inspect.end('succeed')
    robot.tell('mission_node', 'MISSION_DONE')
    second = backend.wait_for('run_start', index=1)
    assert second['task_id'] == 1
    assert second['run_id'] != run['run_id']
    wait_for(lambda: len(robot.inspect.requests) == 2, 'the second patrol')
    assert (robot.inspect.requests[1].shelves, robot.inspect.requests[1].laps) == (
        ['shelf_B1'], 2)
    robot.inspect.end('succeed')
    backend.wait_for('run_end', index=1)
    (inspection,) = backend.of_type('inspection')
    assert inspection['run_id'] == run['run_id']
    assert inspection['data']['status'] == 'missing'
    events = backend.of_type('event')
    assert [event['data']['code'] for event in events] == ['MISSION_STARTED', 'MISSION_DONE']
    assert {event['run_id'] for event in events} == {run['run_id']}


def test_delivery(backend, robot):
    send_task(backend, 1, 'move_box', colour='red', sources=[], destination='loading_bay')
    wait_for(lambda: robot.move_box.requests, 'the delivery')
    robot.tell('delivery_node', 'NO_BOX')
    robot.move_box.end(
        'abort', outcome=MoveBox.Result.NOT_FOUND, message='No red box', colour='red',
        destination='loading_bay')
    end = backend.wait_for('task_status', index=1)
    assert (end['status'], end['detail']) == ('failed', 'No red box')
    delivery = backend.wait_for('delivery')
    assert delivery['run_id'] == backend.wait_for('run_start')['run_id']
    assert (delivery['data']['outcome'], delivery['data']['colour']) == ('not_found', 'red')
    assert backend.wait_for('event')['run_id'] == delivery['run_id']
    send_task(backend, 2, 'move_box', colour='red', sources=[], destination='loading_bay')
    wait_for(lambda: len(robot.move_box.requests) == 2, 'the second delivery')
    robot.move_box.end('succeed', message='Delivered', colour='red', destination='loading_bay')
    end = backend.wait_for('task_status', index=3)
    assert (end['status'], end['detail']) == ('succeeded', '')
    # Longer than the bridge waits for a result
    time.sleep(1.2)
    assert len(backend.of_type('run_end')) == 2


class UnknownGoal:

    def result(self):
        return MoveBox.Impl.GetResultService.Response(status=GoalStatus.STATUS_UNKNOWN)


# The server may have forgotten the delivery, or not answer
@pytest.mark.parametrize('answers', [True, False])
def test_delivery_without_a_result(backend, robot, monkeypatch, answers):
    on_result = robot.bridge._on_delivery_result
    monkeypatch.setattr(
        robot.bridge, '_on_delivery_result',
        lambda run, _: on_result(run, UnknownGoal()) if answers else None)
    if answers:
        monkeypatch.setattr(bridge_node, 'SERVER_TIMEOUT_S', 60.0)
    send_task(backend, 1, 'move_box', colour='red', sources=[], destination='loading_bay')
    wait_for(lambda: robot.move_box.requests, 'the delivery')
    robot.move_box.end('succeed')
    assert backend.wait_for('run_end')['status'] == 'succeeded'
    assert backend.wait_for('task_status', index=1)['status'] == 'succeeded'
    assert backend.of_type('delivery') == []


def test_delivery_result_that_comes_late_is_kept(backend, robot, monkeypatch):
    # The wait for the result ends while its reports settle
    monkeypatch.setattr(bridge_node, 'SETTLE_S', 1.5)
    send_task(backend, 1, 'move_box', colour='red', sources=[], destination='loading_bay')
    wait_for(lambda: robot.move_box.requests, 'the delivery')
    robot.move_box.end('abort', message='No red box', colour='red', destination='loading_bay')
    assert backend.wait_for('task_status', index=1)['detail'] == 'No red box'


def test_unknown_numbers_do_no_harm(backend, robot):
    send_task(backend, 1, 'move_box', colour='red', sources=[], destination='loading_bay')
    wait_for(lambda: robot.move_box.requests, 'the delivery')
    robot.move_box.end('succeed', outcome=99, colour='red', destination='loading_bay')
    backend.wait_for('run_end')
    robot.start_patrol()
    wait_for(lambda: robot.inspect.requests, 'the patrol')
    robot.see('shelf_A1', status=99)
    robot.see('shelf_B1')
    assert backend.wait_for('inspection')['data']['shelf'] == 'shelf_B1'
    assert backend.of_type('delivery') == []
    wait_for_log(robot, 'Unknown number 99', 2)


def test_cancel(backend, robot):
    send_task(backend, 1, 'drive', x=2.0, y=0.0, yaw=0.0)
    # May come twice, and before the robot has started
    for _ in range(2):
        backend.send('cancel_task', task_id=1)
    end = backend.wait_for('task_status')
    if end['status'] == 'running':
        end = backend.wait_for('task_status', index=1)
    assert end['status'] == 'cancelled'
    send_task(backend, 2, 'drive', x=2.0, y=0.0, yaw=0.0)
    wait_for(lambda: any(
        m['task_id'] == 2 for m in backend.of_type('task_status')), 'the second drive')
    # One that has ended before
    backend.send('cancel_task', task_id=1)
    backend.send('cancel_task', task_id=2)
    wait_for(lambda: backend.of_type('task_status')[-1]['status'] == 'cancelled', 'the end')
    assert backend.of_type('task_status')[-1]['task_id'] == 2


def test_cancel_before_the_robot_has_accepted(backend, robot):
    robot.drive.may_reply.clear()
    send_task(backend, 1, 'drive', x=2.0, y=0.0, yaw=0.0)
    wait_for(lambda: robot.bridge._task and robot.bridge._task.sent_at, 'the goal')
    backend.send('cancel_task', task_id=1)
    wait_for(lambda: robot.bridge._task.is_cancelled, 'the cancel')
    robot.drive.may_reply.set()
    wait_for(lambda: backend.of_type('task_status')[-1:] and
             backend.of_type('task_status')[-1]['status'] == 'cancelled', 'the end')


def test_task_that_waits_can_be_cancelled(backend, robot):
    robot.start_patrol()
    backend.wait_for('run_start')
    send_task(backend, 1, 'drive', x=2.0, y=0.0, yaw=0.0)
    backend.send('cancel_task', task_id=1)
    assert backend.wait_for('task_status')['status'] == 'cancelled'
    assert robot.drive.requests == []


def test_impossible_tasks_fail(backend, robot):
    send_task(backend, 1, 'dance')
    assert 'cannot read' in backend.wait_for('task_status')['detail']
    robot.inspect.reply = GoalResponse.REJECT
    send_task(backend, 2, 'inspect', shelves=[], laps=1)
    refused = backend.wait_for('task_status', index=1)
    assert (refused['status'], refused['detail']) == (
        'failed', '/inspect_shelves refused it, see its log')
    robot.move_box.close()
    send_task(backend, 3, 'move_box', colour='red', sources=[], destination='loading_bay')
    missing = backend.wait_for('task_status', index=2)
    assert (missing['status'], missing['detail']) == (
        'failed', '/move_box is not running on the robot')
    assert backend.of_type('run_start') == []


def test_goal_that_is_accepted_too_late_is_cancelled(backend, robot):
    robot.drive.may_reply.clear()
    send_task(backend, 1, 'drive', x=2.0, y=0.0, yaw=0.0)
    end = backend.wait_for('task_status')
    assert (end['status'], end['detail']) == ('failed', 'navigate_to_pose did not answer')
    robot.drive.may_reply.set()
    wait_for(lambda: robot.drive.cancels == 1, 'the cancel')
    assert backend.of_type('run_start') == []


# The server may be gone before it could say that the goal runs
def test_accepted_goal_without_a_status_is_given_up(backend, robot, monkeypatch):
    robot.drive.obeys = False
    monkeypatch.setattr(robot.bridge, '_start_run', lambda *_: None)
    send_task(backend, 1, 'drive', x=2.0, y=0.0, yaw=0.0)
    end = backend.wait_for('task_status')
    assert (end['status'], end['detail']) == ('failed', 'navigate_to_pose did not answer')
    wait_for(lambda: robot.drive.cancels == 1, 'the cancel')
    robot.drive.obeys = True
    robot.drive.say_status()
    wait_for(lambda: robot.drive.cancels == 2, 'the second cancel')


# Lets the robot show its camera until this many pictures of it have arrived -> all of them
def wait_for_pictures(backend, robot, camera: str, count: int, **fields) -> list[dict]:
    def pictures():
        return [m for m in backend.of_type('picture') if m['camera'] == camera]

    def have_come():
        robot.show(camera, **fields)
        return len(pictures()) >= count
    wait_for(have_come, f'{count} pictures')
    return pictures()


def test_only_watched_cameras_are_sent(backend, robot):
    backend.wait_for('ready')
    assert not robot.is_watched('front')
    backend.send('cameras', cameras=['front'])
    wait_for(lambda: robot.is_watched('front'), 'the subscription')
    assert not robot.is_watched('wrist')
    robot.show('front', encoding='no such one')
    wait_for_log(robot, 'Cannot send this picture of the front camera', 1)
    picture = wait_for_pictures(backend, robot, 'front', 1, colour=(200, 0, 0))[0]
    pixels = cv2.imdecode(
        np.frombuffer(base64.b64decode(picture['jpeg']), np.uint8), cv2.IMREAD_COLOR)
    assert pixels.shape == (4, 6, 3)
    assert np.abs(pixels - np.array([0, 0, 200])).max() < 5
    backend.send('cameras', cameras=['wrist'])
    wait_for(lambda: robot.is_watched('wrist') and not robot.is_watched('front'), 'the change')
    wait_for_pictures(backend, robot, 'wrist', 1)
    # Unknown ones change nothing
    backend.send('cameras', cameras=['back'])
    wait_for_log(robot, 'something unknown', 1)
    assert robot.is_watched('wrist')
    backend.send('cameras', cameras=[])
    wait_for(lambda: not robot.is_watched('wrist'), 'the end')


def test_pictures_are_sent_at_the_rate_that_was_set(backend, robot):
    backend.wait_for('ready')
    backend.send('cameras', cameras=['front'])
    wait_for(lambda: robot.is_watched('front'), 'the subscription')
    wait_for_pictures(backend, robot, 'front', 1)
    start = time.monotonic()
    count = len(wait_for_pictures(backend, robot, 'front', 11))
    # One may come early, since a late one does not delay the others
    assert time.monotonic() - start > (count - 2) / CAMERA_RATE_HZ


# A slow connection would fall further and further behind
def test_next_picture_waits_for_the_answer_to_the_last(backend, robot):
    backend.wait_for('ready')
    backend.answers = False
    backend.send('cameras', cameras=['front', 'wrist'])
    wait_for(lambda: robot.is_watched('front') and robot.is_watched('wrist'), 'both')
    wait_for_pictures(backend, robot, 'front', 1)
    wait_for_pictures(backend, robot, 'wrist', 1)
    for _ in range(30):
        robot.show('front')
        robot.show('wrist')
        time.sleep(0.01)
    assert sorted(m['camera'] for m in backend.of_type('picture')) == ['front', 'wrist']


def test_nobody_watches_after_a_lost_connection(backend, robot):
    backend.wait_for('ready')
    backend.send('cameras', cameras=['front'])
    wait_for(lambda: robot.is_watched('front'), 'the subscription')
    backend.stop()
    backend.start()
    backend.wait_for('ready', index=1)
    wait_for(lambda: not robot.is_watched('front'), 'the end')


def test_broken_commands_do_no_harm(backend, robot):
    backend.wait_for('ready')
    for message in ({}, {'task': 1}, {'task': {'id': 1}}):
        backend.send('task', **message)
    backend.send('cancel_task')
    backend.send('dance')
    backend.send('cameras')
    wait_for_log(robot, 'something unknown', 6)
    send_task(backend, 1, 'inspect', shelves=[], laps=-1)
    assert 'cannot read' in backend.wait_for('task_status')['detail']
    send_task(backend, 2, 'inspect', shelves=[], laps=1)
    assert backend.wait_for('run_start')['task_id'] == 2


def test_robot_has_one_task_at_a_time(backend, robot):
    for task_id in (1, 1, 2):
        send_task(backend, task_id, 'drive', x=2.0, y=0.0, yaw=0.0)
    wait_for(lambda: len(backend.of_type('task_status')) == 2, 'both answers')
    answers = {m['task_id']: m['status'] for m in backend.of_type('task_status')}
    assert answers == {1: 'running', 2: 'failed'}
    assert len(robot.drive.requests) == 1


def test_run_ends_when_its_server_goes_away(backend, robot):
    send_task(backend, 1, 'drive', x=2.0, y=0.0, yaw=0.0)
    wait_for(lambda: robot.drive.requests, 'the drive')
    robot.drive.close()
    end = backend.wait_for('task_status', index=1)
    assert (end['status'], end['detail']) == ('failed', 'navigate_to_pose went away')
    assert backend.wait_for('run_end')['status'] == 'failed'


def test_run_ends_when_its_server_is_replaced(backend, robot):
    robot.start_patrol()
    run = backend.wait_for('run_start')
    wait_for(lambda: robot.inspect.requests, 'the patrol')
    robot.inspect.close()
    robot.inspect = FakeServer(robot.node, InspectShelves, '/inspect_shelves')
    robot.servers.append(robot.inspect)
    send_task(backend, 1, 'inspect', shelves=[], laps=1)
    end = backend.wait_for('run_end')
    assert (end['run_id'], end['status']) == (run['run_id'], 'failed')
    wait_for(lambda: robot.inspect.requests, 'the task')


def test_drive_does_not_go_on_when_its_server_is_out_of_sight(backend, robot, monkeypatch):
    send_task(backend, 1, 'drive', x=2.0, y=0.0, yaw=0.0)
    wait_for(lambda: robot.drive.requests, 'the drive')
    backend.wait_for('run_start')
    robot.drive.obeys = False
    monkeypatch.setattr(robot.bridge, '_status_publishers', lambda _: set())
    assert backend.wait_for('run_end')['status'] == 'failed'
    wait_for(lambda: robot.drive.cancels == 1, 'the cancel')
    # It is told again when the status of the drive comes back
    robot.drive.obeys = True
    robot.drive.say_status()
    wait_for(lambda: robot.drive.cancels == 2, 'the second cancel')


def test_task_waits_for_a_patrol_that_was_only_out_of_sight(backend, robot, monkeypatch):
    robot.start_patrol()
    wait_for(lambda: robot.inspect.requests, 'the patrol')
    backend.wait_for('run_start')
    with monkeypatch.context() as patch:
        patch.setattr(robot.bridge, '_status_publishers', lambda _: set())
        assert backend.wait_for('run_end')['status'] == 'failed'
    robot.inspect.say_status()
    wait_for(lambda: robot.bridge._runs[0].is_back, 'the status')
    send_task(backend, 1, 'drive', x=2.0, y=0.0, yaw=0.0)
    time.sleep(1.5)
    assert robot.drive.requests == []
    assert robot.inspect.cancels == 0
    robot.inspect.end('succeed')
    wait_for(lambda: robot.drive.requests, 'the drive')
    assert len(backend.of_type('run_end')) == 1


def test_task_does_not_wait_for_a_patrol_that_is_gone_again(backend, robot, monkeypatch):
    robot.start_patrol()
    wait_for(lambda: robot.inspect.requests, 'the patrol')
    backend.wait_for('run_start')
    monkeypatch.setattr(robot.bridge, '_status_publishers', lambda _: set())
    backend.wait_for('run_end')
    robot.inspect.say_status()
    wait_for(lambda: robot.bridge._runs[0].is_back, 'the status')
    send_task(backend, 1, 'drive', x=2.0, y=0.0, yaw=0.0)
    wait_for(lambda: robot.drive.requests, 'the drive')


def test_run_goes_on_if_its_server_is_seen_late(backend, robot, monkeypatch):
    see = robot.bridge._status_publishers
    first = [set()]
    monkeypatch.setattr(
        robot.bridge, '_status_publishers', lambda kind: first.pop() if first else see(kind))
    robot.start_patrol()
    backend.wait_for('run_start')
    time.sleep(1.5)
    assert backend.of_type('run_end') == []


def test_task_waits_for_a_server_that_was_there_just_now(backend, robot):
    robot.start_patrol()
    wait_for(lambda: robot.inspect.requests, 'the patrol')
    backend.wait_for('run_start')
    send_task(backend, 1, 'drive', x=2.0, y=0.0, yaw=0.0)
    time.sleep(1.2)
    robot.drive.close()
    robot.inspect.end('succeed')
    backend.wait_for('run_end')
    robot.drive = FakeServer(robot.node, NavigateToPose, 'navigate_to_pose')
    robot.servers.append(robot.drive)
    wait_for(lambda: robot.drive.requests, 'the drive')


def test_run_that_was_done_before_its_server_went_away(backend, robot, monkeypatch):
    monkeypatch.setattr(bridge_node, 'SETTLE_S', 2.0)
    send_task(backend, 1, 'drive', x=2.0, y=0.0, yaw=0.0)
    wait_for(lambda: robot.drive.requests, 'the drive')
    robot.drive.end('succeed')
    wait_for(lambda: robot.bridge._run and robot.bridge._run.outcome, 'the end')
    monkeypatch.setattr(robot.bridge, '_status_publishers', lambda _: set())
    assert backend.wait_for('run_end')['status'] == 'succeeded'
    assert backend.wait_for('task_status', index=1)['detail'] == ''
    time.sleep(2.0)
    assert len(backend.of_type('run_end')) == 1


def test_nothing_is_lost_with_the_connection(backend, robot):
    robot.x = 0.0
    send_task(backend, 1, 'inspect', shelves=[], laps=1)
    run = backend.wait_for('run_start')
    wait_for(lambda: robot.inspect.requests, 'the patrol')
    backend.stop()
    for i in range(10):
        robot.x = 0.1 * i
        robot.see(f'shelf_{i}')
        time.sleep(0.06)
    robot.inspect.end('succeed')
    wait_for(lambda: robot.bridge._task is None, 'the end of the task')
    backend.start()
    ready = backend.wait_for('ready', index=1)
    assert (ready['run_id'], ready['task_id']) == (None, None)
    shelves = [message['data']['shelf'] for message in backend.of_type('inspection')]
    assert shelves == [f'shelf_{i}' for i in range(10)]
    places = {message['data']['x'] for message in backend.of_type('pose')}
    assert places >= {0.0, 0.5, 0.9}
    assert history(backend) == [
        ('run_start', None), ('task_status', 'running'),
        ('run_end', 'succeeded'), ('task_status', 'succeeded')]
    # Everything of the run is sent before the bridge says that it is ready
    assert backend.messages.index(backend.wait_for('run_end')) < backend.messages.index(ready)
    assert backend.wait_for('run_end')['run_id'] == run['run_id']


def test_connection_that_comes_back_during_a_task(backend, robot):
    send_task(backend, 5, 'drive', x=2.0, y=0.0, yaw=0.0)
    run = backend.wait_for('run_start')
    backend.stop()
    backend.start()
    ready = backend.wait_for('ready', index=1)
    assert (ready['run_id'], ready['task_id']) == (run['run_id'], 5)


def test_bridge_that_restarts_finds_the_patrol(backend, robot, monkeypatch):
    robot.start_patrol()
    run = backend.wait_for('run_start')
    backend.wait_for('ready')
    robot.stop_bridge()
    # The status of the actions may take a while to arrive
    on_status = BridgeNode._on_status
    monkeypatch.setattr(BridgeNode, '_on_status', lambda bridge, *args: bridge._call_later(
        0.3, on_status, bridge, *args))
    robot.start_bridge(backend.url)
    ready = backend.wait_for('ready', index=1)
    assert ready['run_id'] == run['run_id']
    send_task(backend, 1, 'drive', x=2.0, y=0.0, yaw=0.0)
    time.sleep(0.5)
    assert robot.drive.requests == []
    robot.inspect.end('succeed')
    wait_for(lambda: robot.drive.requests, 'the drive')
    assert backend.wait_for('run_end')['run_id'] == run['run_id']


def test_bridge_that_restarts_forgets_what_has_ended(backend, robot):
    robot.start_patrol()
    wait_for(lambda: robot.inspect.requests, 'the patrol')
    robot.inspect.end('succeed')
    backend.wait_for('run_end')
    backend.wait_for('ready')
    robot.stop_bridge()
    robot.start_bridge(backend.url)
    # Started later, so its status comes after that of the first patrol
    backend.wait_for('ready', index=1)
    send_task(backend, 1, 'inspect', shelves=[], laps=1)
    assert backend.wait_for('run_start', index=1)['task_id'] == 1


def test_robot_that_stands_still_is_reported_less(backend, robot):
    def move_until_reported(**step):
        count = len(backend.of_type('pose'))

        def move():
            for name, size in step.items():
                setattr(robot, name, getattr(robot, name) + size)
            time.sleep(0.05)
            return len(backend.of_type('pose')) >= count + 10
        wait_for(move, 'the positions')

    robot.x = 1.0
    backend.wait_for('pose')
    time.sleep(1.0)
    # At most every 2 s, and not 20 in this one
    assert len(backend.of_type('pose')) <= 5
    # Too slow for less than 10 positions if turning or driving did not count
    started = time.monotonic()
    move_until_reported(x=0.05)
    move_until_reported(yaw=0.05)
    assert time.monotonic() - started < 10.0


def test_only_a_position_that_is_known_is_reported(backend, robot, monkeypatch):
    monkeypatch.setattr(bridge_node, 'STILL_PERIOD_S', 0.0)
    monkeypatch.setattr(bridge_node, 'MAX_POSE_AGE_S', 0.3)
    robot.x = 1.0
    backend.wait_for('pose')
    robot.speed = math.nan
    time.sleep(0.3)
    count = len(backend.of_type('pose'))
    time.sleep(0.3)
    assert len(backend.of_type('pose')) == count
    robot.speed = 0.5
    backend.wait_for('pose', index=count)
    assert all(math.isfinite(pose['data']['linear']) for pose in backend.of_type('pose'))
    # The robot is not localised any more
    robot.x = None
    time.sleep(0.8)
    count = len(backend.of_type('pose'))
    time.sleep(0.3)
    assert len(backend.of_type('pose')) == count


def test_positions_between_runs_are_not_sent_again(backend, robot, monkeypatch):
    monkeypatch.setattr(bridge_node, 'STILL_PERIOD_S', 0.0)
    backend.answers = False
    robot.x = 1.0
    backend.wait_for('pose', index=5)
    backend.stop()
    count = len(backend.of_type('pose'))
    backend.start()
    backend.wait_for('pose', index=count + 5)
    assert set(backend.counts.values()) == {1}


def test_full_buffer_is_logged(backend, robot):
    backend.wait_for('ready')
    robot.stop_bridge()
    robot.start_bridge(backend.url, buffer_size=5)
    backend.wait_for('ready', index=1)
    robot.start_patrol()
    backend.wait_for('run_start')
    backend.stop()
    for i in range(20):
        robot.tell('mission_node', f'CODE_{i}')
    wait_for_log(robot, 'reports are lost', 1)
    backend.start()


def test_node_ends_with_its_connection_thread(monkeypatch):
    monkeypatch.setenv('ROBOT_KEY', KEY)
    monkeypatch.setattr(bridge_node, 'SERVER_TIMEOUT_S', 0.2)
    monkeypatch.setattr(
        link.Link, 'start', lambda self: setattr(self, 'error', RuntimeError('broken')))
    with pytest.raises(RuntimeError, match='broken'):
        bridge_node.main([])


@pytest.mark.parametrize('key, parameters, reason', [
    ('', {}, 'ROBOT_KEY'),
    (KEY, {'pose_rate_hz': 0.0}, 'above 0'),
    (KEY, {'camera_rate_hz': 0.0}, 'above 0'),
    (KEY, {'buffer_size': 0}, 'above 0'),
    (KEY, {'backend_url': 'http://localhost'}, 'http://localhost')])
def test_wrong_settings_are_explained(monkeypatch, capfd, key, parameters, reason):
    monkeypatch.setenv('ROBOT_KEY', key)
    arguments = [part for name, value in parameters.items() for part in ('-p', f'{name}:={value}')]
    with pytest.raises(SystemExit):
        bridge_node.main(['--ros-args', *arguments])
    assert reason in capfd.readouterr().err
