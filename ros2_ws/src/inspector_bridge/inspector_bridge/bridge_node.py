# ROS 2 node: reports the robot's runs to the backend, and carries out the tasks it sends

# Subscribes: inspection_results, run_events, odom, TF of the robot, the status of the actions, and
# the cameras that somebody watches on the dashboard
# Calls: navigate_to_pose, inspect_shelves, move_box

import bisect
import collections
import dataclasses
import functools
import os
import queue
import time
from typing import Any
import uuid

from action_msgs.msg import GoalInfo, GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from inspector_bridge import conversions
from inspector_bridge.cameras import Cameras
from inspector_bridge.link import Link
from inspector_bridge.outbox import Outbox
from inspector_interfaces.action import InspectShelves, MoveBox
from inspector_interfaces.msg import InspectionResult, RunEvent
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.exceptions import ParameterException
from rclpy.executors import ExternalShutdownException
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from unique_identifier_msgs.msg import UUID
from websockets.exceptions import InvalidURI

ACTIONS = {
    'drive': (NavigateToPose, 'navigate_to_pose'),
    'inspect': (InspectShelves, '/inspect_shelves'),
    'move_box': (MoveBox, '/move_box'),
}
# Runs even if nobody sent them as a task, a patrol also drives and those drives are no runs
WATCHED = ('inspect', 'move_box')
# Node that sends an event -> kind of the run it belongs to
SOURCES = {'mission_node': 'inspect', 'delivery_node': 'move_box'}
ENDS = {
    GoalStatus.STATUS_SUCCEEDED: 'succeeded',
    GoalStatus.STATUS_CANCELED: 'cancelled',
    GoalStatus.STATUS_ABORTED: 'failed',
}

# Later than every stamp (ns)
NEVER = 2**63
WORK_PERIOD_S = 0.1
# Topics come in any order, so what belongs to a run is looked at this much later (s)
SETTLE_S = 0.5
# An action server that is out of sight, or does not answer, for this long is gone (s)
# If it crashed, ROS itself takes some 20 s more to notice
SERVER_TIMEOUT_S = 5.0
# An older robot position is not reported (s)
MAX_POSE_AGE_S = 1.0
# A robot that has moved less (m, rad) is reported only this often (s)
MIN_MOVE = 0.01
STILL_PERIOD_S = 2.0


# One goal of an action, named by the goal's id
@dataclasses.dataclass
class Run:
    run_id: str
    kind: str
    # When the action took the goal, on the robot's clock (ns)
    accepted_at: int
    # Whether the backend asked for it, otherwise it was started on the robot
    is_task: bool
    # Publishers of the status when it began, since a server that restarts knows nothing of it
    servers: set[bytes]
    server_seen: float
    # How the action ended, whether its result has come, and whether the backend has heard so too
    outcome: str | None = None
    has_result: bool = False
    has_ended: bool = False
    # It was given up, but its server has come back and goes on with it
    is_back: bool = False


@dataclasses.dataclass
class Task:
    task_id: int
    kind: str
    goal: Any
    # Known before the goal is sent, so its first status is not taken for someone else's goal
    run_id: str
    received_at: float
    sent_at: float | None = None
    is_accepted: bool = False
    is_cancelled: bool = False


# node and kind of run -> publishers of the status of its action, whose names are never used again
def status_publishers(node: Node, kind: str) -> set[bytes]:
    topic = ACTIONS[kind][1] + '/_action/status'
    return {bytes(info.endpoint_gid) for info in node.get_publishers_info_by_topic(topic)}


class BridgeNode(Node):

    # Raises ValueError or InvalidURI if a setting is wrong
    def __init__(self, **kwargs):
        super().__init__('bridge_node', **kwargs)
        url = self.declare_parameter('backend_url', 'ws://localhost:8000').value
        rate_hz = self.declare_parameter('pose_rate_hz', 5.0).value
        camera_rate_hz = self.declare_parameter('camera_rate_hz', 5.0).value
        buffer_size = self.declare_parameter('buffer_size', 10000).value
        if not (rate_hz > 0.0 and camera_rate_hz > 0.0 and buffer_size > 0):
            raise ValueError('pose_rate_hz, camera_rate_hz and buffer_size must be above 0')
        # Not a parameter, since everyone on the ROS network can read those
        key = os.environ.get('ROBOT_KEY')
        if not key:
            raise ValueError('set ROBOT_KEY to the key of the robot')

        self._task: Task | None = None
        # Those that have ended stay for a while, for what is reported late
        self._runs: collections.deque[Run] = collections.deque(maxlen=10)
        self._speed = None
        self._last_pose, self._last_pose_time = None, 0.0
        self._server_seen = dict.fromkeys(ACTIONS, -SERVER_TIMEOUT_S)
        # (when, what to call), the first one first
        self._later: list[tuple] = []
        # From the thread of the connection
        self._commands: queue.SimpleQueue = queue.SimpleQueue()
        self._outbox = Outbox(buffer_size)
        # Until then, it looks for what the robot is already doing, so that no task disturbs it
        self._connect_at = time.monotonic() + SERVER_TIMEOUT_S
        self._is_started = False
        self._reported_drops = 0
        self._link = Link(
            url, key, self._outbox, self.get_logger(),
            on_connect=lambda: self._commands.put(self._say_ready),
            on_message=lambda message: self._commands.put(
                functools.partial(self._on_command, message)))
        self._cameras = Cameras(self, self._link, self._outbox, camera_rate_hz)

        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._servers = {
            kind: ActionClient(self, action, name) for kind, (action, name) in ACTIONS.items()}
        # By the goal's id, so that no answer to an earlier request is needed
        self._cancellers = {
            kind: self.create_client(CancelGoal, name + '/_action/cancel_goal')
            for kind, (_, name) in ACTIONS.items()}
        self._delivery_result = self.create_client(
            MoveBox.Impl.GetResultService, ACTIONS['move_box'][1] + '/_action/get_result')
        for kind, (_, name) in ACTIONS.items():
            self.create_subscription(
                GoalStatusArray, name + '/_action/status',
                functools.partial(self._on_status, kind), qos_profile_action_status_default)
        self.create_subscription(
            InspectionResult, '/inspection_results', self._on_inspection, 10)
        self.create_subscription(RunEvent, '/run_events', self._on_event, 10)
        self.create_subscription(Odometry, 'odom', self._on_odometry, qos_profile_sensor_data)
        # The clock of the simulation stands still when it is paused
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(WORK_PERIOD_S, self._work, clock=steady)
        self.create_timer(1.0 / rate_hz, self._report_pose, clock=steady)

    # Closes the connection before the node is destroyed
    def close(self):
        self._link.stop()
        for server in self._servers.values():
            server.destroy()
        self._outbox.forget_brief()
        if len(self._outbox):
            self.get_logger().warn(f'{len(self._outbox)} messages did not reach the backend')

    # Run that has not ended, the last one if there are more
    @property
    def _run(self) -> Run | None:
        return next((run for run in reversed(self._runs) if not run.has_ended), None)

    # Raises what ended the thread of the connection
    def _work(self):
        if self._link.error is not None:
            raise self._link.error
        while not self._commands.empty():
            self._commands.get()()
        while self._later and self._later[0][0] <= time.monotonic():
            self._later.pop(0)[1]()
        for kind, server in self._servers.items():
            if server.server_is_ready():
                self._server_seen[kind] = time.monotonic()
        if not self._is_started:
            self._connect_when_ready()
        self._give_up_on_servers()
        if self._task is not None and self._task.sent_at is None:
            self._start_task(self._task)
        if self._outbox.dropped > self._reported_drops:
            self._reported_drops = self._outbox.dropped
            self.get_logger().warn(
                f'No room left, {self._reported_drops} reports are lost so far',
                throttle_duration_sec=30.0)

    # Connects once the runs of all servers are known, or a server is taken for not running
    def _connect_when_ready(self):
        if all(self._servers[kind].server_is_ready() for kind in WATCHED):
            self._connect_at = min(self._connect_at, time.monotonic() + SETTLE_S)
        if time.monotonic() >= self._connect_at:
            self._is_started = True
            self._link.start()

    # Notes when the server that carries out the run was last there, a new one does not count
    def _look_for_server(self, run: Run):
        servers = status_publishers(self, run.kind)
        run.servers = run.servers or servers
        if run.servers & servers:
            run.server_seen = time.monotonic()

    # Tells the backend, which has just heard all messages before this one, what the robot does
    def _say_ready(self):
        # It asks for the cameras again if somebody still watches them
        self._cameras.watch([])
        self._outbox.add(
            'ready', is_brief=True, run_id=self._run and self._run.run_id,
            task_id=self._task and self._task.task_id)

    # message of the backend -> a new task, the end of one, or the cameras to send pictures of
    def _on_command(self, message: dict):
        try:
            if message['type'] == 'task':
                task = message['task']
                call = functools.partial(self._on_task, task['id'], task['kind'], task['params'])
            elif message['type'] == 'cancel_task':
                call = functools.partial(self._on_cancel, message['task_id'])
            elif message['type'] == 'cameras':
                self._cameras.watch(message['cameras'])
                return
            else:
                raise KeyError(message['type'])
        except (KeyError, TypeError) as e:
            self.get_logger().error(f'The backend sent something unknown: {e!r}')
            return
        call()

    def _on_task(self, task_id: int, kind: str, params: dict):
        if self._task is not None:
            # The same one can come twice after a lost connection
            if task_id != self._task.task_id:
                self._report_task(task_id, 'failed', 'The robot has another task')
            return
        try:
            goal = conversions.goal_of(kind, params)
        except ValueError as e:
            self._report_task(task_id, 'failed', f'The robot cannot read this task: {e}')
            return
        self.get_logger().info(f'Task {task_id}: {kind} {params}')
        self._task = Task(task_id, kind, goal, str(uuid.uuid4()), time.monotonic())

    # Waits until runs that were started on the robot itself have ended
    def _start_task(self, task: Task):
        if self._run is not None or any(run.is_back for run in self._runs):
            return
        if not self._servers[task.kind].server_is_ready():
            # It may only not have been found yet
            last_seen = max(task.received_at, self._server_seen[task.kind])
            if time.monotonic() - last_seen > SERVER_TIMEOUT_S:
                self._end_task('failed', f'{ACTIONS[task.kind][1]} is not running on the robot')
            return
        task.sent_at = time.monotonic()
        future = self._servers[task.kind].send_goal_async(
            task.goal, goal_uuid=UUID(uuid=list(uuid.UUID(task.run_id).bytes)))
        future.add_done_callback(functools.partial(self._on_goal_reply, task))

    def _on_goal_reply(self, task: Task, future):
        if future.result().accepted:
            self._on_accepted(task)
        elif task is self._task:
            self._end_task('failed', f'{ACTIONS[task.kind][1]} refused it, see its log')

    # Called for the answer to the goal and for its first status, in any order
    def _on_accepted(self, task: Task):
        task.is_accepted = True
        # The robot must not go on with what the backend takes for done
        if task.is_cancelled or task is not self._task:
            self._cancel(task.kind, task.run_id)

    # Has no effect on a run that has ended
    def _cancel(self, kind: str, run_id: str):
        goal_id = UUID(uuid=list(uuid.UUID(run_id).bytes))
        self._cancellers[kind].call_async(
            CancelGoal.Request(goal_info=GoalInfo(goal_id=goal_id)))

    def _on_cancel(self, task_id: int):
        task = self._task
        if task is None or task.task_id != task_id:
            # It has ended, which the backend is about to hear
            return
        task.is_cancelled = True
        if task.sent_at is None:
            self._end_task('cancelled')
        elif task.is_accepted:
            # Its status tells when the robot has stopped
            self._cancel(task.kind, task.run_id)

    def _end_task(self, status: str, detail: str = ''):
        self._report_task(self._task.task_id, status, detail)
        self._task = None

    def _report_task(self, task_id: int, status: str, detail: str = ''):
        self.get_logger().info(f'Task {task_id} {status} {detail}')
        self._outbox.add(
            'task_status', task_id=task_id, status=status,
            detail=conversions.cut(detail, conversions.TEXT_LENGTH))

    # Status of every goal that an action server knows
    def _on_status(self, kind: str, msg: GoalStatusArray):
        for goal in msg.status_list:
            goal_id = str(uuid.UUID(bytes=bytes(goal.goal_info.goal_id.uuid)))
            run = next((run for run in self._runs if run.run_id == goal_id), None)
            is_task = self._task is not None and self._task.run_id == goal_id
            if run is None and (is_task or (kind in WATCHED and goal.status not in ENDS)):
                run = self._start_run(goal_id, kind, Time.from_msg(goal.goal_info.stamp), is_task)
            if run is not None and run.has_ended:
                run.is_back = goal.status not in ENDS
                run.server_seen = time.monotonic()
                if run.is_back and run.is_task:
                    # The first cancel may not have arrived
                    self._cancel(kind, goal_id)
            if run is not None and run.outcome is None and goal.status in ENDS:
                run.outcome = ENDS[goal.status]
                if kind == 'move_box':
                    self._ask_for_result(run)
                else:
                    self._settle(self._end_run, run)

    def _start_run(self, run_id: str, kind: str, accepted_at: Time, is_task: bool) -> Run:
        run = Run(run_id, kind, accepted_at.nanoseconds, is_task, status_publishers(self, kind),
                  time.monotonic())
        self._runs.append(run)
        self._outbox.add(
            'run_start', run_id=run_id, kind=kind, stamp=conversions.now(),
            task_id=self._task.task_id if is_task else None)
        if is_task:
            self._report_task(self._task.task_id, 'running')
            self._on_accepted(self._task)
        return run

    # Asked for by the goal's id, since the goal may be someone else's
    def _ask_for_result(self, run: Run):
        request = MoveBox.Impl.GetResultService.Request(
            goal_id=UUID(uuid=list(uuid.UUID(run.run_id).bytes)))
        self._delivery_result.call_async(request).add_done_callback(
            functools.partial(self._on_delivery_result, run))
        self._call_later(SERVER_TIMEOUT_S, self._miss_result, run)

    def _miss_result(self, run: Run):
        if not run.has_result and not run.has_ended:
            self.get_logger().error('The result of the delivery is gone')
            self._end_run(run)

    def _on_delivery_result(self, run: Run, future):
        response = future.result()
        if response.status == GoalStatus.STATUS_UNKNOWN:
            self._miss_result(run)
        elif not run.has_ended:
            run.has_result = True
            data = self._convert(conversions.delivery_data, response.result)
            if data is not None:
                self._report(run, 'delivery', data)
            self._settle(
                self._end_run, run, '' if run.outcome == 'succeeded' else response.result.message)

    def _call_later(self, wait_s: float, call, *args):
        bisect.insort(
            self._later, (time.monotonic() + wait_s, functools.partial(call, *args)),
            key=lambda item: item[0])

    # Calls it once everything that was sent up to now has arrived
    def _settle(self, call, *args):
        self._call_later(SETTLE_S, call, *args)

    # Reports the outcome of the run, once
    def _end_run(self, run: Run, detail: str = ''):
        if run.has_ended:
            return
        run.has_ended = True
        self._outbox.add('run_end', run_id=run.run_id, status=run.outcome, stamp=conversions.now())
        if self._task is not None and self._task.run_id == run.run_id:
            if run.outcome == 'failed' and not detail:
                detail = f'{ACTIONS[run.kind][1]} gave up, see its log'
            self._end_task(run.outcome, detail)

    # Ends what an action server was doing when it went away
    def _give_up_on_servers(self):
        for run in [run for run in self._runs if run.outcome is None or run.is_back]:
            self._look_for_server(run)
            if time.monotonic() - run.server_seen <= SERVER_TIMEOUT_S:
                continue
            run.is_back = False
            if run.outcome is None:
                run.outcome = 'failed'
                # It may only have been out of sight, and must not go on beside the next task
                # What was started on the robot is left to whoever did that
                if run.is_task:
                    self._cancel(run.kind, run.run_id)
                self._end_run(run, f'{ACTIONS[run.kind][1]} went away')
        task = self._task
        if task is None or task.sent_at is None or any(
                run.run_id == task.run_id for run in self._runs):
            return
        # No status, so nobody knows whether it goes on, and one accepted later is cancelled then
        if time.monotonic() - task.sent_at > SERVER_TIMEOUT_S:
            self._cancel(task.kind, task.run_id)
            # Never reported, but known in case it does go on
            self._runs.append(Run(
                task.run_id, task.kind, NEVER, True, set(), time.monotonic(), 'failed',
                has_ended=True))
            self._end_task('failed', f'{ACTIONS[task.kind][1]} did not answer')

    # message and the function for it -> data of the report, None if a number in it is unknown
    def _convert(self, convert, msg) -> dict | None:
        try:
            return convert(msg)
        except KeyError as e:
            self.get_logger().error(f'Unknown number {e} in {msg}')
            return None

    def _report(self, run: Run, message_type: str, data: dict, stamp: str | None = None):
        self._outbox.add(
            message_type, run_id=run.run_id, data={'stamp': stamp or conversions.now(), **data})

    def _on_inspection(self, msg: InspectionResult):
        self._report_later('inspect', msg, 'inspection', conversions.inspection_data)

    def _on_event(self, msg: RunEvent):
        self._report_later(SOURCES.get(msg.source), msg, 'event', conversions.event_data)

    # Message about a run -> report, once it is known which run it belongs to
    def _report_later(self, kind: str | None, msg, message_type: str, convert):
        data = self._convert(convert, msg)
        if data is not None:
            self._settle(
                self._report_message, kind, Time.from_msg(msg.header.stamp).nanoseconds,
                message_type, data, conversions.now())

    def _report_message(self, kind, sent_at: int, message_type: str, data: dict, stamp: str):
        run = next((run for run in reversed(self._runs)
                    if run.kind == kind and run.accepted_at <= sent_at), None)
        if run is None:
            self.get_logger().warn(f'No run for this {message_type}: {data}')
            return
        self._report(run, message_type, data, stamp)

    def _on_odometry(self, msg: Odometry):
        self._speed = msg.twist.twist

    def _report_pose(self):
        run = self._run
        # Between runs a position only matters while someone may be looking
        if self._speed is None or (run is None and not self._link.connected):
            return
        try:
            tf = self._tf.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            # Not localised yet
            return
        age_s = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
        if age_s > MAX_POSE_AGE_S:
            return
        try:
            data = conversions.pose_data(tf.transform, self._speed)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        # x, y and heading
        pose = (data['x'], data['y'], data['yaw'])
        is_still = self._last_pose is not None and conversions.is_near(
            pose, self._last_pose, MIN_MOVE)
        if is_still and time.monotonic() - self._last_pose_time < STILL_PERIOD_S:
            return
        self._last_pose, self._last_pose_time = pose, time.monotonic()
        self._outbox.add(
            'pose', is_brief=run is None, run_id=run and run.run_id,
            data={'stamp': conversions.now(), **data})


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BridgeNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ValueError, InvalidURI, ParameterException) as e:
        # Only start-up may fail like this, later an error must show where it is
        if node is not None:
            raise
        get_logger('bridge_node').fatal(str(e))
        raise SystemExit(1) from None
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
