# Open WebSocket connections, and what is sent through them

# Kept in memory, so the backend has to run as a single process

import asyncio
from typing import Any

from fastapi import WebSocket, status

# Messages that may wait for a slow connection, and how long one may take to send (s)
QUEUE_SIZE = 500
SEND_TIMEOUT_S = 20


class Connection:
    def __init__(self, socket: WebSocket) -> None:
        self._socket = socket
        # A tuple of close code and reason ends the connection
        self._queue: asyncio.Queue[dict[str, Any] | bytes | tuple[int, str]] = asyncio.Queue(
            QUEUE_SIZE
        )
        self._closing = False

    # message, bytes for a picture -> sent soon, in order, or dropped if the connection is closing
    def send(self, message: dict[str, Any] | bytes) -> None:
        if self._closing:
            return
        if self._queue.full():
            self.close(status.WS_1013_TRY_AGAIN_LATER, 'Too slow')
        else:
            self._queue.put_nowait(message)

    # close code and reason -> closes the connection without sending what still waits
    def close(self, code: int, reason: str) -> None:
        self._closing = True
        while not self._queue.empty():
            self._queue.get_nowait()
        self._queue.put_nowait((code, reason))

    # Sends what is queued until close() is called
    # Raises TimeoutError if the other side does not take a message
    async def write(self) -> None:
        while not isinstance(message := await self._queue.get(), tuple):
            async with asyncio.timeout(SEND_TIMEOUT_S):
                if isinstance(message, bytes):
                    await self._socket.send_bytes(message)
                else:
                    await self._socket.send_json(message)
        await self._socket.close(*message)


class RobotConnection(Connection):
    # Set once the robot has said what it is doing, before that it gets no tasks
    ready = False
    # Those that it was last asked to send pictures of
    cameras: tuple[str, ...] = ()


# Someone who watches a camera, and gets its newest picture each time they have received the last
class Viewer(Connection):
    def __init__(self, socket: WebSocket, robot_id: int, camera: str) -> None:
        super().__init__(socket)
        self.robot_id = robot_id
        self.camera = camera
        self._is_ready = True
        self._next: bytes | None = None

    # picture -> sent now or when they are ready, unless a newer one comes before that
    def show(self, jpeg: bytes) -> None:
        self._next = jpeg
        self._send_next()

    # Called when they have received a picture, or say so
    def say_ready(self) -> None:
        # Or pictures would pile up for someone who asks for more and does not read them
        if self._queue.empty():
            self._is_ready = True
            self._send_next()

    def _send_next(self) -> None:
        if self._is_ready and self._next is not None:
            self.send(self._next)
            self._is_ready, self._next = False, None


class Hub:
    def __init__(self) -> None:
        self._robots: dict[int, RobotConnection] = {}
        self._dashboards: set[Connection] = set()
        self._viewers: set[Viewer] = set()
        # Last message about each robot's position
        self._poses: dict[int, dict[str, Any]] = {}

    # A robot has one connection, so a new one takes the place of the last
    def add_robot(self, robot_id: int, connection: RobotConnection) -> None:
        if robot_id in self._robots:
            self._robots[robot_id].close(status.WS_1008_POLICY_VIOLATION, 'Connected again')
        self._robots[robot_id] = connection
        self.broadcast(_robot_message(robot_id, online=True))
        self._ask_for_pictures(robot_id)

    # robot and connection -> removes it, unless a new one has taken its place
    def remove_robot(self, robot_id: int, connection: RobotConnection) -> None:
        if self._robots.get(robot_id) is connection:
            del self._robots[robot_id]
            self._poses.pop(robot_id, None)
            self.broadcast(_robot_message(robot_id, online=False))

    # robot -> its connection, None if it is offline
    def robot(self, robot_id: int) -> RobotConnection | None:
        return self._robots.get(robot_id)

    # Tells a new dashboard that it is logged in, which robots are online and where they are
    def add_dashboard(self, connection: Connection) -> None:
        connection.send({'type': 'logged_in'})
        for robot_id in self._robots:
            connection.send(_robot_message(robot_id, online=True))
        for message in self._poses.values():
            connection.send(message)
        self._dashboards.add(connection)

    def remove_dashboard(self, connection: Connection) -> None:
        self._dashboards.discard(connection)

    # message -> sent to every dashboard
    def broadcast(self, message: dict[str, Any]) -> None:
        for connection in self._dashboards:
            connection.send(message)

    # robot and message about its position -> sent to every dashboard, also to later ones
    def broadcast_pose(self, robot_id: int, message: dict[str, Any]) -> None:
        self._poses[robot_id] = message
        self.broadcast(message)

    def add_viewer(self, viewer: Viewer) -> None:
        self._viewers.add(viewer)
        self._ask_for_pictures(viewer.robot_id)

    def remove_viewer(self, viewer: Viewer) -> None:
        self._viewers.discard(viewer)
        self._ask_for_pictures(viewer.robot_id)

    # picture of a robot's camera -> shown to those who watch that camera
    def show_picture(self, robot_id: int, camera: str, jpeg: bytes) -> None:
        for viewer in self._viewers:
            if (viewer.robot_id, viewer.camera) == (robot_id, camera):
                viewer.show(jpeg)

    # Tells the robot, if it is online, which cameras are watched now, unless it knows already
    def _ask_for_pictures(self, robot_id: int) -> None:
        robot = self._robots.get(robot_id)
        cameras = {viewer.camera for viewer in self._viewers if viewer.robot_id == robot_id}
        if robot is not None and set(robot.cameras) != cameras:
            robot.cameras = tuple(sorted(cameras))
            robot.send({'type': 'cameras', 'cameras': robot.cameras})


def _robot_message(robot_id: int, online: bool) -> dict[str, Any]:
    return {'type': 'robot', 'robot_id': robot_id, 'online': online}
