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
        self._queue: asyncio.Queue[dict[str, Any] | tuple[int, str]] = asyncio.Queue(QUEUE_SIZE)
        self._closing = False

    # message -> sent soon, in order, or dropped if the connection is closing
    def send(self, message: dict[str, Any]) -> None:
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
        while isinstance(message := await self._queue.get(), dict):
            async with asyncio.timeout(SEND_TIMEOUT_S):
                await self._socket.send_json(message)
        await self._socket.close(*message)


class RobotConnection(Connection):
    # Set once the robot has said what it is doing, before that it gets no tasks
    ready = False


class Hub:
    def __init__(self) -> None:
        self._robots: dict[int, RobotConnection] = {}
        self._dashboards: set[Connection] = set()
        # Last message about each robot's position
        self._poses: dict[int, dict[str, Any]] = {}

    # A robot has one connection, so a new one takes the place of the last
    def add_robot(self, robot_id: int, connection: RobotConnection) -> None:
        if robot_id in self._robots:
            self._robots[robot_id].close(status.WS_1008_POLICY_VIOLATION, 'Connected again')
        self._robots[robot_id] = connection
        self.broadcast(_robot_message(robot_id, online=True))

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


def _robot_message(robot_id: int, online: bool) -> dict[str, Any]:
    return {'type': 'robot', 'robot_id': robot_id, 'online': online}
