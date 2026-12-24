# WebSockets: /ws/robot for the robot, and two for the browser, one with live data and one with
# the pictures of a camera

# The robot's messages are described in app/messages.py

# The browser sends {"type": "login", "token": "..."} first, so the token is in no address or log

# It is answered with {"type": "logged_in"}, and then /ws/dashboard tells everything that happens:
#   {"type": "robot", "robot_id": 1, "online": true}
#   {"type": "task", "task": {TaskOut}} and {"type": "run", "run": {RunOut}}
#   {"type": "pose", "robot_id": 1, "run_id": "...", "data": {PoseData}}, the same way for
#   "inspection", "delivery" and "event"

# On /ws/robots/<id>/cameras/<front or wrist> it then gets JPEG pictures as binary messages,
# and sends any text after each one to get the next

import asyncio
import datetime as dt
import json
from collections.abc import Callable, Coroutine
from typing import Annotated, Any

from fastapi import APIRouter, Header, WebSocket, WebSocketDisconnect, status
from pydantic import ValidationError
from sqlalchemy import func, select, update

from app import tasks, telemetry
from app.hub import Connection, RobotConnection, Viewer
from app.messages import Camera, FromRobot, Picture, Ready, RunEnd, RunStart, TaskReport
from app.models import TEXT_LENGTH, Robot, User
from app.security import Token, hash_robot_key, read_token

LOGIN_TIMEOUT_S = 10

router = APIRouter()


@router.websocket('/ws/robot')
async def robot_socket(
    socket: WebSocket, x_robot_key: Annotated[str | None, Header()] = None
) -> None:
    state = socket.app.state
    async with state.sessions() as session:
        robot_id = await session.scalar(
            select(Robot.id).where(Robot.key_hash == hash_robot_key(x_robot_key or ''))
        )
    if robot_id is None:
        await socket.close(status.WS_1008_POLICY_VIOLATION)
        return
    await socket.accept()
    connection = RobotConnection(socket)
    state.hub.add_robot(robot_id, connection)
    try:
        await _see_robot(state, robot_id)
        await _run_until_closed(connection, _listen_to_robot(socket, robot_id, connection))
    finally:
        state.hub.remove_robot(robot_id, connection)
        await _see_robot(state, robot_id)


async def _see_robot(state: Any, robot_id: int) -> None:
    async with state.sessions() as session:
        await session.execute(
            update(Robot).where(Robot.id == robot_id).values(last_seen_at=func.now())
        )
        await session.commit()


async def _listen_to_robot(socket: WebSocket, robot_id: int, connection: RobotConnection) -> None:
    while True:
        text = await _receive_text(socket)
        try:
            message = FromRobot.validate_json(text)
            # An error of the database ends the connection, and then the robot tries again
            await _handle(socket.app.state, robot_id, connection, message)
        except ValueError as e:
            detail = _describe(e) if isinstance(e, ValidationError) else str(e)
            error = {'type': 'error', 'seq': _find_seq(text), 'detail': detail[:TEXT_LENGTH]}
            connection.send(error)
        else:
            connection.send({'type': 'ack', 'seq': message.seq})
        # Lets the answer out before the next message, which may already be here
        await asyncio.sleep(0)


# message of the robot -> stored and passed on
# Raises ValueError if it does not fit what is stored
async def _handle(state: Any, robot_id: int, connection: RobotConnection, message: Any) -> None:
    async with state.sessions() as session:
        match message:
            case RunStart():
                await telemetry.start_run(session, state.hub, robot_id, message)
            case RunEnd():
                await telemetry.end_run(session, state.hub, robot_id, message)
            case TaskReport():
                await tasks.store_status(session, state.hub, robot_id, message)
            case Ready():
                await telemetry.give_up_runs(session, state.hub, robot_id, message.run_id)
                await tasks.resume(session, state.hub, robot_id, connection, message)
            case Picture():
                state.hub.show_picture(robot_id, message.camera, message.jpeg)
            case _:
                await telemetry.store(session, state.hub, robot_id, message)


# Errors of a message -> one line that names each field
def _describe(error: ValidationError) -> str:
    return '; '.join(
        f'{".".join(map(str, e["loc"])) or "message"}: {e["msg"]}'
        for e in error.errors(include_url=False, include_context=False, include_input=False)
    )


# refused message -> its seq, None if it has none that can be read
def _find_seq(text: str) -> int | None:
    try:
        message = json.loads(text)
    except (ValueError, RecursionError):
        return None
    seq = message.get('seq') if isinstance(message, dict) else None
    # True and False are also of class int
    return seq if type(seq) is int else None


@router.websocket('/ws/dashboard')
async def dashboard_socket(socket: WebSocket) -> None:
    hub = socket.app.state.hub
    token = await _accept(socket)
    if token is None:
        return
    connection = Connection(socket)
    hub.add_dashboard(connection)
    try:
        await _run_until_closed(connection, _listen_to_browser(socket, connection, token))
    finally:
        hub.remove_dashboard(connection)


@router.websocket('/ws/robots/{robot_id}/cameras/{camera}')
async def camera_socket(socket: WebSocket, robot_id: int, camera: Camera) -> None:
    hub = socket.app.state.hub
    token = await _accept(socket)
    if token is None:
        return
    viewer = Viewer(socket, robot_id, camera)
    viewer.send({'type': 'logged_in'})
    hub.add_viewer(viewer)
    try:
        await _run_until_closed(
            viewer, _listen_to_browser(socket, viewer, token, viewer.say_ready)
        )
    finally:
        hub.remove_viewer(viewer)


# socket of a browser -> token of its login, None if there is none and the socket is closed
async def _accept(socket: WebSocket) -> Token | None:
    await socket.accept()
    try:
        token = await _log_in(socket)
    except WebSocketDisconnect:
        return None
    if token is None:
        await socket.close(status.WS_1008_POLICY_VIOLATION, 'Not logged in')
    return token


# first message of a browser -> its token, None if it is not valid or did not come in time
# Raises WebSocketDisconnect if the browser goes away first
async def _log_in(socket: WebSocket) -> Token | None:
    try:
        async with asyncio.timeout(LOGIN_TIMEOUT_S):
            message = json.loads(await _receive_text(socket))
    except (TimeoutError, ValueError, RecursionError):
        return None
    if not isinstance(message, dict) or not isinstance(message.get('token'), str):
        return None
    token = read_token(message['token'], socket.app.state.settings)
    async with socket.app.state.sessions() as session:
        if token is None or await session.get(User, token.user_id) is None:
            return None
    return token


# Calls on_text for each text message, and closes the connection when the login expires
# Raises WebSocketDisconnect if the browser goes away first
async def _listen_to_browser(
    socket: WebSocket,
    connection: Connection,
    token: Token,
    on_text: Callable[[], None] = lambda: None,
) -> None:
    left = token.expires_at - dt.datetime.now(dt.UTC)
    try:
        async with asyncio.timeout(left.total_seconds()):
            while True:
                await _receive_text(socket)
                on_text()
    except TimeoutError:
        connection.close(status.WS_1008_POLICY_VIOLATION, 'Login expired')
    await asyncio.Event().wait()


# socket -> the next text message, empty if it was a binary one
# Raises WebSocketDisconnect when the other side has gone
async def _receive_text(socket: WebSocket) -> str:
    message = await socket.receive()
    if message['type'] == 'websocket.disconnect':
        raise WebSocketDisconnect(message['code'])
    return message.get('text') or ''


# Listens and sends until either ends, which is when the connection is closed
async def _run_until_closed(connection: Connection, listen: Coroutine) -> None:
    write = asyncio.create_task(connection.write())
    both = [asyncio.create_task(listen), write]
    try:
        await asyncio.wait(both, return_when=asyncio.FIRST_COMPLETED)
    finally:
        for task in both:
            task.cancel()
        await asyncio.wait(both)
    for task in both:
        error = None if task.cancelled() else task.exception()
        # The other side has gone, or takes no more messages
        ignored = WebSocketDisconnect | TimeoutError if task is write else WebSocketDisconnect
        if error is not None and not isinstance(error, ignored):
            raise error
