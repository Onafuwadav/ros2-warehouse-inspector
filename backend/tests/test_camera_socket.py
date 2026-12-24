# Pictures of the robot's cameras: who gets them, and when the robot is asked for them

import asyncio
import base64
import contextlib

import pytest
from starlette.websockets import WebSocketDisconnect
from test_dashboard_socket import RecordingSocket, receive_until_closed

from app import hub as hub_module
from app import sockets
from app.hub import Hub, RobotConnection, Viewer
from app.security import make_token

# Only its start is looked at
JPEG = b'\xff\xd8\xff a picture'


def send_picture(robot, jpeg=JPEG, camera='front'):
    return robot.send('picture', camera=camera, jpeg=base64.b64encode(jpeg).decode())


# What the robot is asked for next
def next_cameras(robot):
    message = robot.receive()
    assert message['type'] == 'cameras'
    return message['cameras']


# Context with a connection that has logged in as the user to watch a camera
@pytest.fixture
def watch(client, settings):
    @contextlib.contextmanager
    def connect(camera='front', robot_id=1):
        with client.websocket_connect(f'/ws/robots/{robot_id}/cameras/{camera}') as socket:
            socket.send_json({'type': 'login', 'token': make_token(1, settings)[0]})
            assert socket.receive_json() == {'type': 'logged_in'}
            yield socket

    return connect


def test_robot_is_asked_for_what_is_watched(connect_robot, watch):
    with connect_robot() as robot:
        with watch() as first:
            assert next_cameras(robot) == ['front']
            with watch(), watch('wrist') as wrist, watch('wrist', robot_id=2):
                # A second viewer of the front camera changes nothing
                assert next_cameras(robot) == ['front', 'wrist']
                send_picture(robot)
                send_picture(robot, JPEG + b' of a box', 'wrist')
                assert first.receive_bytes() == JPEG
                assert wrist.receive_bytes() == JPEG + b' of a box'
            assert next_cameras(robot) == ['front']
        assert next_cameras(robot) == []
        # One that was on its way
        assert send_picture(robot)['type'] == 'ack'


def test_robot_that_connects_later_is_asked_too(connect_robot, watch):
    with watch() as viewer:
        for _ in range(2):
            with connect_robot() as robot:
                assert next_cameras(robot) == ['front']
                send_picture(robot)
                assert viewer.receive_bytes() == JPEG
                viewer.send_text('next')


@pytest.mark.parametrize(
    'camera, jpeg',
    [
        ('back', base64.b64encode(JPEG).decode()),
        ('front', base64.b64encode(b'<svg/>').decode()),
        ('front', 'not base64'),
        ('front', ''),
        ('front', None),
    ],
)
def test_what_is_no_picture_is_refused(connect_robot, camera, jpeg):
    with connect_robot() as robot:
        assert robot.send('picture', camera=camera, jpeg=jpeg)['type'] == 'error'
        assert send_picture(robot)['type'] == 'ack'


def test_viewer_has_to_log_in(client, connect_robot):
    with (
        connect_robot() as robot,
        client.websocket_connect('/ws/robots/1/cameras/front') as socket,
    ):
        socket.send_json({'type': 'login', 'token': 'a.b.c'})
        assert receive_until_closed(socket) == ([], 'Not logged in')
        send_picture(robot)
        assert robot.waiting == []


@pytest.mark.parametrize('path', ['1/cameras/back', 'one/cameras/front'])
def test_unknown_camera_is_refused(client, path):
    with (
        pytest.raises(WebSocketDisconnect),
        client.websocket_connect(f'/ws/robots/{path}'),
    ):
        pass


# actions of a viewer -> what is sent to them, None among the actions lets waiting messages out
def send_to_viewer(*actions):
    async def run():
        socket = RecordingSocket()
        viewer = Viewer(socket, 1, 'front')
        write = asyncio.create_task(viewer.write())
        for action in actions:
            if action is None:
                await asyncio.sleep(0.01)
            else:
                action(viewer)
        viewer.send({'type': 'end'})
        with contextlib.suppress(TimeoutError):
            await asyncio.wait_for(write, 0.05)
        return socket.sent[:-1]

    return asyncio.run(run())


def test_slow_viewer_gets_only_the_newest_picture():
    def show(number):
        return lambda viewer: viewer.show(JPEG + bytes([number]))

    ready = Viewer.say_ready
    first, second, third = (JPEG + bytes([number]) for number in range(3))
    assert send_to_viewer(show(0), None, show(1), show(2)) == [first]
    assert send_to_viewer(show(0), None, show(1), show(2), ready) == [first, third]
    # Ready before there is a new one, and only once for each picture
    late = send_to_viewer(show(0), None, ready, ready, show(1), None, show(2))
    assert late == [first, second]


def test_viewer_who_does_not_read_gets_no_pile_of_pictures():
    actions = [lambda viewer: viewer.show(JPEG), Viewer.say_ready] * 50
    assert send_to_viewer(*actions) == [JPEG]


class StalledSocket:
    async def send_bytes(self, _):
        await asyncio.Event().wait()


def test_viewer_who_takes_no_pictures_is_given_up(monkeypatch):
    monkeypatch.setattr(hub_module, 'SEND_TIMEOUT_S', 0.05)

    async def run():
        viewer = Viewer(StalledSocket(), 1, 'front')
        viewer.show(JPEG)
        async with asyncio.timeout(5):
            await sockets._run_until_closed(viewer, asyncio.sleep(60))

    asyncio.run(run())


# Viewer that keeps what it is shown in shown
class Watcher(Viewer):
    def __init__(self, robot_id, camera):
        super().__init__(None, robot_id, camera)
        self.shown = []

    def show(self, jpeg):
        self.shown.append(jpeg)


def test_pictures_go_only_to_those_who_watch_that_camera_of_that_robot():
    hub = Hub()
    robots = {robot_id: RobotConnection(None) for robot_id in (1, 2)}
    for robot_id, connection in robots.items():
        hub.add_robot(robot_id, connection)
    watchers = [Watcher(2, 'front'), Watcher(2, 'wrist'), Watcher(1, 'front')]
    for watcher in watchers:
        hub.add_viewer(watcher)
    assert robots[1].cameras == ('front',)
    assert robots[2].cameras == ('front', 'wrist')
    hub.show_picture(1, 'front', b'1')
    hub.show_picture(2, 'wrist', b'2')
    assert [watcher.shown for watcher in watchers] == [[], [b'2'], [b'1']]


def test_new_connection_of_a_robot_is_asked_again():
    hub = Hub()
    hub.add_viewer(Viewer(None, 1, 'front'))
    connections = [RobotConnection(None), RobotConnection(None)]
    for connection in connections:
        hub.add_robot(1, connection)
    assert [connection.cameras for connection in connections] == [('front',), ('front',)]
    # The end of the old one, which comes late
    hub.remove_robot(1, connections[0])
    hub.add_viewer(Viewer(None, 1, 'wrist'))
    assert connections[1].cameras == ('front', 'wrist')


def test_viewer_is_closed_when_the_login_expires(watch, monkeypatch):
    read_token = sockets.read_token

    def expire_soon(*args):
        token = read_token(*args)
        return token._replace(expires_at=token.expires_at.now(token.expires_at.tzinfo))

    monkeypatch.setattr(sockets, 'read_token', expire_soon)
    with watch() as socket:
        assert receive_until_closed(socket) == ([], 'Login expired')
