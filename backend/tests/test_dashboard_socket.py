# What a dashboard hears, and when its connection is closed

import asyncio
import contextlib
import datetime as dt

import pytest
from starlette.websockets import WebSocketDisconnect
from test_robot_socket import EVENT, POSE, RUN, start_run

from app import hub as hub_module
from app import sockets
from app.hub import QUEUE_SIZE, Connection, Hub
from app.security import make_token


def receive_until_closed(socket):
    messages = []
    with pytest.raises(WebSocketDisconnect) as closed:
        while True:
            messages.append(socket.receive_json())
    return messages, closed.value.reason


@pytest.mark.parametrize(
    'text',
    [
        '',
        'hello',
        '[]',
        '{}',
        '{"token": 1}',
        '{"token": "a.b.c"}',
        '{"token": "\\ud800"}',
        '[' * 10**5,
    ],
)
def test_dashboard_has_to_log_in(client, connect_robot, text):
    with connect_robot(), client.websocket_connect('/ws/dashboard') as socket:
        socket.send_text(text)
        assert receive_until_closed(socket) == ([], 'Not logged in')


def test_token_of_an_unknown_user_is_refused(client, settings):
    with client.websocket_connect('/ws/dashboard') as socket:
        socket.send_json({'type': 'login', 'token': make_token(2, settings)[0]})
        assert receive_until_closed(socket) == ([], 'Not logged in')


def test_dashboard_that_never_logs_in_is_closed(client, monkeypatch):
    monkeypatch.setattr(sockets, 'LOGIN_TIMEOUT_S', 0.05)
    with client.websocket_connect('/ws/dashboard') as socket:
        assert receive_until_closed(socket) == ([], 'Not logged in')


def test_dashboard_may_leave_before_it_logs_in(client):
    with client.websocket_connect('/ws/dashboard'):
        pass


def test_connection_ends_when_the_login_expires(client, settings, connect_dashboard, monkeypatch):
    expires_at = dt.datetime.now(dt.UTC) + dt.timedelta(seconds=0.5)
    token = sockets.Token(1, expires_at)
    monkeypatch.setattr(sockets, 'read_token', lambda *_: token)
    with connect_dashboard() as socket:
        assert receive_until_closed(socket) == ([], 'Login expired')
        assert dt.datetime.now(dt.UTC) >= expires_at


def test_dashboard_hears_what_happens(client, connect_robot, connect_dashboard):
    with connect_dashboard() as first, connect_dashboard() as second:
        with connect_robot() as robot:
            task = client.post('/robots/1/tasks', json={'kind': 'inspect'}).json()
            start_run(robot, task_id=1)
            robot.send('pose', run_id=RUN, data=POSE)
            robot.send('event', run_id=RUN, data=EVENT)
            robot.seq -= 1
            robot.send('event', run_id=RUN, data=EVENT)
            robot.send('pose', run_id=None, data=POSE)
            robot.send('run_end', run_id=RUN, status='failed', stamp=POSE['stamp'])
        for socket in (first, second):
            heard = [socket.receive_json() for _ in range(9)]
            assert heard[0] == {'type': 'robot', 'robot_id': 1, 'online': True}
            assert [message['task']['status'] for message in heard[1:3]] == ['pending', 'sent']
            assert heard[2] == {'type': 'task', 'task': task}
            assert (heard[3]['type'], heard[3]['run']['status']) == ('run', 'running')
            # The event that was sent twice is heard once
            assert heard[4:7] == [
                {'type': 'pose', 'robot_id': 1, 'run_id': RUN, 'data': POSE},
                {'type': 'event', 'robot_id': 1, 'run_id': RUN, 'data': EVENT},
                {'type': 'pose', 'robot_id': 1, 'run_id': None, 'data': POSE},
            ]
            assert heard[7]['run'] == client.get('/runs').json()[0]
            assert heard[8] == {'type': 'robot', 'robot_id': 1, 'online': False}


def test_new_dashboard_is_told_where_the_robots_are(connect_robot, connect_dashboard):
    with connect_robot() as robot, connect_robot(2):
        for x in (1.0, 2.0):
            robot.send('pose', run_id=None, data=POSE | {'x': x})
        with connect_dashboard() as socket:
            assert [socket.receive_json() for _ in range(3)] == [
                {'type': 'robot', 'robot_id': 1, 'online': True},
                {'type': 'robot', 'robot_id': 2, 'online': True},
                {'type': 'pose', 'robot_id': 1, 'run_id': None, 'data': POSE | {'x': 2.0}},
            ]


def test_position_of_a_robot_that_left_is_forgotten(connect_robot, connect_dashboard):
    with connect_robot() as robot:
        robot.send('pose', run_id=None, data=POSE)
    with connect_robot() as robot, connect_dashboard() as socket:
        assert socket.receive_json() == {'type': 'robot', 'robot_id': 1, 'online': True}
        robot.send('pose', run_id=None, data=POSE | {'x': 3.0})
        assert socket.receive_json()['data']['x'] == 3.0


def test_dashboards_hear_of_lost_runs(connect_robot, connect_dashboard):
    with connect_robot() as robot:
        start_run(robot)
        with connect_dashboard() as socket:
            robot.send('ready', run_id=None, task_id=None)
            assert socket.receive_json()['type'] == 'robot'
            assert socket.receive_json()['run']['status'] == 'lost'


def test_nothing_is_sent_to_a_dashboard_that_left():
    async def run():
        hub, socket = Hub(), RecordingSocket()
        connection = Connection(socket)
        hub.add_dashboard(connection)
        hub.broadcast({'number': 1})
        hub.remove_dashboard(connection)
        hub.broadcast({'number': 2})
        with contextlib.suppress(TimeoutError):
            await asyncio.wait_for(connection.write(), 0.1)
        connection.close(1000, 'Done')
        connection.send({'number': 3})
        await connection.write()
        return socket.sent

    assert asyncio.run(run()) == [{'type': 'logged_in'}, {'number': 1}, (1000, 'Done')]


class RecordingSocket:
    def __init__(self):
        self.sent = []

    async def send_bytes(self, data):
        self.sent.append(data)

    async def send_json(self, message):
        self.sent.append(message)

    async def close(self, code, reason):
        self.sent.append((code, reason))


# messages that all wait before the first can be sent -> what is sent in the end
def send_late(messages):
    async def run():
        socket = RecordingSocket()
        connection = Connection(socket)
        for message in messages:
            connection.send(message)
        with contextlib.suppress(TimeoutError):
            await asyncio.wait_for(connection.write(), 0.2)
        return socket.sent

    return asyncio.run(run())


def test_slow_connection_is_closed_instead_of_filling_the_memory():
    messages = [{'number': number} for number in range(QUEUE_SIZE)]
    assert send_late(messages) == messages
    assert send_late([*messages, {}, {}]) == [(1013, 'Too slow')]


class StalledSocket:
    async def send_json(self, _):
        await asyncio.Event().wait()


def run_connection(listen):
    async def run():
        connection = Connection(StalledSocket())
        connection.send({})
        await sockets._run_until_closed(connection, listen)

    asyncio.run(asyncio.wait_for(run(), 5))


# Or else it would be kept for ever
def test_connection_that_takes_no_messages_is_ended(monkeypatch):
    monkeypatch.setattr(hub_module, 'SEND_TIMEOUT_S', 0.05)
    run_connection(asyncio.sleep(60))


# The database driver raises it too, which must reach the log
def test_timeout_while_listening_is_not_hidden():
    async def listen():
        raise TimeoutError('database')

    with pytest.raises(TimeoutError, match='database'):
        run_connection(listen())
