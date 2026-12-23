# What the robot reports: stored once, summed up, and refused if it does not fit

import asyncio
import uuid

import pytest
from starlette.websockets import WebSocketDisconnect

from app import sockets, telemetry
from app.hub import QUEUE_SIZE, RobotConnection

STAMP = '2026-12-23T10:00:00Z'
RUN = str(uuid.UUID(int=1))
OTHER_RUN = str(uuid.UUID(int=2))
POSE = {'stamp': STAMP, 'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'linear': 0.2, 'angular': 0.0}
INSPECTION = {
    'stamp': STAMP,
    'shelf': 'shelf_A1',
    'expected_marker': 0,
    'observed_marker': 0,
    'status': 'ok',
    'focus_score': 5000.0,
    'marker_error_m': 0.02,
    'dwell_s': 1.5,
}
DELIVERY = {
    'stamp': STAMP,
    'colour': 'red',
    'source': None,
    'destination': 'loading_bay',
    'outcome': 'not_found',
    'message': 'No red box',
    'pick_attempts': 0,
    'duration_s': 80.5,
}
EVENT = {
    'stamp': STAMP,
    'level': 'warn',
    'source': 'delivery_node',
    'code': 'NOT_FOUND',
    'message': '',
}


def start_run(robot, run_id=RUN, kind='inspect', task_id=None):
    return robot.send('run_start', run_id=run_id, kind=kind, task_id=task_id, stamp=STAMP)


def get_run(client, run_id=RUN):
    return client.get(f'/runs/{run_id}').json()


@pytest.mark.parametrize('headers', [{}, {'X-Robot-Key': 'wrong'}, {'X-Robot-Key': ''}])
def test_robot_needs_its_key(client, headers):
    with (
        pytest.raises(WebSocketDisconnect),
        client.websocket_connect('/ws/robot', headers=headers),
    ):
        pass


def test_run_is_stored_and_summed_up(client, connect_robot):
    client.post('/robots/1/tasks', json={'kind': 'inspect'})
    with connect_robot() as robot:
        start_run(robot, task_id=1)
        # 5 m, then no way, then 1 m
        for x, y in ((0.0, 0.0), (3.0, 4.0), (3.0, 4.0), (3.0, 5.0)):
            robot.send('pose', run_id=RUN, data=POSE | {'x': x, 'y': y})
        # Marker 0 is read twice, marker 1 never
        for changes in (
            {},
            {},
            {'expected_marker': 1, 'observed_marker': None, 'status': 'missing'},
            {'expected_marker': 4, 'observed_marker': 4, 'marker_error_m': None},
        ):
            robot.send('inspection', run_id=RUN, data=INSPECTION | changes)
        robot.send('run_end', run_id=RUN, status='succeeded', stamp='2026-12-23T10:05:00Z')
    assert get_run(client) == {
        'id': RUN,
        'robot_id': 1,
        'task_id': 1,
        'kind': 'inspect',
        'status': 'succeeded',
        'started_at': STAMP,
        'ended_at': '2026-12-23T10:05:00Z',
        'distance_m': 6.0,
        'inspections': {'ok': 3, 'missing': 1},
        'markers_read': 2,
        'markers_total': 16,
    }


# Their squares are too large or too small for the database
def test_distance_between_far_and_close_positions(client, connect_robot):
    with connect_robot() as robot:
        start_run(robot)
        for x in (1e-170, 0.0, -1e6, 1e6):
            assert robot.send('pose', run_id=RUN, data=POSE | {'x': x})['type'] == 'ack'
        assert robot.send('pose', run_id=RUN, data=POSE | {'x': 1e200})['type'] == 'error'
    assert get_run(client)['distance_m'] == pytest.approx(3e6)


def test_run_without_reports_has_a_summary(client, connect_robot):
    with connect_robot() as robot:
        start_run(robot, kind='drive')
    run = get_run(client)
    assert (run['distance_m'], run['inspections'], run['markers_read']) == (0.0, {}, 0)
    assert (run['status'], run['ended_at']) == ('running', None)


@pytest.mark.parametrize(
    'message_type, path, data',
    [
        ('pose', 'poses', POSE),
        ('inspection', 'inspections', INSPECTION),
        ('delivery', 'deliveries', DELIVERY),
        ('event', 'events', EVENT),
    ],
)
def test_reports_are_stored_once_and_in_order(client, connect_robot, message_type, path, data):
    second = data | {'stamp': '2026-12-23T09:00:00Z'}
    with connect_robot() as robot:
        start_run(robot)
        start_run(robot, OTHER_RUN)
        robot.send(message_type, run_id=RUN, data=data)
        robot.send(message_type, run_id=RUN, data=second)
        # After a lost connection the robot sends again what was not answered
        robot.seq -= 2
        robot.send(message_type, run_id=RUN, data=data)
        robot.send(message_type, run_id=RUN, data=second)
    assert client.get(f'/runs/{RUN}/{path}').json() == [data, second]
    assert client.get(f'/runs/{RUN}/{path}?limit=1&offset=1').json() == [second]
    assert client.get(f'/runs/{OTHER_RUN}/{path}').json() == []
    assert client.get(f'/runs/{uuid.UUID(int=3)}/{path}').status_code == 404


def test_runs_can_be_filtered(client, connect_robot):
    with connect_robot() as robot, connect_robot(2) as other:
        start_run(robot, kind='drive')
        later = {'kind': 'inspect', 'task_id': None, 'stamp': '2026-12-23T11:00:00Z'}
        other.send('run_start', run_id=OTHER_RUN, **later)
    for query, ids in (
        ('', [OTHER_RUN, RUN]),
        ('?limit=1', [OTHER_RUN]),
        ('?offset=1', [RUN]),
        ('?robot_id=1', [RUN]),
        ('?kind=inspect', [OTHER_RUN]),
        ('?robot_id=1&kind=inspect', []),
    ):
        assert [run['id'] for run in client.get(f'/runs{query}').json()] == ids
    assert client.get('/runs?limit=0').status_code == 422


@pytest.mark.parametrize(
    'message, detail',
    [
        ({'type': 'dance'}, 'does not match any of the expected tags'),
        ({'type': 'pose', 'run_id': None, 'data': POSE | {'z': 1.0}}, 'pose.data.z: Extra'),
        ({'type': 'pose', 'run_id': None, 'data': POSE | {'x': float('nan')}}, 'pose.data.x'),
        ({'type': 'pose', 'run_id': None, 'data': POSE | {'x': None}}, 'pose.data.x'),
        # Time of the simulation, and time without a zone
        (
            {'type': 'pose', 'run_id': RUN, 'data': POSE | {'stamp': '1970-01-01T00:01:00Z'}},
            'pose.data.stamp',
        ),
        (
            {'type': 'pose', 'run_id': RUN, 'data': POSE | {'stamp': '2026-12-23T10:00:00'}},
            'pose.data.stamp',
        ),
        ({'type': 'event', 'run_id': RUN, 'data': EVENT | {'message': '\0'}}, 'NUL'),
        ({'type': 'event', 'run_id': RUN, 'data': EVENT | {'message': 'a' * 1001}}, '1000'),
        ({'type': 'event', 'run_id': None, 'data': EVENT}, 'event.run_id'),
        ({'type': 'run_end', 'run_id': RUN, 'status': 'lost', 'stamp': STAMP}, 'run_end.status'),
        ({'type': 'pose', 'run_id': OTHER_RUN, 'data': POSE}, f'no run {OTHER_RUN}'),
        ({'type': 'run_end', 'run_id': OTHER_RUN, 'status': 'failed', 'stamp': STAMP}, 'no run'),
        (
            {
                'type': 'run_start',
                'run_id': OTHER_RUN,
                'kind': 'drive',
                'task_id': None,
                'stamp': STAMP,
            },
            'no run',
        ),
        (
            {
                'type': 'run_start',
                'run_id': str(uuid.UUID(int=3)),
                'kind': 'drive',
                'task_id': 1,
                'stamp': STAMP,
            },
            'Task 1 was not sent to this robot',
        ),
    ],
)
def test_message_that_does_not_fit_is_refused(client, connect_robot, message, detail):
    client.post('/robots/2/tasks', json={'kind': 'inspect'})
    with connect_robot() as robot, connect_robot(2) as other:
        start_run(robot)
        start_run(other, OTHER_RUN)
        answer = robot.send(message.pop('type'), **message)
        assert answer['type'] == 'error'
        assert detail in answer['detail']
        # The connection goes on, and nothing was stored
        assert robot.send('pose', run_id=RUN, data=POSE)['type'] == 'ack'
    assert len(client.get(f'/runs/{RUN}/poses').json()) == 1
    assert client.get(f'/runs/{RUN}/events').json() == []
    assert len(client.get('/runs').json()) == 2


@pytest.mark.parametrize(
    'text',
    ['', 'hello', '[]', '7', '{"type": "pose"}', '{"seq": "a"}', '{"seq": true}', '[' * 10**5],
)
def test_text_that_is_no_message_is_refused(connect_robot, text):
    with connect_robot() as robot:
        robot.socket.send_text(text)
        answer = robot.socket.receive_json()
        assert (answer['type'], answer['seq']) == ('error', None)
        robot.socket.send_bytes(b'\xff')
        assert robot.socket.receive_json()['type'] == 'error'
        assert robot.send('pose', run_id=None, data=POSE)['type'] == 'ack'


def test_answer_to_a_message_does_not_repeat_all_of_it(connect_robot):
    with connect_robot() as robot:
        answer = robot.send('pose', run_id=None, data=POSE, **{'a' * 5000: 1})
        assert (answer['type'], len(answer['detail'])) == ('error', 1000)


# Messages that are all here at once, then the other side leaves
class EagerSocket:
    def __init__(self, count):
        self.left = count
        self.sent = []

    async def receive(self):
        if self.left:
            self.left -= 1
            return {'type': 'websocket.receive', 'text': '{}'}
        await asyncio.sleep(0.05)
        return {'type': 'websocket.disconnect', 'code': 1000}

    async def send_json(self, message):
        self.sent.append(message['type'])


# The answers must not pile up until the connection counts as too slow
def test_many_refused_messages_are_all_answered():
    async def run():
        socket = EagerSocket(2 * QUEUE_SIZE)
        connection = RobotConnection(socket)
        listen = sockets._listen_to_robot(socket, 1, connection)
        await sockets._run_until_closed(connection, listen)
        return socket.sent

    assert asyncio.run(run()) == ['error'] * 2 * QUEUE_SIZE


def test_runs_that_never_ended_are_given_up(client, connect_robot):
    third_run = str(uuid.UUID(int=3))
    with connect_robot() as robot, connect_robot(2) as other:
        start_run(other, third_run)
        start_run(robot)
        start_run(robot, OTHER_RUN)
        assert get_run(client)['status'] == 'lost'
        # Sent again after a lost connection, which must not end the run that came after it
        start_run(robot)
        assert get_run(client, OTHER_RUN)['status'] == 'running'
        # The robot does know how it ended
        robot.send('run_end', run_id=RUN, status='cancelled', stamp=STAMP)
        assert get_run(client)['status'] == 'cancelled'
    with connect_robot(ready=False) as robot:
        robot.send('ready', run_id=OTHER_RUN, task_id=None)
        assert get_run(client, OTHER_RUN)['status'] == 'running'
        robot.send('ready', run_id=None, task_id=None)
        assert get_run(client, OTHER_RUN)['status'] == 'lost'
    assert get_run(client, third_run)['status'] == 'running'


def test_run_ends_only_once(client, connect_robot):
    with connect_robot() as robot:
        start_run(robot)
        robot.send('run_end', run_id=RUN, status='failed', stamp=STAMP)
        again = robot.send('run_end', run_id=RUN, status='failed', stamp='2026-12-23T11:00:00Z')
        assert again['type'] == 'ack'
        answer = robot.send('run_end', run_id=RUN, status='succeeded', stamp=STAMP)
        assert answer['detail'] == f'Run {RUN} has already failed'
    assert get_run(client)['ended_at'] == STAMP


def test_new_connection_takes_the_place_of_the_last(client, connect_robot):
    with connect_robot() as old, connect_robot() as new:
        with pytest.raises(WebSocketDisconnect) as closed:
            old.receive()
        assert closed.value.reason == 'Connected again'
        assert client.get('/robots').json()[0]['online']
        client.post('/robots/1/tasks', json={'kind': 'inspect'})
        assert new.receive()['type'] == 'task'


def test_robots_are_online_while_connected(client, connect_robot):
    def list_robots():
        return [(robot['name'], robot['online']) for robot in client.get('/robots').json()]

    assert client.get('/robots').json()[0]['last_seen_at'] is None
    with connect_robot():
        assert list_robots() == [('robot_1', True), ('robot_2', False)]
    assert list_robots() == [('robot_1', False), ('robot_2', False)]
    assert client.get('/robots').json()[0]['last_seen_at'] is not None


# Without an answer the robot keeps the message and sends it again later
def test_message_is_not_answered_if_the_database_fails(connect_robot, monkeypatch):
    async def fail(*_):
        raise OSError('No database')

    answers = []
    with pytest.raises(OSError, match='No database'), connect_robot() as robot:
        start_run(robot)
        monkeypatch.setattr(telemetry, 'store', fail)
        robot.socket.send_json({'type': 'pose', 'seq': 9, 'run_id': RUN, 'data': POSE})
        answers.append(robot.socket.receive_json())
    assert answers == []
