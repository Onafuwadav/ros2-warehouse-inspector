# Tasks: what is refused, and the queue that gives a robot one at a time

import asyncio

import pytest
from sqlalchemy import select

from app import tasks
from app.database import make_engine, make_sessions
from app.hub import Hub, RobotConnection
from app.messages import Ready, TaskReport
from app.models import Task
from app.schemas import DriveIn

DRIVE = {'kind': 'drive', 'x': 2.4, 'y': 0.1, 'yaw': 1.0}
REPORT = TaskReport(type='task_status', seq=1, task_id=1, status='running')
READY = Ready(type='ready', seq=1, run_id=None, task_id=None)


def add_task(client, robot_id=1, **task):
    answer = client.post(f'/robots/{robot_id}/tasks', json=task or DRIVE)
    assert answer.status_code == 201, answer.text
    return answer.json()


# Statuses of robot 1's tasks in the order they were added
def list_statuses(client):
    return [task['status'] for task in client.get('/robots/1/tasks').json()][::-1]


@pytest.mark.parametrize(
    'task, stored',
    [
        ({'kind': 'drive', 'x': 1, 'y': 0}, {'x': 1.0, 'y': 0.0, 'yaw': 0.0}),
        ({'kind': 'inspect'}, {'shelves': [], 'laps': 1}),
        (
            {'kind': 'move_box', 'colour': 'red', 'destination': 'loading_bay'},
            {'colour': 'red', 'sources': [], 'destination': 'loading_bay'},
        ),
        (
            {
                'kind': 'move_box',
                'colour': 'green',
                'sources': ['offloading_bay'],
                'destination': 'shelf_A2',
            },
            {'colour': 'green', 'sources': ['offloading_bay'], 'destination': 'shelf_A2'},
        ),
    ],
)
def test_task_waits_while_the_robot_is_offline(client, task, stored):
    added = add_task(client, **task)
    assert (added['kind'], added['params']) == (task['kind'], stored)
    assert (added['status'], added['created_by']) == ('pending', 1)
    assert client.get('/robots/1/tasks').json() == [added]


@pytest.mark.parametrize(
    'task, reason',
    [
        # Inside shelf A1, and outside the building
        ({'kind': 'drive', 'x': 2.4, 'y': 1.2}, 'does not fit at (2.40, 1.20)'),
        ({'kind': 'drive', 'x': 100, 'y': 0}, 'does not fit'),
        ({'kind': 'drive', 'x': 1}, 'Field required'),
        ({'kind': 'inspect', 'shelves': ['shelf_C1']}, "no shelf 'shelf_C1'"),
        ({'kind': 'inspect', 'shelves': ['loading_bay']}, "no shelf 'loading_bay'"),
        ({'kind': 'inspect', 'laps': 0}, 'greater than or equal to 1'),
        ({'kind': 'inspect', 'laps': 101}, 'less than or equal to 100'),
        ({'kind': 'inspect', 'lap': 2}, 'Extra inputs are not permitted'),
        (
            {'kind': 'move_box', 'colour': 'pink', 'destination': 'shelf_A1'},
            "no colour 'pink', only red, yellow, green, purple",
        ),
        (
            {'kind': 'move_box', 'colour': 'red', 'destination': 'shelf_C1'},
            "no station 'shelf_C1'",
        ),
        (
            {
                'kind': 'move_box',
                'colour': 'red',
                'sources': ['shelf_C1'],
                'destination': 'shelf_A1',
            },
            "no station 'shelf_C1'",
        ),
        (
            {
                'kind': 'move_box',
                'colour': 'red',
                'sources': ['shelf_A2', 'shelf_A1'],
                'destination': 'shelf_A1',
            },
            "'shelf_A1' is both a source and the destination",
        ),
        ({'kind': 'dance'}, 'does not match any of the expected tags'),
    ],
)
def test_impossible_task_is_refused(client, task, reason):
    answer = client.post('/robots/1/tasks', json=task)
    assert answer.status_code == 422
    assert reason in answer.text
    assert client.get('/robots/1/tasks').json() == []


# The answer must not repeat them, since JSON cannot hold them
@pytest.mark.parametrize('number', ['NaN', '1e999'])
def test_not_a_number_is_refused(client, number):
    body = f'{{"kind": "drive", "x": {number}, "y": 0}}'
    headers = {'Content-Type': 'application/json'}
    answer = client.post('/robots/1/tasks', content=body, headers=headers)
    assert answer.status_code == 422
    assert 'finite number' in answer.text


def test_open_tasks_can_be_listed_apart(client):
    first, second, third = (add_task(client)['id'] for _ in range(3))
    client.post(f'/tasks/{second}/cancel')
    listed = client.get('/robots/1/tasks?only_open=true').json()
    assert [task['id'] for task in listed] == [third, first]
    assert len(client.get('/robots/1/tasks').json()) == 3


def test_unknown_robot_or_task_is_not_found(client):
    assert client.post('/robots/3/tasks', json=DRIVE).status_code == 404
    assert client.post('/tasks/1/cancel').status_code == 404


def test_robot_gets_one_task_after_the_other(client, connect_robot):
    add_task(client)
    with connect_robot() as robot:
        first = robot.receive()
        assert (first['type'], first['task']['id'], first['task']['params']['x']) == (
            'task',
            1,
            2.4,
        )
        assert add_task(client)['status'] == 'pending'
        assert add_task(client, robot_id=2)['status'] == 'pending'
        robot.send('task_status', task_id=1, status='running')
        assert list_statuses(client) == ['running', 'pending']
        robot.send('task_status', task_id=1, status='failed', detail='Stuck')
        assert robot.receive()['task']['id'] == 2
        assert list_statuses(client) == ['failed', 'sent']
        assert client.get('/robots/1/tasks').json()[1]['detail'] == 'Stuck'
        # The third task is the other robot's
        robot.send('task_status', task_id=2, status='succeeded')
        assert add_task(client)['status'] == 'sent'
        assert robot.receive()['task']['id'] == 4


def test_robot_gets_nothing_before_it_is_ready(client, connect_robot):
    with connect_robot(ready=False) as robot:
        assert add_task(client)['status'] == 'pending'
        robot.send('ready', run_id=None, task_id=None)
        assert robot.receive()['task']['id'] == 1


# Or else two changes at the same time could both find the robot free
@pytest.mark.parametrize(
    'change',
    [
        lambda session, user: tasks.send_next(session, Hub(), 1),
        lambda session, user: tasks.cancel_task(session, Hub(), 1),
        lambda session, user: tasks.add_task(session, Hub(), 1, user, DriveIn(**DRIVE)),
        lambda session, user: tasks.store_status(session, Hub(), 1, REPORT),
        lambda session, user: tasks.resume(session, Hub(), 1, RobotConnection(None), READY),
    ],
)
def test_changes_to_the_tasks_of_a_robot_wait_for_each_other(
    client, connect_robot, settings, change
):
    with connect_robot():
        assert add_task(client)['status'] == 'sent'

    async def run():
        engine = make_engine(settings)
        async with make_sessions(engine)() as first, make_sessions(engine)() as second:
            await tasks.lock_robot(first, 1)
            waiting = asyncio.create_task(change(second, 1))
            done, _ = await asyncio.wait([waiting], timeout=0.2)
            assert not done
            status = await first.scalar(select(Task.status))
            await first.commit()
            await waiting
            # Nothing was changed before the wait
            assert status == 'sent'
        await engine.dispose()

    asyncio.run(run())


def test_task_sent_by_someone_else_is_not_sent_again(client, settings):
    class RecordingRobot(RobotConnection):
        def send(self, message):
            sent.append(message['task']['id'])

    async def run():
        engine, hub, robot = make_engine(settings), Hub(), RecordingRobot(None)
        robot.ready = True
        hub.add_robot(1, robot)
        async with make_sessions(engine)() as first, make_sessions(engine)() as second:
            task = await first.get(Task, 1)
            assert task.status == 'pending'
            await first.commit()
            await tasks.send_next(second, hub, 1)
            await tasks.send_next(first, hub, 1)
        await engine.dispose()

    sent = []
    add_task(client)
    asyncio.run(run())
    assert sent == [1]


def test_robot_hears_of_no_cancel_before_it_is_ready(client, connect_robot):
    with connect_robot():
        add_task(client)
    with connect_robot(ready=False) as robot:
        assert client.post('/tasks/1/cancel').json()['status'] == 'cancelling'
        # Its answer would come after the cancel
        robot.send('dance')
        assert robot.waiting == []


def test_dashboards_hear_of_every_change_to_a_task(client, connect_robot, connect_dashboard):
    def hear():
        while (message := dashboard.receive_json())['type'] != 'task':
            pass
        return message['task']['id'], message['task']['status']

    with connect_dashboard() as dashboard:
        add_task(client)
        assert hear() == (1, 'pending')
        with connect_robot() as robot:
            assert hear() == (1, 'sent')
            robot.send('task_status', task_id=1, status='running')
            assert hear() == (1, 'running')
            client.post('/tasks/1/cancel')
            assert hear() == (1, 'cancelling')
        with connect_robot():
            assert hear() == (1, 'cancelled')


def test_waiting_task_is_cancelled_at_once(client):
    add_task(client)
    assert client.post('/tasks/1/cancel').json()['status'] == 'cancelled'
    assert client.post('/tasks/1/cancel').status_code == 409


def test_running_task_is_cancelled_by_the_robot(client, connect_robot):
    with connect_robot() as robot:
        add_task(client)
        add_task(client)
        assert robot.receive()['type'] == 'task'
        assert client.post('/tasks/1/cancel').json()['status'] == 'cancelling'
        assert robot.receive() == {'type': 'cancel_task', 'task_id': 1}
        # The robot had started the task before it heard of this
        robot.send('task_status', task_id=1, status='running')
        assert robot.receive() == {'type': 'cancel_task', 'task_id': 1}
        assert list_statuses(client) == ['cancelling', 'pending']
        robot.send('task_status', task_id=1, status='cancelled')
        assert list_statuses(client) == ['cancelled', 'sent']
        assert robot.receive()['task']['id'] == 2


# How a task was left, and whether the robot still has it when it is back
@pytest.mark.parametrize(
    'reports, cancel, still_on_it, status, message',
    [
        ([], False, False, 'sent', 'task'),
        ([], False, True, 'sent', None),
        (['running'], False, False, 'failed', None),
        (['running'], False, True, 'running', None),
        (['running'], True, False, 'cancelled', None),
        (['running'], True, True, 'cancelling', 'cancel_task'),
    ],
)
def test_tasks_go_on_after_a_lost_connection(
    client, connect_robot, reports, cancel, still_on_it, status, message
):
    with connect_robot() as robot:
        add_task(client)
        for report in reports:
            robot.send('task_status', task_id=1, status=report)
    if cancel:
        assert client.post('/tasks/1/cancel').json()['status'] == 'cancelling'
    with connect_robot(ready=False) as robot:
        robot.send('ready', run_id=None, task_id=1 if still_on_it else None)
        assert [waiting['type'] for waiting in robot.waiting] == ([message] if message else [])
        assert list_statuses(client) == [status]
        detail = client.get('/robots/1/tasks').json()[0]['detail']
        assert detail == (
            'The robot restarted before the task ended' if status == 'failed' else ''
        )


def test_task_reports_that_do_not_fit_are_refused(client, connect_robot):
    add_task(client)
    add_task(client, robot_id=2)
    with connect_robot(2) as other, connect_robot(ready=False) as robot:
        assert other.receive()['task']['id'] == 2
        # Not sent yet, sent to another robot, and unknown
        for task_id in (1, 2, 3):
            answer = robot.send('task_status', task_id=task_id, status='running')
            assert answer['detail'] == f'Task {task_id} was not sent to this robot'
        robot.send('ready', run_id=None, task_id=None)
        for status in ('running', 'succeeded', 'running', 'succeeded'):
            assert robot.send('task_status', task_id=1, status=status)['type'] == 'ack'
        assert list_statuses(client) == ['succeeded']
        answer = robot.send('task_status', task_id=1, status='failed')
        assert answer['detail'] == 'Task 1 has already succeeded'
