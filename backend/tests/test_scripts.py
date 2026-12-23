# Migrations, manage.py, the pretend robot, and names shared with the ROS interfaces

import asyncio
import contextlib
import getpass
import json
import math
import os
import re
import signal
import socket
import subprocess
import sys
import threading
import time
import uuid

import httpx2
import pytest
import uvicorn
from conftest import ROBOT_KEYS, run_sql
from fastapi.testclient import TestClient
from sqlalchemy import select
from test_robot_socket import DELIVERY, EVENT, INSPECTION, OTHER_RUN, POSE, RUN, STAMP, start_run

import export_demo
import manage
import pretend_robot
from alembic import command
from app import main, schemas
from app.config import BACKEND_DIR, Settings
from app.main import create_app
from app.models import (
    NAME_LENGTH,
    TEXT_LENGTH,
    DeliveryOutcome,
    EventLevel,
    InspectionStatus,
    Kind,
    Robot,
    RunStatus,
    TaskStatus,
    User,
)
from app.security import check_password, hash_robot_key
from app.warehouse import load_warehouse

ROS_SRC = BACKEND_DIR.parent / 'ros2_ws' / 'src'
DASHBOARD = BACKEND_DIR.parent / 'dashboard'


# Raises an error if the models have changed without a migration
def test_migrations_make_the_tables_of_the_models(client, alembic_config):
    command.check(alembic_config)
    command.downgrade(alembic_config, 'base')
    command.upgrade(alembic_config, 'head')
    command.check(alembic_config)


@pytest.mark.parametrize(
    'path, enum, first',
    [
        ('msg/InspectionResult.msg', InspectionStatus, 'OK'),
        ('action/MoveBox.action', DeliveryOutcome, 'DELIVERED'),
        ('msg/RunEvent.msg', EventLevel, 'INFO'),
    ],
)
def test_names_are_those_of_the_ros_interfaces(path, enum, first):
    text = (ROS_SRC / 'inspector_interfaces' / path).read_text()
    names = re.findall(r'^uint8 (\w+) ?= ?(\d+)', text, re.MULTILINE)
    assert names[0] == (first, '0')
    assert [name.lower() for name, _ in names] == list(enum)


# The bridge cuts longer texts, or else the backend would refuse the whole report
def test_bridge_knows_the_longest_texts():
    text = (ROS_SRC / 'inspector_bridge' / 'inspector_bridge' / 'conversions.py').read_text()
    lengths = dict(re.findall(r'^(\w+)_LENGTH = (\d+)', text, re.MULTILINE))
    assert lengths == {'NAME': str(NAME_LENGTH), 'TEXT': str(TEXT_LENGTH)}


def test_dashboard_knows_the_fields_of_the_backend():
    text = (DASHBOARD / 'src' / 'types.ts').read_text()
    fields = {}
    for name, parent, body in re.findall(
        r'^export interface (\w+)(?: extends (\w+))? \{\n(.*?)^\}', text, re.MULTILINE | re.DOTALL
    ):
        own = re.findall(r'^  (\w+): ', body, re.MULTILINE)
        fields[name] = {*fields.get(parent, ()), *own}
    for name, schema in {
        'SavedMap': schemas.MapOut,
        'Warehouse': schemas.WarehouseOut,
        'Waypoint': schemas.WaypointOut,
        'Station': schemas.StationOut,
        'Robot': schemas.RobotOut,
        'Task': schemas.TaskOut,
        'Run': schemas.RunOut,
        'RunSummary': schemas.RunSummary,
        'Pose': schemas.PoseData,
        'Inspection': schemas.InspectionData,
        'Delivery': schemas.DeliveryData,
        'RobotEvent': schemas.EventData,
    }.items():
        assert fields[name] == set(schema.model_fields), name


@pytest.mark.parametrize(
    'name, values',
    [
        ('Kind', Kind),
        ('TaskStatus', TaskStatus),
        ('RunStatus', RunStatus),
        ('InspectionStatus', InspectionStatus),
        ('DeliveryOutcome', DeliveryOutcome),
        ('EventLevel', EventLevel),
    ],
)
def test_dashboard_knows_the_words_of_the_backend(name, values):
    text = (DASHBOARD / 'src' / 'types.ts').read_text()
    (union,) = re.findall(rf'^export type {name} =(.*?)\n\n', text, re.MULTILINE | re.DOTALL)
    assert re.findall(r"'(\w+)'", union) == list(values)


def test_demo_of_the_dashboard_is_up_to_date():
    demo = json.loads((DASHBOARD / 'public' / 'demo.json').read_text())
    pairs = [(demo['warehouse'], schemas.WarehouseOut)]
    for part in demo['runs']:
        pairs.append((part['run'], schemas.RunSummary))
        for name, (_, schema) in export_demo.REPORTS.items():
            pairs += [(row, schema) for row in part[name]]
    for data, schema in pairs:
        assert set(schema.model_validate(data).model_dump()) == set(data)
    assert len(pairs) > 100


def test_wrong_settings_are_refused_without_showing_them():
    with pytest.raises(ValueError, match='jwt_secret') as refused:
        Settings(_env_file=None, database_url='postgresql+asyncpg://localhost', jwt_secret='short')
    assert 'short' not in str(refused.value).replace('too_short', '')


def run_manage(monkeypatch, settings, *args, passwords=()):
    answers = iter(passwords)
    monkeypatch.setattr(getpass, 'getpass', lambda _: next(answers))
    monkeypatch.setattr(manage, 'Settings', lambda: settings)
    monkeypatch.setattr(sys, 'argv', ['manage.py', *args])
    manage.main()


def test_users_and_robots_can_be_added(client, settings, monkeypatch, capsys):
    run_manage(
        monkeypatch, settings, 'add-user', 'You@example.com', passwords=['long password'] * 2
    )
    (password_hash,) = run_sql(
        settings, select(User.password_hash).filter_by(email='you@example.com')
    )
    assert check_password('long password', password_hash[0])
    run_manage(monkeypatch, settings, 'add-robot', 'waffle')
    key = capsys.readouterr().out.split()[-1]
    assert len(key) >= 32
    assert run_sql(settings, select(Robot.key_hash).filter_by(name='waffle')) == [
        (hash_robot_key(key),)
    ]


def test_password_and_key_can_be_replaced(client, settings, monkeypatch, capsys):
    run_manage(
        monkeypatch, settings, 'new-password', 'Me@example.com', passwords=['new password'] * 2
    )
    login = {'email': 'me@example.com', 'password': 'new password'}
    assert client.post('/auth/login', json=login).status_code == 200
    run_manage(monkeypatch, settings, 'new-key', 'robot_1')
    key = capsys.readouterr().out.split()[-1]
    hashes = run_sql(settings, select(Robot.key_hash).order_by(Robot.id))
    assert hashes == [(hash_robot_key(key),), (hash_robot_key(ROBOT_KEYS[2]),)]


@pytest.mark.parametrize(
    'args, passwords, reason',
    [
        (['add-user', 'you'], [], 'not an email address'),
        (['add-user', '@' * 321], [], 'not an email address'),
        (['add-user', 'you@example.com'], ['short'], '12 to 200 characters'),
        (['add-user', 'you@example.com'], ['a' * 201], '12 to 200 characters'),
        (['add-user', 'you@example.com'], ['long password', 'long passwort'], 'not the same'),
        (['add-user', 'ME@example.com'], ['long password'] * 2, "'me@example.com' exists already"),
        (['new-password', 'you@example.com'], ['long password'] * 2, "no 'you@example.com'"),
        (['add-robot', 'robot_1'], [], 'exists already'),
        (['add-robot', ''], [], '1 to 64'),
        (['add-robot', 'a' * 65], [], '1 to 64'),
        (['new-key', 'robot_3'], [], "no 'robot_3'"),
    ],
)
def test_wrong_users_and_robots_are_refused(
    client, settings, monkeypatch, capsys, args, passwords, reason
):
    tables = select(User.email, User.password_hash), select(Robot.name, Robot.key_hash)
    before = [run_sql(settings, table) for table in tables]
    with pytest.raises(SystemExit) as stopped:
        run_manage(monkeypatch, settings, *args, passwords=passwords)
    assert reason in str(stopped.value) + capsys.readouterr().err
    assert [run_sql(settings, table) for table in tables] == before


def test_health(client, settings):
    assert client.get('/health').json() == {'status': 'ok'}
    assert client.get('/ready').json() == {'status': 'ok'}
    # Nothing listens on port 1
    offline = settings.model_copy(
        update={'database_url': type(settings.database_url)('postgresql+asyncpg://localhost:1/a')}
    )
    with TestClient(create_app(offline)) as client:
        assert client.get('/health').status_code == 200
        assert client.get('/ready').status_code == 503


def test_planned_path_goes_around_the_shelves():
    warehouse = load_warehouse(ROS_SRC / 'inspector_bringup')
    goal = (9.6, 2.301)
    path = pretend_robot.plan(warehouse, (9.6, 0.099), goal)
    assert path[0] == pytest.approx((9.6, 0.099))
    assert path[-1] == goal
    assert all(warehouse.fits(*point) for point in path)
    with pytest.raises(ValueError, match='No path'):
        pretend_robot.plan(warehouse, (0.0, 0.0), (2.4, 1.2))


# Real server -> client of its API
@contextlib.contextmanager
def serve(client, settings):
    listener = socket.create_server(('127.0.0.1', 0))
    server = uvicorn.Server(uvicorn.Config(create_app(settings), log_level='warning'))
    thread = threading.Thread(target=server.run, kwargs={'sockets': [listener]})
    thread.start()
    address = f'http://127.0.0.1:{listener.getsockname()[1]}'
    try:
        with httpx2.Client(base_url=address, headers=client.headers) as api:
            yield api
    finally:
        server.should_exit = True
        thread.join()


def robot_url(api):
    return f'ws://{api.base_url.host}:{api.base_url.port}/ws/robot'


# Real server with the pretend robot connected to it -> client of its API
@contextlib.contextmanager
def serve_robot(client, settings, speed_up):
    # Ends when the server does
    def run_robot(url):
        with pytest.raises(SystemExit, match='closed the connection'):
            asyncio.run(pretend_robot.connect_and_run(url, ROBOT_KEYS[1], speed_up))

    with serve(client, settings) as api:
        thread = threading.Thread(target=run_robot, args=(robot_url(api),))
        thread.start()
        yield api
    thread.join()


# Waits until robot 1's tasks have these statuses, in the order they were added
def wait_for(api, *expected):
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        statuses = [task['status'] for task in api.get('/robots/1/tasks').json()][::-1]
        if statuses == list(expected):
            return
        time.sleep(0.05)
    pytest.fail(f'The tasks are {statuses} and not {expected}')


def test_pretend_robot_does_its_tasks(client, settings):
    for task in (
        {'kind': 'drive', 'x': 9.6, 'y': 2.301},
        {'kind': 'inspect', 'shelves': ['shelf_A4'], 'laps': 2},
        {'kind': 'move_box', 'colour': 'red', 'destination': 'loading_bay'},
    ):
        client.post('/robots/1/tasks', json=task)
    with serve_robot(client, settings, 200.0) as api:
        wait_for(api, 'succeeded', 'succeeded', 'succeeded')
    moved, inspected, drove = (
        client.get(f'/runs/{run["id"]}').json() for run in client.get('/runs').json()
    )
    assert {run['status'] for run in (moved, inspected, drove)} == {'succeeded'}
    # At least the straight line
    assert drove['distance_m'] >= math.dist((0, 0), (9.6, 2.301))
    assert sum(inspected['inspections'].values()) == 4
    (delivery,) = client.get(f'/runs/{moved["id"]}/deliveries').json()
    assert (delivery['outcome'], delivery['destination']) == ('delivered', 'loading_bay')


def test_pretend_robot_can_be_stopped(client, settings):
    for _ in range(2):
        client.post('/robots/1/tasks', json={'kind': 'inspect'})
    with serve_robot(client, settings, 1.0) as api:
        wait_for(api, 'running', 'pending')
        api.post('/tasks/1/cancel')
        wait_for(api, 'cancelled', 'running')
        api.post('/tasks/2/cancel')
        wait_for(api, 'cancelled', 'cancelled')
    assert [run['status'] for run in client.get('/runs').json()] == ['cancelled', 'cancelled']


def test_pretend_robot_ends_with_ctrl_c_during_a_task(client, settings):
    client.post('/robots/1/tasks', json={'kind': 'inspect'})
    with serve(client, settings) as api:
        robot = subprocess.Popen(
            [sys.executable, BACKEND_DIR / 'pretend_robot.py', '--url', robot_url(api)],
            env=os.environ | {'ROBOT_KEY': ROBOT_KEYS[1]},
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        try:
            wait_for(api, 'running')
            robot.send_signal(signal.SIGINT)
            out, errors = robot.communicate(timeout=10)
        finally:
            robot.kill()
            robot.wait()
    assert (robot.returncode, out.splitlines()[-1], errors) == (0, 'Stopped', '')
    # The task was cut off, and nobody cancelled it
    assert 'cancelled' not in out


@pytest.mark.parametrize(
    'url, reason',
    [
        ('http://localhost', 'Cannot connect'),
        ('ws://localhost:1', 'Cannot connect'),
        ('ws://a..b', 'Cannot connect'),
        ('ws://localhost:abc', '--url: Port'),
        ('ws://localhost:99999', '--url: Port'),
    ],
)
def test_wrong_address_is_explained(monkeypatch, capsys, url, reason):
    monkeypatch.setenv('ROBOT_KEY', 'key')
    # A proxy would answer in place of the address
    monkeypatch.setenv('no_proxy', '*')
    monkeypatch.setattr(sys, 'argv', ['pretend_robot.py', '--url', url])
    with pytest.raises(SystemExit) as stopped:
        pretend_robot.main()
    assert reason in str(stopped.value) + capsys.readouterr().err


def test_server_is_started_with_its_limits(monkeypatch, settings):
    started = {}
    changed = settings.model_copy(update={'listen_host': '0.0.0.0', 'port': 1234})
    monkeypatch.setattr(main, 'Settings', lambda: changed)
    monkeypatch.setattr(uvicorn, 'run', lambda _, **options: started.update(options))
    main.main()
    assert (started['host'], started['port']) == ('0.0.0.0', 1234)
    # 64 kB per message, and 5 s for connections that do not close
    assert (started['ws_max_size'], started['timeout_graceful_shutdown']) == (65536, 5)


def test_runs_can_be_exported_for_the_demo(client, connect_robot, settings, monkeypatch, tmp_path):
    monkeypatch.setattr(export_demo, 'Settings', lambda: settings)
    file = tmp_path / 'demo.json'
    file.write_text('old')

    def export(*runs):
        monkeypatch.setattr(sys, 'argv', ['export_demo.py', *runs, '--output', str(file)])
        export_demo.main()
        return json.loads(file.read_text())

    with connect_robot() as robot:
        for run in (RUN, OTHER_RUN):
            start_run(robot, run)
            for x in (0.00049, 1.23456):
                robot.send('pose', run_id=run, data=POSE | {'x': x})
            robot.send('inspection', run_id=run, data=INSPECTION)
            robot.send('delivery', run_id=run, data=DELIVERY)
            robot.send('event', run_id=run, data=EVENT)
            if run == RUN:
                robot.send('run_end', run_id=run, status='succeeded', stamp=STAMP)
        for unknown in (OTHER_RUN, str(uuid.UUID(int=9))):
            with pytest.raises(SystemExit, match='that has ended'):
                export(RUN, unknown)
            assert file.read_text() == 'old'
        robot.send('run_end', run_id=OTHER_RUN, status='failed', stamp=STAMP)
    exported = export(OTHER_RUN, RUN)
    assert exported['warehouse'] == client.get('/warehouse').json()
    assert [part['run']['id'] for part in exported['runs']] == [OTHER_RUN, RUN]
    part = exported['runs'][1]
    assert part['run'] == client.get(f'/runs/{RUN}').json() | {'distance_m': 1.234}
    assert [pose['x'] for pose in part['poses']] == [0.0, 1.235]
    assert part['inspections'] == [INSPECTION]
    assert part['deliveries'] == [DELIVERY]
    assert part['events'] == [EVENT]
