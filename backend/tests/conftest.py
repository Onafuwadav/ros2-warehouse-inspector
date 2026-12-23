# Database, app, users and robots for the tests

# Needs a Postgres database that the tests may empty, named by TEST_DATABASE_URL

import asyncio
import contextlib
import os
from collections.abc import Callable, Iterator
from typing import Any

import pytest
from alembic.config import Config
from fastapi.testclient import TestClient
from sqlalchemy import insert, text

from alembic import command
from app.config import BACKEND_DIR, Settings
from app.database import Base, make_engine
from app.main import create_app
from app.models import Robot, User
from app.security import hash_password, hash_robot_key, make_token

DATABASE_URL = os.environ.get(
    'TEST_DATABASE_URL', 'postgresql+asyncpg://inspector:inspector@localhost:5432/inspector_test'
)
PASSWORD = 'a long enough password'
# Hashing takes long on purpose, so it is done once
PASSWORD_HASH = hash_password(PASSWORD)
ROBOT_KEYS = {1: 'key of the first robot', 2: 'key of the second robot'}


# SQL statements -> run on the test database, which returns the rows of the last one
def run_sql(settings: Settings, *statements: Any) -> list:
    async def run() -> list:
        engine = make_engine(settings)
        async with engine.begin() as connection:
            for statement in statements:
                result = await connection.execute(statement)
            rows = list(result) if result.returns_rows else []
        await engine.dispose()
        return rows

    return asyncio.run(run())


@pytest.fixture(scope='session')
def settings() -> Settings:
    return Settings(_env_file=None, database_url=DATABASE_URL, jwt_secret='for tests only ' * 3)


@pytest.fixture(scope='session')
def alembic_config(settings: Settings) -> Iterator[Config]:
    with pytest.MonkeyPatch.context() as patch:
        patch.setenv('DATABASE_URL', settings.database_url.get_secret_value())
        patch.setenv('JWT_SECRET', settings.jwt_secret.get_secret_value())
        yield Config(BACKEND_DIR / 'alembic.ini')


# Tables without rows, made by the migrations and not from the models
@pytest.fixture(scope='session')
def tables(settings: Settings, alembic_config: Config) -> None:
    run_sql(settings, text('DROP SCHEMA public CASCADE'), text('CREATE SCHEMA public'))
    command.upgrade(alembic_config, 'head')


# App with one user and two robots, all with ids from 1
@pytest.fixture
def client(settings: Settings, tables: None) -> Iterator[TestClient]:
    names = ', '.join(table.name for table in Base.metadata.sorted_tables)
    run_sql(
        settings,
        text(f'TRUNCATE {names} RESTART IDENTITY CASCADE'),
        insert(User).values(email='me@example.com', password_hash=PASSWORD_HASH),
        insert(Robot).values(
            [{'name': f'robot_{i}', 'key_hash': hash_robot_key(k)} for i, k in ROBOT_KEYS.items()]
        ),
    )
    with TestClient(create_app(settings)) as client:
        client.headers['Authorization'] = f'Bearer {make_token(1, settings)[0]}'
        yield client


# The robot's side of a connection
class RobotLink:
    def __init__(self, socket: Any) -> None:
        self.socket = socket
        self.seq = 0
        self.waiting = []

    # message -> the backend's answer to it, other messages before it are kept for receive()
    def send(self, message_type: str, **fields: Any) -> dict:
        self.seq += 1
        self.socket.send_json({'type': message_type, 'seq': self.seq, **fields})
        while (answer := self.socket.receive_json())['type'] not in ('ack', 'error'):
            self.waiting.append(answer)
        assert answer['seq'] == self.seq
        return answer

    # next message that is not an answer
    def receive(self) -> dict:
        return self.waiting.pop(0) if self.waiting else self.socket.receive_json()


# robot id -> context with its connection, which has said that it does nothing unless told not to
@pytest.fixture
def connect_robot(client: TestClient) -> Callable:
    @contextlib.contextmanager
    def connect(robot_id: int = 1, ready: bool = True) -> Iterator[RobotLink]:
        headers = {'X-Robot-Key': ROBOT_KEYS[robot_id]}
        with client.websocket_connect('/ws/robot', headers=headers) as socket:
            link = RobotLink(socket)
            if ready:
                assert link.send('ready', run_id=None, task_id=None)['type'] == 'ack'
            yield link

    return connect


# Context with a connection that has logged in as the user
@pytest.fixture
def connect_dashboard(client: TestClient, settings: Settings) -> Callable:
    @contextlib.contextmanager
    def connect() -> Iterator[Any]:
        with client.websocket_connect('/ws/dashboard') as socket:
            socket.send_json({'type': 'login', 'token': make_token(1, settings)[0]})
            assert socket.receive_json() == {'type': 'logged_in'}
            yield socket

    return connect
