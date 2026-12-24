# Login, and that nothing works without it

import datetime as dt
import json
import time
from concurrent.futures import ThreadPoolExecutor

import jwt
import pytest
from conftest import PASSWORD, run_sql
from sqlalchemy import delete

from app.models import User
from app.routes import auth

OPEN_PATHS = {'/auth/login', '/health', '/ready'}


def log_in(client, email='me@example.com', password=PASSWORD):
    return client.post('/auth/login', json={'email': email, 'password': password})


def test_login_gives_a_token_that_works(client):
    del client.headers['Authorization']
    login = log_in(client, email='Me@Example.com').json()
    left = dt.datetime.fromisoformat(login['expires_at']) - dt.datetime.now(dt.UTC)
    assert dt.timedelta(minutes=59) < left <= dt.timedelta(minutes=60)
    me = client.get('/auth/me', headers={'Authorization': f'Bearer {login["access_token"]}'})
    assert me.json() == {'id': 1, 'email': 'me@example.com'}


# The answer must not tell which users exist
def test_wrong_password_and_unknown_user_look_the_same(client):
    answers = [log_in(client, password='wrong'), log_in(client, email='you@example.com')]
    assert [answer.status_code for answer in answers] == [401, 401]
    assert answers[0].json() == answers[1].json()


# Text that cannot be encoded, and a password that takes long to hash
@pytest.mark.parametrize('login', [{'email': '\ud800'}, {'password': 'a' * 201}, {'email': None}])
def test_impossible_login_is_refused(client, login):
    body = json.dumps({'email': 'me@example.com', 'password': PASSWORD} | login)
    headers = {'Content-Type': 'application/json'}
    assert client.post('/auth/login', content=body, headers=headers).status_code == 422


# Each of them takes 64 MB
def test_only_two_passwords_are_checked_at_the_same_time(client, monkeypatch):
    running, most = [], []

    def check_slowly(*_):
        running.append(1)
        most.append(len(running))
        time.sleep(0.05)
        running.pop()
        return False

    monkeypatch.setattr(auth, 'check_password', check_slowly)
    with ThreadPoolExecutor(8) as pool:
        answers = list(pool.map(lambda _: log_in(client).status_code, range(8)))
    assert answers == [401] * 8
    assert max(most) == 2


# Or else a few slow logins would keep every other route waiting
def test_no_database_connection_is_held_while_a_password_is_checked(client, monkeypatch):
    pool = client.app.state.sessions.kw['bind'].pool
    held = []
    monkeypatch.setattr(auth, 'check_password', lambda *_: held.append(pool.checkedout()))
    log_in(client)
    assert held == [0]


def make_token(settings, secret=None, **claims):
    claims = {'sub': '1', 'exp': dt.datetime.now(dt.UTC) + dt.timedelta(minutes=5)} | claims
    claims = {name: value for name, value in claims.items() if value is not None}
    return jwt.encode(claims, secret or settings.jwt_secret.get_secret_value(), 'HS256')


@pytest.mark.parametrize(
    'claims, status',
    [
        ({}, 200),
        ({'exp': dt.datetime(2026, 1, 1, tzinfo=dt.UTC)}, 401),
        ({'exp': None}, 401),
        ({'sub': None}, 401),
        ({'sub': '2'}, 401),
        ({'secret': 'some other secret that is long enough'}, 401),
    ],
)
def test_only_valid_tokens_of_known_users_work(client, settings, claims, status):
    token = make_token(settings, **claims)
    answer = client.get('/auth/me', headers={'Authorization': f'Bearer {token}'})
    assert answer.status_code == status


def test_unsigned_token_is_refused(client):
    token = jwt.encode({'sub': '1', 'exp': 4e9}, None, 'none')
    answer = client.get('/auth/me', headers={'Authorization': f'Bearer {token}'})
    assert answer.status_code == 401


def test_token_of_a_deleted_user_is_refused(client, settings):
    assert client.get('/auth/me').status_code == 200
    run_sql(settings, delete(User))
    assert client.get('/auth/me').status_code == 401


def test_only_the_allowed_web_pages_may_use_the_api(client):
    for origin, allowed in (('http://localhost:5173', True), ('http://example.com', False)):
        answer = client.get('/auth/me', headers={'Origin': origin})
        assert (answer.headers.get('access-control-allow-origin') == origin) is allowed


def test_every_other_route_needs_a_login(client):
    del client.headers['Authorization']
    ids = {'robot_id': 1, 'task_id': 1, 'question_id': 1, 'camera': 'front', 'number': 0}
    ids['run_id'] = '00000000-0000-0000-0000-000000000001'
    paths = client.get('/openapi.json').json()['paths']
    tried = {
        (method, path): client.request(method, path.format(**ids), json={}).status_code
        for path, methods in paths.items()
        if path not in OPEN_PATHS
        for method in methods
    }
    assert len(tried) >= 12
    assert set(tried.values()) == {401}
