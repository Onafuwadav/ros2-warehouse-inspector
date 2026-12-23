# Address of the database, in the forms that a host may give it

import asyncio
import ssl
import traceback

import pytest
from sqlalchemy import event
from sqlalchemy.exc import ArgumentError

from app.config import Settings
from app.database import make_engine, read_address

PLACE = 'user:p%40ss@db.example.com:5432/inspector'


@pytest.mark.parametrize('scheme', ['postgres', 'postgresql', 'postgresql+asyncpg'])
def test_every_postgres_address_uses_asyncpg(scheme):
    url, options = read_address(f' {scheme}://{PLACE}\n')
    assert url.render_as_string(hide_password=False) == f'postgresql+asyncpg://{PLACE}'
    assert options == {}


@pytest.mark.parametrize(
    'query',
    [
        'sslmode=require&channel_binding=require',
        'channel_binding=require&sslmode=require',
        # Copied with a space at its end
        'sslmode=require&channel_binding=require ',
        'sslmode=verify-full',
        'sslmode=verify-ca',
    ],
)
def test_certificate_is_checked_when_the_address_asks_for_it(query):
    url, options = read_address(f'postgresql://{PLACE}?{query}')
    assert not url.query
    assert options['ssl'].verify_mode == ssl.CERT_REQUIRED
    assert options['ssl'].check_hostname


def test_optional_channel_binding_changes_nothing():
    url, options = read_address(f'postgresql://{PLACE}?channel_binding=prefer')
    assert not url.query
    assert options == {}


def test_options_of_asyncpg_are_kept():
    url, options = read_address(f'postgresql+asyncpg://{PLACE}?command_timeout=5')
    assert dict(url.query) == {'command_timeout': '5'}
    assert options == {}


# Ends an attempt to connect before it reaches the network
class Stopped(Exception):
    pass


def test_encryption_reaches_the_connection():
    engine = make_engine(
        Settings(
            _env_file=None,
            database_url=f'postgresql://{PLACE}?sslmode=require',
            jwt_secret='for tests only ' * 3,
        )
    )
    seen = {}

    @event.listens_for(engine.sync_engine, 'do_connect')
    def stop(dialect, record, arguments, options):
        seen.update(options)
        raise Stopped

    async def connect():
        async with engine.connect():
            pass

    with pytest.raises(Stopped):
        asyncio.run(connect())
    assert seen['ssl'] == 'require'
    assert seen['host'] == 'db.example.com'


@pytest.mark.parametrize(
    ('address', 'reason'),
    [
        ("psql 'postgresql;secret'", 'URL'),
        # An @ in the password has to be written as %40
        ('postgresql://user:p@ss:secret@db.example.com/inspector', 'port'),
        (f'postgresql://{PLACE}?connect_timeout=secret', 'connect_timeout'),
    ],
)
def test_wrong_address_is_refused_without_showing_it(address, reason):
    with pytest.raises(ArgumentError, match=reason) as error:
        read_address(address)
    # The log shows the whole traceback
    assert 'secret' not in ''.join(traceback.format_exception(error.value))
