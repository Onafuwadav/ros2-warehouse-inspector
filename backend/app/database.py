# Connection to Postgres

import ssl
from typing import Any

from sqlalchemy import URL, MetaData, make_url
from sqlalchemy.exc import ArgumentError
from sqlalchemy.ext.asyncio import AsyncEngine, async_sessionmaker, create_async_engine
from sqlalchemy.orm import DeclarativeBase

from app.config import Settings


# Fixed names let a later migration change a constraint without looking its name up
class Base(DeclarativeBase):
    metadata = MetaData(
        naming_convention={
            'ix': 'ix_%(table_name)s_%(column_0_N_name)s',
            'uq': 'uq_%(table_name)s_%(column_0_N_name)s',
            'ck': 'ck_%(table_name)s_%(constraint_name)s',
            'fk': 'fk_%(table_name)s_%(column_0_name)s_%(referred_table_name)s',
            'pk': 'pk_%(table_name)s',
        }
    )
    # Values that the database fills in are read back at once, since async code cannot do it later
    __mapper_args__ = {'eager_defaults': True}


# address of a database, also in the form that hosts give -> address and options for asyncpg
# Raises ArgumentError if it is not an address, or if one from a host has options besides these two
def read_address(address: str) -> tuple[URL, dict[str, Any]]:
    try:
        url = make_url(address.strip())
    except ValueError:
        # The error itself can show a part of the password
        raise ArgumentError('The port in the address of the database is not a number') from None
    query = dict(url.query)
    options = {}
    if 'sslmode' in query:
        options['ssl'] = query.pop('sslmode')
    # asyncpg cannot do this check for a server in the middle, but the certificate shows it too
    is_bound = query.pop('channel_binding', None) == 'require'
    if is_bound or options.get('ssl') in ('verify-ca', 'verify-full'):
        options['ssl'] = ssl.create_default_context()
    # With the driver in it, the address was written for asyncpg
    if url.drivername in ('postgres', 'postgresql'):
        if query:
            raise ArgumentError(f'Unknown in the address of the database: {", ".join(query)}')
        url = url.set(drivername='postgresql+asyncpg')
    return url.set(query=query), options


# settings, and maybe another database on the same server -> engine, which connects when needed
# Raises ArgumentError if the address of the database cannot be used
def make_engine(settings: Settings, database: str | None = None) -> AsyncEngine:
    url, options = read_address(settings.database_url.get_secret_value())
    if database is not None:
        url = url.set(database=database)
    # A hosted database closes idle connections, so each one is checked before use
    return create_async_engine(url, connect_args=options, pool_pre_ping=True)


# engine -> factory of sessions whose objects can still be read after a commit
def make_sessions(engine: AsyncEngine) -> async_sessionmaker:
    return async_sessionmaker(engine, expire_on_commit=False)
