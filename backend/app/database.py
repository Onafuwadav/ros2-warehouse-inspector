# Connection to Postgres

from sqlalchemy import MetaData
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


# settings -> engine, which connects at the first query
def make_engine(settings: Settings) -> AsyncEngine:
    # A hosted database closes idle connections, so each one is checked before use
    return create_async_engine(settings.database_url.get_secret_value(), pool_pre_ping=True)


# engine -> factory of sessions whose objects can still be read after a commit
def make_sessions(engine: AsyncEngine) -> async_sessionmaker:
    return async_sessionmaker(engine, expire_on_commit=False)
