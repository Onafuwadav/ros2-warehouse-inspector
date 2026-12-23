# Runs the migrations on the database that the backend's settings name

import asyncio

from sqlalchemy import Connection

from alembic import context
from app import models
from app.config import Settings
from app.database import make_engine


def migrate(connection: Connection) -> None:
    context.configure(connection=connection, target_metadata=models.Base.metadata)
    with context.begin_transaction():
        context.run_migrations()


async def connect_and_migrate() -> None:
    engine = make_engine(Settings())
    async with engine.connect() as connection:
        await connection.run_sync(migrate)
    await engine.dispose()


if context.is_offline_mode():
    raise SystemExit('Migrations need a database, so --sql is not supported')
asyncio.run(connect_and_migrate())
