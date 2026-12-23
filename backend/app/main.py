# Web app of the backend

# Usage from backend/, the API is then described at http://localhost:8000/docs:
#   uvicorn --factory app.main:create_app

import contextlib
from collections.abc import AsyncIterator

from fastapi import FastAPI, HTTPException, status
from fastapi.middleware.cors import CORSMiddleware
from sqlalchemy import text
from sqlalchemy.exc import SQLAlchemyError

from app import sockets
from app.config import Settings
from app.database import make_engine, make_sessions
from app.dependencies import SessionDep
from app.hub import Hub
from app.routes import auth, robots, runs, tasks
from app.warehouse import load_warehouse


# settings, by default from the environment -> app
# Raises ValueError or OSError if a setting or a file of the warehouse is missing or wrong
def create_app(settings: Settings | None = None) -> FastAPI:
    settings = settings or Settings()
    engine = make_engine(settings)

    @contextlib.asynccontextmanager
    async def close_engine(_: FastAPI) -> AsyncIterator[None]:
        yield
        await engine.dispose()

    app = FastAPI(title='ROS 2 Warehouse Inspector', lifespan=close_engine)
    app.state.settings = settings
    app.state.sessions = make_sessions(engine)
    app.state.hub = Hub()
    app.state.warehouse = load_warehouse(settings.bringup_dir)
    # The login is a header and not a cookie, so other sites cannot use it
    app.add_middleware(
        CORSMiddleware,
        allow_origins=settings.cors_origins,
        allow_methods=['GET', 'POST'],
        allow_headers=['Authorization', 'Content-Type'],
    )
    for part in (auth, robots, runs, tasks, sockets):
        app.include_router(part.router)
    app.add_api_route('/health', check_health, tags=['health'])
    app.add_api_route('/ready', check_database, tags=['health'])
    return app


async def check_health() -> dict[str, str]:
    return {'status': 'ok'}


async def check_database(session: SessionDep) -> dict[str, str]:
    try:
        await session.execute(text('SELECT 1'))
    except (SQLAlchemyError, OSError) as e:
        raise HTTPException(status.HTTP_503_SERVICE_UNAVAILABLE, 'No database') from e
    return {'status': 'ok'}
