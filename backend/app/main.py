# Web app of the backend

# Usage from backend/, the API is then described at http://localhost:8000/docs:
#   python -m app.main

import contextlib
from collections.abc import AsyncIterator

import anyio
import uvicorn
from fastapi import FastAPI, HTTPException, Request, status
from fastapi.exceptions import RequestValidationError
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import JSONResponse
from sqlalchemy import text
from sqlalchemy.exc import SQLAlchemyError

from app import sockets
from app.assistant import Assistant
from app.config import Settings
from app.database import make_engine, make_sessions
from app.dependencies import SessionDep
from app.hub import Hub
from app.language_model import LanguageModel
from app.routes import auth, questions, recordings, robots, runs, tasks
from app.warehouse import load_warehouse


# settings, by default from the environment -> app
# Raises ValueError, ArgumentError or OSError if a setting or a file of the warehouse is wrong
def create_app(settings: Settings | None = None) -> FastAPI:
    settings = settings or Settings()
    engine = make_engine(settings)

    @contextlib.asynccontextmanager
    async def clean_up(app: FastAPI) -> AsyncIterator[None]:
        yield
        if app.state.assistant is not None:
            await app.state.assistant.stop()
        await engine.dispose()

    app = FastAPI(title='ROS 2 Warehouse Inspector', lifespan=clean_up)
    app.state.settings = settings
    app.state.sessions = sessions = make_sessions(engine)
    app.state.hub = hub = Hub()
    app.state.warehouse = warehouse = load_warehouse(settings.bringup_dir)
    # None without a language model
    app.state.assistant = None
    if settings.assistant_model:
        model = LanguageModel(settings)
        app.state.assistant = Assistant(sessions, hub, warehouse, model)
    # Each check takes 64 MB, so only a few may run at the same time
    app.state.password_checks = anyio.CapacityLimiter(2)
    app.add_exception_handler(RequestValidationError, describe_errors)
    # The login is a header and not a cookie, so other sites cannot use it
    app.add_middleware(
        CORSMiddleware,
        allow_origins=settings.cors_origins,
        allow_methods=['GET', 'POST'],
        allow_headers=['Authorization', 'Content-Type'],
    )
    for part in (auth, robots, runs, recordings, tasks, questions, sockets):
        app.include_router(part.router)
    app.add_api_route('/health', check_health, tags=['health'])
    app.add_api_route('/ready', check_database, tags=['health'])
    return app


# Leaves out the wrong input, which JSON cannot hold if it is not a number or not valid text
async def describe_errors(_: Request, error: RequestValidationError) -> JSONResponse:
    detail = [{key: e[key] for key in ('type', 'loc', 'msg')} for e in error.errors()]
    return JSONResponse({'detail': detail}, status.HTTP_422_UNPROCESSABLE_CONTENT)


async def check_health() -> dict[str, str]:
    return {'status': 'ok'}


async def check_database(session: SessionDep) -> dict[str, str]:
    try:
        await session.execute(text('SELECT 1'))
    except (SQLAlchemyError, OSError) as e:
        raise HTTPException(status.HTTP_503_SERVICE_UNAVAILABLE, 'No database') from e
    return {'status': 'ok'}


def main() -> None:
    settings = Settings()
    uvicorn.run(
        create_app(settings),
        host=settings.listen_host,
        port=settings.port,
        # Largest WebSocket message (bytes), and how long a connection may hold up the end (s)
        ws_max_size=2**16,
        timeout_graceful_shutdown=5,
    )


if __name__ == '__main__':
    main()
