# What the REST routes need: a database session, the hub, the warehouse and the user

from collections.abc import AsyncIterator
from typing import Annotated

from fastapi import Depends, HTTPException, Path, Query, Request, status
from fastapi.security import HTTPAuthorizationCredentials, HTTPBearer
from sqlalchemy.ext.asyncio import AsyncSession

from app.config import Settings
from app.hub import Hub
from app.models import User
from app.security import read_token
from app.warehouse import Warehouse


async def get_session(request: Request) -> AsyncIterator[AsyncSession]:
    async with request.app.state.sessions() as session:
        yield session


def get_hub(request: Request) -> Hub:
    return request.app.state.hub


def get_settings(request: Request) -> Settings:
    return request.app.state.settings


def get_warehouse(request: Request) -> Warehouse:
    return request.app.state.warehouse


SessionDep = Annotated[AsyncSession, Depends(get_session)]
HubDep = Annotated[Hub, Depends(get_hub)]
SettingsDep = Annotated[Settings, Depends(get_settings)]
WarehouseDep = Annotated[Warehouse, Depends(get_warehouse)]


# login token in the Authorization header -> its user
# Raises HTTPException if there is none, or if it is not valid
async def get_user(
    session: SessionDep,
    settings: SettingsDep,
    header: Annotated[HTTPAuthorizationCredentials | None, Depends(HTTPBearer(auto_error=False))],
) -> User:
    token = read_token(header.credentials, settings) if header else None
    user = await session.get(User, token.user_id) if token else None
    if user is None:
        raise HTTPException(
            status.HTTP_401_UNAUTHORIZED, 'Not logged in', {'WWW-Authenticate': 'Bearer'}
        )
    return user


UserDep = Annotated[User, Depends(get_user)]
# Fits the id columns
Id = Annotated[int, Path(ge=1, lt=2**31)]
# Part of a long list
Limit = Annotated[int, Query(ge=1, le=5000)]
Offset = Annotated[int, Query(ge=0, lt=2**31)]
