# Login, there is no sign-up because users are added with backend/manage.py

import anyio
from fastapi import APIRouter, HTTPException, Request, status
from sqlalchemy import select

from app.dependencies import SessionDep, SettingsDep, UserDep
from app.models import User
from app.schemas import LoginIn, TokenOut, UserOut
from app.security import check_password, make_token

router = APIRouter(prefix='/auth', tags=['auth'])


@router.post('/login')
async def log_in(
    request: Request, data: LoginIn, session: SessionDep, settings: SettingsDep
) -> TokenOut:
    user = await session.scalar(select(User).where(User.email == data.email.lower()))
    # The check is slow on purpose, so it must not hold a database connection or anything else up
    await session.commit()
    correct = await anyio.to_thread.run_sync(
        check_password,
        data.password,
        user.password_hash if user else None,
        limiter=request.app.state.password_checks,
    )
    if not correct:
        raise HTTPException(status.HTTP_401_UNAUTHORIZED, 'Wrong email or password')
    access_token, expires_at = make_token(user.id, settings)
    return TokenOut(access_token=access_token, expires_at=expires_at)


@router.get('/me', response_model=UserOut)
async def get_me(user: UserDep) -> User:
    return user
