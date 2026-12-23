# Login, there is no sign-up because users are added with backend/manage.py

from fastapi import APIRouter, HTTPException, status
from fastapi.concurrency import run_in_threadpool
from sqlalchemy import select

from app.dependencies import SessionDep, SettingsDep, UserDep
from app.models import User
from app.schemas import LoginIn, TokenOut, UserOut
from app.security import check_password, make_token

router = APIRouter(prefix='/auth', tags=['auth'])


@router.post('/login')
async def log_in(data: LoginIn, session: SessionDep, settings: SettingsDep) -> TokenOut:
    user = await session.scalar(select(User).where(User.email == data.email.lower()))
    # The check takes long on purpose, so it must not hold up everything else
    correct = await run_in_threadpool(
        check_password, data.password, user.password_hash if user else None
    )
    if not correct:
        raise HTTPException(status.HTTP_401_UNAUTHORIZED, 'Wrong email or password')
    access_token, expires_at = make_token(user.id, settings)
    return TokenOut(access_token=access_token, expires_at=expires_at)


@router.get('/me', response_model=UserOut)
async def get_me(user: UserDep) -> User:
    return user
