# Passwords, login tokens and robot keys

import datetime as dt
import hashlib
import secrets
from typing import NamedTuple

import jwt
from pwdlib import PasswordHash

from app.config import Settings

ALGORITHM = 'HS256'

# Argon2 is slow on purpose, so that a stolen hash is hard to guess
_hasher = PasswordHash.recommended()
# Checked when the user does not exist, so that this takes as long as a wrong password
_NOBODY = _hasher.hash(secrets.token_urlsafe())


class Token(NamedTuple):
    user_id: int
    expires_at: dt.datetime


def hash_password(password: str) -> str:
    return _hasher.hash(password)


# password and stored hash, None if there is no such user -> True if they match
def check_password(password: str, password_hash: str | None) -> bool:
    return _hasher.verify(password, password_hash or _NOBODY) and password_hash is not None


# user -> signed login token, and when it expires
def make_token(user_id: int, settings: Settings) -> tuple[str, dt.datetime]:
    # Tokens store whole seconds
    now = dt.datetime.now(dt.UTC).replace(microsecond=0)
    expires_at = now + dt.timedelta(minutes=settings.token_minutes)
    claims = {'sub': str(user_id), 'exp': expires_at}
    return jwt.encode(claims, settings.jwt_secret.get_secret_value(), ALGORITHM), expires_at


# signed login token -> what it says, None if it is not valid or has expired
def read_token(token: str, settings: Settings) -> Token | None:
    try:
        claims = jwt.decode(
            token,
            settings.jwt_secret.get_secret_value(),
            algorithms=[ALGORITHM],
            options={'require': ['sub', 'exp']},
        )
    except (jwt.InvalidTokenError, UnicodeError):
        return None
    return Token(int(claims['sub']), dt.datetime.fromtimestamp(claims['exp'], dt.UTC))


def make_robot_key() -> str:
    return secrets.token_urlsafe(32)


def hash_robot_key(key: str) -> str:
    return hashlib.sha256(key.encode()).hexdigest()
