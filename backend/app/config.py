# Settings of the backend, read from the environment or backend/.env

import pathlib
from typing import Annotated

from pydantic import Field, SecretStr
from pydantic_settings import BaseSettings, SettingsConfigDict

BACKEND_DIR = pathlib.Path(__file__).resolve().parents[1]


class Settings(BaseSettings):
    model_config = SettingsConfigDict(env_file=BACKEND_DIR / '.env')

    # For example postgresql+asyncpg://user:password@host:5432/name
    database_url: SecretStr
    # Whoever knows it can log in as anyone, so there is no default
    jwt_secret: Annotated[SecretStr, Field(min_length=32)]
    token_minutes: Annotated[int, Field(gt=0)] = 60
    # Web pages that may use the API, as a JSON list
    cors_origins: list[str] = ['http://localhost:5173']
    # Folder with the maps/ and config/ that the robot drives by
    bringup_dir: pathlib.Path = BACKEND_DIR.parent / 'ros2_ws' / 'src' / 'inspector_bringup'
