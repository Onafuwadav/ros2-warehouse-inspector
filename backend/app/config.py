# Settings of the backend, read from the environment or backend/.env

import pathlib
from typing import Annotated

from pydantic import Field, SecretStr
from pydantic_settings import BaseSettings, SettingsConfigDict

BACKEND_DIR = pathlib.Path(__file__).resolve().parents[1]


class Settings(BaseSettings):
    # Errors must not show the values, since some of them are secret
    model_config = SettingsConfigDict(env_file=BACKEND_DIR / '.env', hide_input_in_errors=True)

    # For example postgresql://user:password@host:5432/name
    database_url: SecretStr
    # Whoever knows it can log in as anyone, so there is no default
    jwt_secret: Annotated[SecretStr, Field(min_length=32)]
    # 0.0.0.0 makes the backend reachable from other computers
    # Not called host, since some shells set HOST to the name of the computer
    listen_host: str = '127.0.0.1'
    port: int = 8000
    token_minutes: Annotated[int, Field(gt=0)] = 60
    # Web pages that may use the API, as a JSON list
    cors_origins: list[str] = ['http://localhost:5173']
    # Folder with the maps/ and config/ that the robot drives by
    bringup_dir: pathlib.Path = BACKEND_DIR.parent / 'ros2_ws' / 'src' / 'inspector_bringup'
    # Language model that answers questions, for example qwen3.5:4b. Without one nobody can ask
    assistant_model: str = ''
    # Its chat API, by default Ollama on this computer, and the key if it needs one
    assistant_url: str = 'http://localhost:11434/v1'
    assistant_key: SecretStr = SecretStr('')
    # How much it thinks before it answers, which takes long without a graphics card
    # Empty leaves it to the model, as some hosts refuse this
    assistant_reasoning: str = 'none'
