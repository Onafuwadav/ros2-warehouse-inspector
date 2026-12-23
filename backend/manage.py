# Adds users and robots to the database, or gives them a new password or key

# Usage from backend/, where users are asked for a password and robots get a key that is printed:
#   python manage.py add-user name@example.com
#   python manage.py new-password name@example.com
#   python manage.py add-robot waffle_1
#   python manage.py new-key waffle_1

import argparse
import asyncio
import getpass
from typing import Any

from sqlalchemy import Executable, insert, update
from sqlalchemy.exc import IntegrityError

from app.config import Settings
from app.database import make_engine
from app.models import EMAIL_LENGTH, NAME_LENGTH, Robot, User
from app.schemas import LONGEST_PASSWORD
from app.security import hash_password, hash_robot_key, make_robot_key

# With no limit on tries, only a long password is hard to guess
SHORTEST_PASSWORD = 12


# Asks for a new password twice -> its hash
# Raises SystemExit if it is too short or too long, or not typed the same way again
def ask_password() -> str:
    password = getpass.getpass('Password: ')
    if not SHORTEST_PASSWORD <= len(password) <= LONGEST_PASSWORD:
        raise SystemExit(
            f'The password needs {SHORTEST_PASSWORD} to {LONGEST_PASSWORD} characters'
        )
    if getpass.getpass('Again: ') != password:
        raise SystemExit('The passwords are not the same')
    return hash_password(password)


# statement -> number of rows it changed
async def execute(statement: Executable) -> int:
    engine = make_engine(Settings())
    try:
        async with engine.begin() as connection:
            return (await connection.execute(statement)).rowcount
    finally:
        await engine.dispose()


# table, the name that finds a row, and its other values -> added, or changed if it is not new
# Raises SystemExit if a new name exists already, or if another one does not
def store(table: type, name: dict[str, str], values: dict[str, Any], new: bool) -> None:
    (text,) = name.values()
    if new:
        statement = insert(table).values(**name, **values)
    else:
        statement = update(table).filter_by(**name).values(**values)
    try:
        changed = asyncio.run(execute(statement))
    except IntegrityError as e:
        raise SystemExit(f"'{text}' exists already") from e
    if not changed:
        raise SystemExit(f"There is no '{text}'")


def main() -> None:
    parser = argparse.ArgumentParser(
        description='Add users and robots, or give them a new password or key'
    )
    commands = parser.add_subparsers(dest='command', required=True)
    for command in ('add-user', 'new-password'):
        commands.add_parser(command).add_argument('email')
    for command in ('add-robot', 'new-key'):
        commands.add_parser(command).add_argument('robot')
    args = parser.parse_args()
    new = args.command.startswith('add')
    if 'email' in args:
        if '@' not in args.email or len(args.email) > EMAIL_LENGTH:
            parser.error('that is not an email address')
        email = args.email.lower()
        store(User, {'email': email}, {'password_hash': ask_password()}, new)
        print(f'{email} can log in now')
        return
    if not 1 <= len(args.robot) <= NAME_LENGTH:
        parser.error(f'the name needs 1 to {NAME_LENGTH} characters')
    key = make_robot_key()
    store(Robot, {'name': args.robot}, {'key_hash': hash_robot_key(key)}, new)
    print(f'The key of {args.robot} is shown only once: {key}')


if __name__ == '__main__':
    main()
