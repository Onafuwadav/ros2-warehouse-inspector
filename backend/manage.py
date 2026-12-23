# Adds users and robots to the database

# Usage from backend/, where the first asks for a password and the second prints the robot's key:
#   python manage.py add-user name@example.com
#   python manage.py add-robot waffle_1

import argparse
import asyncio
import getpass

from sqlalchemy.exc import IntegrityError

from app.config import Settings
from app.database import make_engine, make_sessions
from app.models import NAME_LENGTH, Robot, User
from app.security import hash_password, hash_robot_key, make_robot_key

# With no limit on tries, only a long password is hard to guess
SHORTEST_PASSWORD = 12


# email -> user, after asking for the password twice
# Raises SystemExit if it is too short or not typed the same way again
def ask_user(email: str) -> User:
    if '@' not in email:
        raise SystemExit(f"'{email}' is not an email address")
    password = getpass.getpass('Password: ')
    if len(password) < SHORTEST_PASSWORD:
        raise SystemExit(f'The password needs at least {SHORTEST_PASSWORD} characters')
    if getpass.getpass('Again: ') != password:
        raise SystemExit('The passwords are not the same')
    return User(email=email.lower(), password_hash=hash_password(password))


# row -> stored
# Raises SystemExit if the name is taken
async def store(row: User | Robot, name: str) -> None:
    engine = make_engine(Settings())
    try:
        async with make_sessions(engine)() as session:
            session.add(row)
            await session.commit()
    except IntegrityError as e:
        raise SystemExit(f"'{name}' exists already") from e
    finally:
        await engine.dispose()


def main() -> None:
    parser = argparse.ArgumentParser(description='Add users and robots')
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('add-user').add_argument('email')
    commands.add_parser('add-robot').add_argument('name')
    args = parser.parse_args()
    if args.command == 'add-user':
        asyncio.run(store(ask_user(args.email), args.email))
        print(f'Added {args.email}')
        return
    if not 1 <= len(args.name) <= NAME_LENGTH:
        raise SystemExit(f'The name needs 1 to {NAME_LENGTH} characters')
    key = make_robot_key()
    asyncio.run(store(Robot(name=args.name, key_hash=hash_robot_key(key)), args.name))
    print(f'Added {args.name}. Its key is shown only once: {key}')


if __name__ == '__main__':
    main()
