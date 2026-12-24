# Database tables

# A change here needs a migration, from backend/:
#   alembic revision --autogenerate -m "Say what changed"

import datetime as dt
import uuid
from enum import StrEnum
from typing import Any

from sqlalchemy import (
    BigInteger,
    DateTime,
    Float,
    ForeignKey,
    Index,
    LargeBinary,
    String,
    Text,
    func,
)
from sqlalchemy.dialects.postgresql import ARRAY, JSONB
from sqlalchemy.orm import Mapped, declared_attr, mapped_column, relationship

from app.database import Base

# Longest texts that are stored, in characters
EMAIL_LENGTH = 320
NAME_LENGTH = 64
TEXT_LENGTH = 1000
QUESTION_LENGTH = 500


# What the robot can be asked to do
class Kind(StrEnum):
    DRIVE = 'drive'
    INSPECT = 'inspect'
    MOVE_BOX = 'move_box'


class RunStatus(StrEnum):
    RUNNING = 'running'
    SUCCEEDED = 'succeeded'
    FAILED = 'failed'
    CANCELLED = 'cancelled'
    # The robot never said how it ended
    LOST = 'lost'


class TaskStatus(StrEnum):
    PENDING = 'pending'
    SENT = 'sent'
    RUNNING = 'running'
    # Asked to stop, but the robot has not said that it did
    CANCELLING = 'cancelling'
    SUCCEEDED = 'succeeded'
    FAILED = 'failed'
    CANCELLED = 'cancelled'


# Same meaning as the status values in InspectionResult.msg
class InspectionStatus(StrEnum):
    OK = 'ok'
    MISSING = 'missing'
    BLURRY = 'blurry'
    WRONG_ID = 'wrong_id'
    NAV_FAILED = 'nav_failed'


# Same meaning as the outcome values in MoveBox.action
class DeliveryOutcome(StrEnum):
    DELIVERED = 'delivered'
    NOT_FOUND = 'not_found'
    PICK_FAILED = 'pick_failed'
    RETURNED = 'returned'
    PLACE_FAILED = 'place_failed'
    DOCK_FAILED = 'dock_failed'
    CANCELED = 'canceled'
    ARM_FAILED = 'arm_failed'


# Same meaning as the severity values in RunEvent.msg
class EventLevel(StrEnum):
    INFO = 'info'
    WARN = 'warn'
    ERROR = 'error'


# What app/incidents.py finds in recordings
class IncidentKind(StrEnum):
    POSITION_JUMP = 'position_jump'
    STUCK = 'stuck'
    RECOVERY = 'recovery'
    TOO_CLOSE = 'too_close'
    GAVE_UP = 'gave_up'
    OVERLOADED = 'overloaded'


class QuestionStatus(StrEnum):
    # The model answers one question at a time
    WAITING = 'waiting'
    RUNNING = 'running'
    ANSWERED = 'answered'
    FAILED = 'failed'
    CANCELLED = 'cancelled'


def time_column(**options: Any) -> Any:
    return mapped_column(DateTime(timezone=True), **options)


# Enums are stored as text, so that a new value needs no migration
def enum_column(**options: Any) -> Any:
    return mapped_column(String(16), **options)


class User(Base):
    __tablename__ = 'users'

    id: Mapped[int] = mapped_column(primary_key=True)
    email: Mapped[str] = mapped_column(String(EMAIL_LENGTH), unique=True)
    password_hash: Mapped[str] = mapped_column(String(255))
    created_at: Mapped[dt.datetime] = time_column(server_default=func.now())


class Robot(Base):
    __tablename__ = 'robots'

    id: Mapped[int] = mapped_column(primary_key=True)
    name: Mapped[str] = mapped_column(String(NAME_LENGTH), unique=True)
    # SHA-256 of the key, which is random and long enough to need no slow hash
    key_hash: Mapped[str] = mapped_column(String(64), unique=True)
    created_at: Mapped[dt.datetime] = time_column(server_default=func.now())
    last_seen_at: Mapped[dt.datetime | None] = time_column()


# Something a user asked a robot to do
class Task(Base):
    __tablename__ = 'tasks'
    __table_args__ = (Index(None, 'robot_id', 'status'),)

    id: Mapped[int] = mapped_column(primary_key=True)
    robot_id: Mapped[int] = mapped_column(ForeignKey('robots.id', ondelete='CASCADE'))
    created_by: Mapped[int | None] = mapped_column(ForeignKey('users.id', ondelete='SET NULL'))
    kind: Mapped[str] = enum_column()
    # The fields of the kind's schema in app/schemas.py
    params: Mapped[dict[str, Any]] = mapped_column(JSONB)
    status: Mapped[str] = enum_column(default=TaskStatus.PENDING)
    detail: Mapped[str] = mapped_column(String(TEXT_LENGTH), default='')
    created_at: Mapped[dt.datetime] = time_column(server_default=func.now())
    updated_at: Mapped[dt.datetime] = time_column(server_default=func.now(), onupdate=func.now())


# One drive, patrol or box delivery, whether or not a task from here started it
class Run(Base):
    __tablename__ = 'runs'
    __table_args__ = (Index(None, 'robot_id', 'started_at'),)

    # Named by the robot, so that it can start a run while it is offline
    id: Mapped[uuid.UUID] = mapped_column(primary_key=True)
    robot_id: Mapped[int] = mapped_column(ForeignKey('robots.id', ondelete='CASCADE'))
    task_id: Mapped[int | None] = mapped_column(ForeignKey('tasks.id', ondelete='SET NULL'))
    kind: Mapped[str] = enum_column()
    status: Mapped[str] = enum_column(default=RunStatus.RUNNING)
    started_at: Mapped[dt.datetime] = time_column()
    ended_at: Mapped[dt.datetime | None] = time_column()


# Columns of everything the robot reports during a run
# seq counts the robot's messages, so one that is sent twice is stored once
class Report:
    # First in the primary key, so that all reports of a run are found fast
    @declared_attr
    def run_id(cls) -> Mapped[uuid.UUID]:
        return mapped_column(
            ForeignKey('runs.id', ondelete='CASCADE'), primary_key=True, sort_order=-2
        )

    seq: Mapped[int] = mapped_column(
        BigInteger, primary_key=True, autoincrement=False, sort_order=-1
    )
    stamp: Mapped[dt.datetime] = time_column(sort_order=-1)


# Where the robot was, in the map frame (m, rad) and how fast (m/s, rad/s)
class Pose(Report, Base):
    __tablename__ = 'poses'

    x: Mapped[float]
    y: Mapped[float]
    yaw: Mapped[float]
    linear: Mapped[float]
    angular: Mapped[float]


# What the robot found at one side of a shelf
class Inspection(Report, Base):
    __tablename__ = 'inspections'

    shelf: Mapped[str] = mapped_column(String(NAME_LENGTH))
    expected_marker: Mapped[int]
    # None if no marker was seen
    observed_marker: Mapped[int | None]
    status: Mapped[str] = enum_column()
    focus_score: Mapped[float]
    # Distance between the measured and the true marker position, None if unmeasured
    marker_error_m: Mapped[float | None]
    dwell_s: Mapped[float]


# How a box delivery ended
class Delivery(Report, Base):
    __tablename__ = 'deliveries'

    colour: Mapped[str] = mapped_column(String(NAME_LENGTH))
    # None if no box was picked for certain
    source: Mapped[str | None] = mapped_column(String(NAME_LENGTH))
    destination: Mapped[str] = mapped_column(String(NAME_LENGTH))
    outcome: Mapped[str] = enum_column()
    message: Mapped[str] = mapped_column(String(TEXT_LENGTH))
    pick_attempts: Mapped[int]
    duration_s: Mapped[float]


class Event(Report, Base):
    __tablename__ = 'events'

    level: Mapped[str] = enum_column()
    # Name of the node that reported it
    source: Mapped[str] = mapped_column(String(NAME_LENGTH))
    # For programs, such as DELIVERY_STARTED
    code: Mapped[str] = mapped_column(String(NAME_LENGTH))
    message: Mapped[str] = mapped_column(String(TEXT_LENGTH))


# Run that was also recorded on the robot, from a little before it until after it
class Recording(Base):
    __tablename__ = 'recordings'

    run_id: Mapped[uuid.UUID] = mapped_column(
        ForeignKey('runs.id', ondelete='CASCADE'), primary_key=True
    )
    started_at: Mapped[dt.datetime] = time_column()
    length_s: Mapped[float]
    # Whether the file ended in the middle, because the recorder was killed
    is_cut_off: Mapped[bool]


# Columns of everything that comes from a recording, which goes with it when it is imported again
class Recorded:
    @declared_attr
    def run_id(cls) -> Mapped[uuid.UUID]:
        return mapped_column(
            ForeignKey('recordings.run_id', ondelete='CASCADE'), primary_key=True, sort_order=-1
        )


# A measured value over the whole recording, always read as a whole
class Signal(Recorded, Base):
    __tablename__ = 'signals'

    name: Mapped[str] = mapped_column(String(NAME_LENGTH), primary_key=True)
    # Since the start of the recording (s)
    stamps: Mapped[list[float]] = mapped_column(ARRAY(Float))
    values: Mapped[list[float]] = mapped_column(ARRAY(Float))


class Picture(Recorded, Base):
    __tablename__ = 'pictures'

    camera: Mapped[str] = mapped_column(String(NAME_LENGTH), primary_key=True)
    # Counts from 0
    number: Mapped[int] = mapped_column(primary_key=True, autoincrement=False)
    stamp_s: Mapped[float]
    jpeg: Mapped[bytes] = mapped_column(LargeBinary)


# Something that went wrong during a run
class Incident(Recorded, Base):
    __tablename__ = 'incidents'
    __table_args__ = (Index(None, 'started_at'),)

    # Counts from 1, in the order in which they began
    number: Mapped[int] = mapped_column(primary_key=True, autoincrement=False)
    kind: Mapped[str] = enum_column()
    started_at: Mapped[dt.datetime] = time_column()
    ended_at: Mapped[dt.datetime] = time_column()
    # Where the robot was (m), and the shelf next to it, None if that is not known
    x: Mapped[float | None]
    y: Mapped[float | None]
    shelf: Mapped[str | None] = mapped_column(String(NAME_LENGTH))
    detail: Mapped[str] = mapped_column(String(TEXT_LENGTH))


# What the assistant looked up, stored with what it found, so that an answer can be checked later
class Lookup(Base):
    __tablename__ = 'lookups'

    question_id: Mapped[int] = mapped_column(
        ForeignKey('questions.id', ondelete='CASCADE'), primary_key=True
    )
    # Counts from 1
    number: Mapped[int] = mapped_column(primary_key=True, autoincrement=False)
    tool: Mapped[str] = mapped_column(String(NAME_LENGTH))
    arguments: Mapped[dict[str, Any]] = mapped_column(JSONB)
    result: Mapped[dict[str, Any]] = mapped_column(JSONB)


# Something a user asked the assistant, described in QuestionOut in app/schemas.py
class Question(Base):
    __tablename__ = 'questions'

    id: Mapped[int] = mapped_column(primary_key=True)
    asked_by: Mapped[int | None] = mapped_column(ForeignKey('users.id', ondelete='SET NULL'))
    follows: Mapped[int | None] = mapped_column(ForeignKey('questions.id', ondelete='SET NULL'))
    text: Mapped[str] = mapped_column(String(QUESTION_LENGTH))
    status: Mapped[str] = enum_column(default=QuestionStatus.WAITING)
    answer: Mapped[str] = mapped_column(Text, default='')
    doubts: Mapped[list[str]] = mapped_column(JSONB, default=list)
    sources: Mapped[list[dict[str, Any]]] = mapped_column(JSONB, default=list)
    detail: Mapped[str] = mapped_column(String(TEXT_LENGTH), default='')
    model: Mapped[str] = mapped_column(String(TEXT_LENGTH))
    asked_at: Mapped[dt.datetime] = time_column(server_default=func.now())
    ended_at: Mapped[dt.datetime | None] = time_column()
    # Always read with the question, since async code cannot do it later
    lookups: Mapped[list[Lookup]] = relationship(order_by=Lookup.number, lazy='selectin')
