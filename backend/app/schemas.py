# JSON that the REST routes take and return, some of it also goes over the WebSockets

import datetime as dt
import uuid
import zoneinfo
from typing import Annotated, Any, Literal

from pydantic import (
    AfterValidator,
    AwareDatetime,
    BaseModel,
    ConfigDict,
    Field,
    FiniteFloat,
    StringConstraints,
    ValidationError,
)

from app.models import (
    EMAIL_LENGTH,
    NAME_LENGTH,
    QUESTION_LENGTH,
    TEXT_LENGTH,
    DeliveryOutcome,
    EventLevel,
    IncidentKind,
    InspectionStatus,
    Kind,
    QuestionStatus,
    RunStatus,
    TaskStatus,
)

# Hashing takes longer for longer passwords
LONGEST_PASSWORD = 200


def without_nul(text: str) -> str:
    if '\0' in text:
        raise ValueError('text must not hold a NUL character')
    return text


# Postgres cannot store NUL characters
Name = Annotated[str, Field(min_length=1, max_length=NAME_LENGTH), AfterValidator(without_nul)]
Text = Annotated[str, Field(max_length=TEXT_LENGTH), AfterValidator(without_nul)]
# Largest numbers that fit the integer and bigint columns
Int = Annotated[int, Field(ge=0, lt=2**31)]
BigInt = Annotated[int, Field(ge=0, lt=2**63)]
# Position in the map frame (m), far more than any building needs
Coordinate = Annotated[FiniteFloat, Field(ge=-1e6, le=1e6)]
# Real time, a stamp from the simulation's clock would be in 1970
Stamp = Annotated[
    AwareDatetime,
    Field(ge=dt.datetime(2020, 1, 1, tzinfo=dt.UTC), lt=dt.datetime(2100, 1, 1, tzinfo=dt.UTC)),
]


# name as a browser gives it -> name that is known here
def check_time_zone(name: str) -> str:
    # What browsers say when they cannot tell
    if name == 'Etc/Unknown':
        return 'UTC'
    try:
        zoneinfo.ZoneInfo(name)
    # An unknown one is a KeyError, and a name that is a folder an OSError
    except (KeyError, OSError, ValueError):
        raise ValueError('unknown time zone') from None
    return name


# errors of an input, and what it is called -> one line that names each field
def describe_problems(error: ValidationError, name: str) -> str:
    return '; '.join(
        f'{".".join(map(str, e["loc"])) or name}: {e["msg"]}'
        for e in error.errors(include_url=False, include_context=False, include_input=False)
    )


# Input, where a misspelled field is an error instead of being ignored
class Input(BaseModel):
    model_config = ConfigDict(extra='forbid')


# Output, which can be made from a database row
class Output(BaseModel):
    model_config = ConfigDict(from_attributes=True)


class LoginIn(Input):
    email: Annotated[str, Field(max_length=EMAIL_LENGTH), AfterValidator(without_nul)]
    password: Annotated[str, Field(max_length=LONGEST_PASSWORD)]


class TokenOut(BaseModel):
    access_token: str
    token_type: Literal['bearer'] = 'bearer'
    expires_at: dt.datetime


class UserOut(Output):
    id: int
    email: str


class RobotOut(BaseModel):
    id: int
    name: str
    online: bool
    last_seen_at: dt.datetime | None


# Position in the map frame (m), and heading (rad)
class PlaceOut(BaseModel):
    x: float
    y: float
    yaw: float


class StationOut(PlaceOut):
    name: str


# One side of a shelf that a patrol visits, and where the robot stands to look at it
class WaypointOut(PlaceOut):
    shelf: str
    side: str
    marker_id: int


# The robot's saved map, drawn from its lower left corner at x and y in the map frame (m)
class MapOut(BaseModel):
    width: int
    height: int
    # Size of a pixel (m)
    resolution: float
    x: float
    y: float
    # Brightness of each pixel, row by row from the top, in base64
    pixels: str


class WarehouseOut(BaseModel):
    map: MapOut
    shelves: list[str]
    waypoints: list[WaypointOut]
    stations: list[StationOut]
    colours: list[str]


# Drive to a position in the map frame (m, rad)
class DriveIn(Input):
    kind: Literal[Kind.DRIVE]
    x: Coordinate
    y: Coordinate
    yaw: FiniteFloat = 0.0


# Inspect shelves in this order, or all of them if the list is empty
class InspectIn(Input):
    kind: Literal[Kind.INSPECT]
    shelves: Annotated[list[Name], Field(max_length=100)] = []
    laps: Annotated[int, Field(ge=1, le=100)] = 1


# Fetch a box from the first source that has one, or search every shelf if there are none
class MoveBoxIn(Input):
    kind: Literal[Kind.MOVE_BOX]
    colour: Name
    sources: Annotated[list[Name], Field(max_length=100)] = []
    destination: Name


TaskIn = Annotated[DriveIn | InspectIn | MoveBoxIn, Field(discriminator='kind')]


class TaskOut(Output):
    id: int
    robot_id: int
    created_by: int | None
    kind: Kind
    params: dict[str, Any]
    status: TaskStatus
    detail: str
    created_at: dt.datetime
    updated_at: dt.datetime


class RunOut(Output):
    id: uuid.UUID
    robot_id: int
    task_id: int | None
    kind: Kind
    status: RunStatus
    started_at: dt.datetime
    ended_at: dt.datetime | None


class RunSummary(RunOut):
    # Length of the path between the stored positions (m)
    distance_m: float
    # How many inspections ended with each status, those that never happened are left out
    inspections: dict[InspectionStatus, int]
    # Markers that were read at least once, out of all on the patrol route
    markers_read: int
    markers_total: int


# Fields that the robot reports and the dashboard gets back, one class per table of app/models.py
class ReportData(BaseModel):
    model_config = ConfigDict(extra='forbid', from_attributes=True)

    stamp: Stamp


class PoseData(ReportData):
    x: Coordinate
    y: Coordinate
    yaw: FiniteFloat
    linear: FiniteFloat
    angular: FiniteFloat


class InspectionData(ReportData):
    shelf: Name
    expected_marker: Int
    observed_marker: Int | None
    status: InspectionStatus
    focus_score: Annotated[FiniteFloat, Field(ge=0)]
    marker_error_m: Annotated[FiniteFloat, Field(ge=0)] | None
    dwell_s: Annotated[FiniteFloat, Field(ge=0)]


class DeliveryData(ReportData):
    colour: Name
    source: Name | None
    destination: Name
    outcome: DeliveryOutcome
    message: Text
    pick_attempts: Int
    duration_s: Annotated[FiniteFloat, Field(ge=0)]


class EventData(ReportData):
    level: EventLevel
    source: Name
    code: Name
    message: Text


# Something that went wrong during a run, as its recording shows
class IncidentOut(Output):
    run_id: uuid.UUID
    # Counts from 1 in each run
    number: int
    kind: IncidentKind
    started_at: dt.datetime
    ended_at: dt.datetime
    # Where the robot was (m), and the shelf next to it, null if that is not known
    x: float | None
    y: float | None
    shelf: str | None
    detail: str


# A measured value over time, stamps count from the start of the recording (s)
class SignalOut(Output):
    stamps: list[float]
    values: list[float]


class RecordingOut(BaseModel):
    started_at: dt.datetime
    length_s: float
    # Whether it ends before the run did
    is_cut_off: bool
    # By name: asked_speed and speed (m/s), room around the robot (m), focus score, load (%)
    signals: dict[str, SignalOut]
    # Camera -> when each of its pictures was taken, since the start of the recording (s)
    pictures: dict[str, list[float]]


class QuestionIn(Input):
    text: Annotated[
        str,
        StringConstraints(strip_whitespace=True, min_length=1, max_length=QUESTION_LENGTH),
        AfterValidator(without_nul),
    ]
    # Question that this one goes on from, None for a new conversation
    follows: Annotated[int, Field(ge=1, lt=2**31)] | None = None
    # Where today begins, and in which times are told, for example Europe/London
    time_zone: Annotated[Name, AfterValidator(check_time_zone)] = 'UTC'


# Something the assistant saw, which its answer names as [number]
class SourceOut(BaseModel):
    number: int
    label: str
    # None if it is not about a single run, or about no shelf
    run_id: uuid.UUID | None
    shelf: str | None
    # Moment of the run to look at in its recording, None if it has none
    at: dt.datetime | None = None


# Something the assistant looked up on the way to its answer
class LookupOut(Output):
    tool: str
    arguments: dict[str, Any]
    # With the single field "error" if there was nothing to look at
    result: dict[str, Any]


class QuestionOut(Output):
    id: int
    follows: int | None
    text: str
    status: QuestionStatus
    # Empty until it is answered
    answer: str
    # What the answer says that the lookups do not show, in words
    doubts: list[str]
    sources: list[SourceOut]
    lookups: list[LookupOut]
    # Why there is no answer
    detail: str
    model: str
    asked_at: dt.datetime
    ended_at: dt.datetime | None


class AssistantOut(BaseModel):
    # Name of the language model, None if there is none to ask
    model: str | None
