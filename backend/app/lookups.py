# What the assistant can look up about the robots and their runs, always without changing anything

import datetime as dt
import json
import math
import uuid
from collections.abc import Awaitable, Callable, Iterable
from dataclasses import dataclass, field
from typing import Annotated, Any, Literal

from pydantic import AfterValidator, BaseModel, ConfigDict, Field, ValidationError
from sqlalchemy import ColumnElement, Select, String, cast, func, literal, select, text
from sqlalchemy.ext.asyncio import AsyncSession, async_sessionmaker

from app.hub import Hub
from app.models import (
    Delivery,
    DeliveryOutcome,
    Event,
    EventLevel,
    Incident,
    Inspection,
    InspectionStatus,
    Kind,
    Pose,
    Recording,
    Robot,
    Run,
    Task,
)
from app.schemas import Name, SourceOut, describe_problems, without_nul
from app.storing import ends_early
from app.tasks import OPEN
from app.telemetry import summarise
from app.warehouse import Warehouse

# Characters of a run's id that stand for it, since a model copies short names without mistakes
SHORT_ID = 8
# Most rows of a result, so that a small model can still read all of it
MOST_ROWS = 20
# A robot with an arm stops up to 0.2 m and 15 degrees off, and is measured a little less exactly
IN_PLACE_M = 0.25
IN_PLACE_RAD = math.radians(20)
# As the dashboard says them
RESULTS_IN_WORDS = {'wrong_id': 'wrong marker', 'nav_failed': 'not reached'}
# Longest time that the database may take for one query (ms)
QUERY_TIMEOUT_MS = 10_000


class LookupProblem(Exception):
    pass


# The lookup does not exist, or does not take these arguments
class ArgumentProblem(LookupProblem):
    pass


# What one question can look at, and the sources it has seen so far
@dataclass
class Records:
    sessions: async_sessionmaker
    hub: Hub
    warehouse: Warehouse
    # Time of the question, in the time zone of whoever asked
    now: dt.datetime
    sources: list[SourceOut] = field(default_factory=list)
    _numbers: dict[Any, int] = field(default_factory=dict)

    # something that an answer can be based on -> such as [2], the same each time it comes up
    # key tells it apart from the others
    def cite(
        self,
        key: Any,
        label: str,
        run_id: uuid.UUID | None = None,
        shelf: str | None = None,
        at: dt.datetime | None = None,
    ) -> str:
        if key not in self._numbers:
            self._numbers[key] = number = len(self.sources) + 1
            self.sources.append(
                SourceOut(number=number, label=label, run_id=run_id, shelf=shelf, at=at)
            )
        return f'[{self._numbers[key]}]'

    def show_time(self, stamp: dt.datetime) -> str:
        return f'{stamp.astimezone(self.now.tzinfo):%a %d %b %Y %H:%M}'


Period = Literal['today', 'yesterday', 'last_24_hours', 'last_7_days', 'last_30_days', 'all_time']
PeriodField = Annotated[
    Period, Field(description='When it happened, all_time unless the question says when')
]
DayField = Annotated[
    dt.date | None, Field(description='One day as YYYY-MM-DD, which replaces the period')
]
ShelfField = Annotated[
    Name | None, Field(description='One shelf such as B3, leave it out for all of them')
]
LimitField = Annotated[
    int, Field(ge=1, le=MOST_ROWS, description='Most rows to list, all are counted')
]


# What a lookup takes, where a wrong name is an error that the model hears about
class Arguments(BaseModel):
    model_config = ConfigDict(extra='forbid')


class InPeriod(Arguments):
    period: PeriodField = 'all_time'
    day: DayField = None


class ListRuns(InPeriod):
    kind: Literal['any', 'inspect', 'move_box', 'drive'] = 'any'
    status: Literal['any', 'running', 'succeeded', 'failed', 'cancelled', 'lost'] = 'any'
    limit: LimitField = 10


class GetRun(Arguments):
    run: Annotated[
        str,
        Field(max_length=36, description="'latest', or the id of a run from another result"),
        AfterValidator(without_nul),
    ] = 'latest'
    kind: Annotated[
        Literal['any', 'inspect', 'move_box', 'drive'],
        Field(description="Which kind 'latest' means"),
    ] = 'any'


class ListInspections(InPeriod):
    shelf: ShelfField = None
    result: Literal['any', 'failed', 'ok', 'blurry', 'missing', 'wrong_id', 'nav_failed'] = 'any'
    limit: LimitField = 10


class CompareShelves(InPeriod):
    pass


class ListDeliveries(InPeriod):
    outcome: Literal[
        'any',
        'delivered',
        'not_delivered',
        'not_found',
        'pick_failed',
        'returned',
        'place_failed',
        'dock_failed',
        'canceled',
        'arm_failed',
    ] = 'any'
    limit: LimitField = 10


class ListEvents(InPeriod):
    level: Literal['problems', 'info', 'warn', 'error'] = 'problems'
    limit: LimitField = 10


class ListIncidents(InPeriod):
    kind: Literal[
        'any', 'position_jump', 'stuck', 'recovery', 'too_close', 'gave_up', 'overloaded'
    ] = 'any'
    shelf: ShelfField = None
    limit: LimitField = 10


class GetRobots(Arguments):
    pass


# period or day of the arguments -> first moment and the one after the last, None if open
def find_limits(
    arguments: InPeriod, now: dt.datetime
) -> tuple[dt.datetime | None, dt.datetime | None]:
    # By the calendar, since a day with a clock change does not have 24 hours
    def start_of(day: dt.date) -> dt.datetime:
        return dt.datetime.combine(day, dt.time(), now.tzinfo)

    day = dt.timedelta(days=1)
    today = now.date()
    if arguments.day is not None:
        try:
            limits = start_of(arguments.day), start_of(arguments.day + day)
            # Which the database does as well
            return limits[0].astimezone(dt.UTC), limits[1].astimezone(dt.UTC)
        except OverflowError:
            raise LookupProblem(f'{arguments.day} is not a day that can be looked up') from None
    match arguments.period:
        case 'today':
            return start_of(today), None
        case 'yesterday':
            return start_of(today - day), start_of(today)
        case 'last_24_hours':
            return _go_back(now, 1), None
        case 'last_7_days':
            return _go_back(now, 7), None
        case 'last_30_days':
            return _go_back(now, 30), None
    return None, None


# In UTC, because arithmetic in a time zone ignores that its clock changes
def _go_back(now: dt.datetime, days: int) -> dt.datetime:
    return now.astimezone(dt.UTC) - dt.timedelta(days=days)


def _in_period(
    column: ColumnElement, arguments: InPeriod, now: dt.datetime
) -> list[ColumnElement[bool]]:
    start, end = find_limits(arguments, now)
    # What happened while the question waited is not in the answer
    conditions = [column <= now]
    if start is not None:
        conditions.append(column >= start)
    if end is not None:
        conditions.append(column < end)
    return conditions


async def list_runs(session: AsyncSession, records: Records, arguments: ListRuns) -> dict:
    where = _in_period(Run.started_at, arguments, records.now)
    if arguments.kind != 'any':
        where.append(Run.kind == arguments.kind)
    if arguments.status != 'any':
        where.append(Run.status == arguments.status)
    counts = await _count_by(session, Run.status, where)
    runs = await session.scalars(
        select(Run).where(*where).order_by(Run.started_at.desc(), Run.id).limit(arguments.limit)
    )
    names = await _name_robots(session)
    rows = [await _describe_run(session, records, run, names) for run in runs.all()]
    chosen = [name for name in (arguments.kind, arguments.status) if name != 'any']
    what = f'Runs ({_name(", ".join(chosen))})' if chosen else 'Runs'
    return {
        'source': _cite_count(records, what, counts, arguments),
        'found': sum(counts.values()),
        'by_status': counts,
        'newest_first': rows,
    }


async def get_run(session: AsyncSession, records: Records, arguments: GetRun) -> dict:
    run = await _find_run(session, arguments, records.now)
    names = await _name_robots(session)
    described = await _describe_run(session, records, run, names)
    summary = await summarise(session, run, len(records.warehouse.waypoints))
    described['driven_m'] = round(summary.distance_m, 1)
    if run.kind == Kind.INSPECT:
        shelves = select(Inspection.shelf).where(Inspection.run_id == run.id).distinct()
        described['shelves_inspected'] = sorted(await session.scalars(shelves))
        described['blurry_below_focus_score'] = _round(records.warehouse.focus_threshold)
        failed = [Inspection.run_id == run.id, Inspection.status != InspectionStatus.OK]
        described['failed_inspections'] = await _list_inspections(
            session, records, failed, MOST_ROWS
        )
    deliveries = await session.scalars(
        select(Delivery).where(Delivery.run_id == run.id).order_by(Delivery.seq).limit(MOST_ROWS)
    )
    if delivered := [_describe_delivery(records, delivery) for delivery in deliveries]:
        described['deliveries'] = delivered
        counts = await _count_by(session, Delivery.outcome, [Delivery.run_id == run.id])
        described['deliveries_by_outcome'] = counts
    problems = [Event.run_id == run.id, Event.level.in_((EventLevel.WARN, EventLevel.ERROR))]
    # Counted, since the list ends after some
    counts = await _count_by(session, Event.code, problems)
    described['warnings_and_errors_by_code'] = _shorten(counts)
    described['warnings_and_errors'] = await _list_events(session, records, problems, MOST_ROWS)
    recording = await session.get(Recording, run.id)
    if recording is None:
        described['incidents_in_recording'] = 'not known, since this run was not recorded'
        return described
    if ends_early(recording, run):
        described['recording'] = 'ends before the run did, nothing is known of the rest'
    found = [Incident.run_id == run.id]
    counts = await _count_by(session, Incident.kind, found)
    described['incidents_by_kind'] = {_name(kind): count for kind, count in counts.items()}
    described['incidents_in_recording'] = await _list_incidents(session, records, found, MOST_ROWS)
    return described


async def list_inspections(
    session: AsyncSession, records: Records, arguments: ListInspections
) -> dict:
    where = _in_period(Inspection.stamp, arguments, records.now)
    shelf = None
    what = 'Inspections'
    if arguments.shelf is not None:
        shelf = _find_shelf(records.warehouse, arguments.shelf)
        where.append(Inspection.shelf == shelf)
        what = f'Inspections of {_name(shelf)}'
    counts = await _count_by(session, Inspection.status, where)
    if arguments.result == 'failed':
        where.append(Inspection.status != InspectionStatus.OK)
    elif arguments.result != 'any':
        where.append(Inspection.status == arguments.result)
    rows = await _list_inspections(session, records, where, arguments.limit)
    return {
        'source': _cite_count(records, what, counts, arguments, shelf),
        'shelf': shelf or 'all',
        'inspections': sum(counts.values()),
        'by_result': _in_words(counts),
        'blurry_below_focus_score': _round(records.warehouse.focus_threshold),
        'newest_first': rows,
    }


async def compare_shelves(
    session: AsyncSession, records: Records, arguments: CompareShelves
) -> dict:
    is_failed = Inspection.status != InspectionStatus.OK
    # Zero means that it could not be measured, and without a marker it is that of something else
    score = func.avg(Inspection.focus_score).filter(
        Inspection.focus_score > 0, Inspection.observed_marker.is_not(None)
    )
    query = (
        select(
            Inspection.shelf,
            func.count(),
            func.count().filter(is_failed),
            score,
            func.avg(Inspection.marker_error_m),
        )
        .where(*_in_period(Inspection.stamp, arguments, records.now))
        .group_by(Inspection.shelf)
        .order_by(func.count().filter(is_failed).desc(), Inspection.shelf)
    )
    causes = await session.execute(
        select(Inspection.shelf, Inspection.status, func.count())
        .where(is_failed, *_in_period(Inspection.stamp, arguments, records.now))
        .group_by(Inspection.shelf, Inspection.status)
        .order_by(func.count().desc(), Inspection.status)
    )
    by_shelf: dict[str, dict[str, int]] = {}
    for shelf, status, count in causes:
        by_shelf.setdefault(shelf, {})[_say(status)] = count
    when = _describe_period(arguments)
    rows = [
        {
            'source': records.cite(
                ('shelf', shelf, when),
                f'{_name(shelf)}, {when}: {failed} of {count} inspections failed',
                shelf=shelf,
            ),
            'shelf': shelf,
            'inspections': count,
            'failures': _show_failures(failed, by_shelf.get(shelf, {})),
            'mean_focus_score': _round(focus),
            'mean_marker_error_cm': _round(error, 1, 100),
        }
        for shelf, count, failed, focus, error in await session.execute(query)
    ]
    inspected = {row['shelf'] for row in rows}
    counts = {row['shelf']: row['inspections'] for row in rows}
    return {
        'source': _cite_count(records, 'Inspections', counts, arguments),
        'most_failures_first': rows,
        'blurry_below_focus_score': _round(records.warehouse.focus_threshold),
        'not_inspected': [shelf for shelf in records.warehouse.shelves if shelf not in inspected],
    }


async def list_deliveries(
    session: AsyncSession, records: Records, arguments: ListDeliveries
) -> dict:
    where = _in_period(Delivery.stamp, arguments, records.now)
    counts = await _count_by(session, Delivery.outcome, where)
    if arguments.outcome == 'not_delivered':
        where.append(Delivery.outcome != DeliveryOutcome.DELIVERED)
    elif arguments.outcome != 'any':
        where.append(Delivery.outcome == arguments.outcome)
    deliveries = await session.scalars(
        select(Delivery)
        .where(*where)
        .order_by(Delivery.stamp.desc(), Delivery.run_id, Delivery.seq)
        .limit(arguments.limit)
    )
    rows = [_describe_delivery(records, delivery) for delivery in deliveries]
    return {
        'source': _cite_count(records, 'Deliveries', counts, arguments),
        'deliveries': sum(counts.values()),
        'by_outcome': counts,
        'newest_first': rows,
    }


async def list_events(session: AsyncSession, records: Records, arguments: ListEvents) -> dict:
    where = _in_period(Event.stamp, arguments, records.now)
    if arguments.level == 'problems':
        where.append(Event.level.in_((EventLevel.WARN, EventLevel.ERROR)))
    else:
        where.append(Event.level == arguments.level)
    counts = await _count_by(session, Event.code, where)
    rows = await _list_events(session, records, where, arguments.limit)
    is_problem = arguments.level == 'problems'
    what = 'Warnings and errors' if is_problem else f'Events ({arguments.level})'
    return {
        'source': _cite_count(records, what, counts, arguments),
        'found': sum(counts.values()),
        'by_code': _shorten(counts),
        'newest_first': rows,
    }


async def list_incidents(
    session: AsyncSession, records: Records, arguments: ListIncidents
) -> dict:
    where = _in_period(Incident.started_at, arguments, records.now)
    start, end = find_limits(arguments, records.now)
    # A recording belongs to each period that a part of it is in, as its incidents do
    ended_at = Recording.started_at + Recording.length_s * literal(dt.timedelta(seconds=1))
    recorded = [Recording.started_at < end if end else Recording.started_at <= records.now]
    if start is not None:
        recorded.append(ended_at >= start)
    others = await session.scalar(
        select(func.count())
        .select_from(Run)
        .outerjoin(Recording)
        .where(Recording.run_id.is_(None), *_in_period(Run.started_at, arguments, records.now))
    )
    shelf = None
    what = 'Incidents'
    if arguments.shelf is not None:
        shelf = _find_shelf(records.warehouse, arguments.shelf)
        where.append(Incident.shelf == shelf)
        what = f'Incidents near {_name(shelf)}'
    counts = await _count_by(session, Incident.kind, where)
    if arguments.kind != 'any':
        where.append(Incident.kind == arguments.kind)
    return {
        'source': _cite_count(records, what, counts, arguments, shelf),
        'recorded_runs': await session.scalar(
            select(func.count()).select_from(Recording).where(*recorded)
        ),
        'runs_not_recorded': others and f'{others}, whether they had incidents is not known',
        'incidents': sum(counts.values()),
        'by_kind': {_name(kind): count for kind, count in counts.items()},
        'oldest_first': await _list_incidents(session, records, where, arguments.limit),
    }


async def get_robots(session: AsyncSession, records: Records, _: GetRobots) -> dict:
    robots = await session.scalars(select(Robot).order_by(Robot.id))
    described = []
    for robot in robots.all():
        tasks = await session.scalars(
            select(Task).where(Task.robot_id == robot.id, Task.status.in_(OPEN)).order_by(Task.id)
        )
        open_tasks = tasks.all()
        is_online = records.hub.robot(robot.id) is not None
        described.append(
            {
                'source': records.cite(('robot', robot.id), f'{robot.name}, as it was then'),
                'robot': robot.name,
                'online': is_online,
                'last_seen': robot.last_seen_at and records.show_time(robot.last_seen_at),
                'open_tasks_count': len(open_tasks),
                'open_tasks': [
                    {'kind': task.kind, 'status': task.status, **task.params}
                    for task in open_tasks[:MOST_ROWS]
                ],
            }
        )
    return {'robots': described}


# value to group by and conditions -> how many rows there are of each, most first
async def _count_by(
    session: AsyncSession, column: Any, where: Iterable[ColumnElement[bool]]
) -> dict[str, int]:
    rows = await session.execute(
        select(column, func.count())
        .where(*where)
        .group_by(column)
        .order_by(func.count().desc(), column)
    )
    return {value: count for value, count in rows}


# counts, most first -> the highest ones, and the sum of the others if there are any
def _shorten(counts: dict[str, int]) -> dict[str, int]:
    items = list(counts.items())
    others = sum(count for _, count in items[MOST_ROWS:])
    return dict(items[:MOST_ROWS]) | ({'others': others} if others else {})


async def _name_robots(session: AsyncSession) -> dict[int, str]:
    return {id_: name for id_, name in await session.execute(select(Robot.id, Robot.name))}


# Raises LookupProblem if there is no such run
async def _find_run(session: AsyncSession, arguments: GetRun, now: dt.datetime) -> Run:
    query: Select = (
        select(Run).where(Run.started_at <= now).order_by(Run.started_at.desc(), Run.id).limit(1)
    )
    if arguments.run == 'latest':
        if arguments.kind != 'any':
            query = query.where(Run.kind == arguments.kind)
    else:
        wanted = arguments.run.lower()
        if len(wanted) < SHORT_ID:
            raise LookupProblem("run has to be 'latest' or the id of a run from another result")
        query = query.where(cast(Run.id, String).startswith(wanted, autoescape=True))
    run = await session.scalar(query)
    if run is None:
        raise LookupProblem('There is no such run')
    return run


# name as people write it, such as B3 or shelf b3 -> its name in the warehouse
# Raises LookupProblem if there is no such shelf
def _find_shelf(warehouse: Warehouse, name: str) -> str:
    def shorten(shelf: str) -> str:
        return ''.join(filter(str.isalnum, shelf.lower())).removeprefix('shelf')

    for shelf in warehouse.shelves:
        if shorten(shelf) == shorten(name):
            return shelf
    raise LookupProblem(f"There is no shelf '{name}', only {', '.join(warehouse.shelves)}")


async def _describe_run(
    session: AsyncSession, records: Records, run: Run, names: dict[int, str]
) -> dict:
    counts = await _count_by(session, Inspection.status, [Inspection.run_id == run.id])
    task = await session.get(Task, run.task_id) if run.task_id is not None else None
    described = {
        'source': _cite_run(records, run),
        'run': str(run.id)[:SHORT_ID],
        'robot': names[run.robot_id],
        'kind': run.kind,
        'status': run.status,
        'started': records.show_time(run.started_at),
        'took': run.ended_at and _show_duration(run.ended_at - run.started_at),
    }
    if counts:
        described['inspections'] = _in_words(counts)
    if task is not None:
        described['asked_for'] = task.params
        if task.detail:
            described['detail'] = task.detail
    return described


def _cite_run(records: Records, run: Run) -> str:
    label = f'{_name(run.kind).capitalize()}, {records.show_time(run.started_at)}: {run.status}'
    return records.cite(('run', run.id), label, run_id=run.id)


# what was counted, and when -> source for the numbers, which are of no single run
def _cite_count(
    records: Records,
    what: str,
    counts: dict[str, int],
    arguments: InPeriod,
    shelf: str | None = None,
) -> str:
    label = f'{what}, {_describe_period(arguments)}: {sum(counts.values())}'
    return records.cite(('count', label), label, shelf=shelf)


# conditions -> the newest inspections, each with how the robot stood at the time
async def _list_inspections(
    session: AsyncSession, records: Records, where: Iterable[ColumnElement[bool]], limit: int
) -> list[dict]:
    last_pose = (
        select(Pose.x, Pose.y, Pose.yaw)
        .where(Pose.run_id == Inspection.run_id, Pose.stamp <= Inspection.stamp)
        .order_by(Pose.seq.desc())
        .limit(1)
        .lateral()
    )
    rows = await session.execute(
        select(Inspection, last_pose.c.x, last_pose.c.y, last_pose.c.yaw)
        .outerjoin(last_pose, text('true'))
        .where(*where)
        .order_by(Inspection.stamp.desc(), Inspection.run_id, Inspection.seq)
        .limit(limit)
    )
    waypoints = {waypoint['marker_id']: waypoint for waypoint in records.warehouse.waypoints}
    described = []
    for inspection, x, y, yaw in rows:
        when = records.show_time(inspection.stamp)
        row = {
            'source': records.cite(
                ('inspection', inspection.run_id, inspection.seq),
                f'{_name(inspection.shelf)}, marker {inspection.expected_marker}, {when}: '
                f'{_say(inspection.status)}',
                run_id=inspection.run_id,
                shelf=inspection.shelf,
            ),
            'run': str(inspection.run_id)[:SHORT_ID],
            'time': when,
            'shelf': inspection.shelf,
            'marker': inspection.expected_marker,
            'result': _say(inspection.status),
        }
        if inspection.status == InspectionStatus.WRONG_ID:
            row['saw_marker_instead'] = inspection.observed_marker
        # Without a marker there is nothing to measure
        if inspection.observed_marker is not None:
            row['focus_score'] = _round(inspection.focus_score)
            row['marker_error_cm'] = _round(inspection.marker_error_m, 1, 100)
        waypoint = waypoints.get(inspection.expected_marker)
        if waypoint is not None:
            row['side'] = waypoint['side']
            if x is not None:
                off = math.hypot(x - waypoint['x'], y - waypoint['y'])
                turned = abs(math.remainder(yaw - waypoint['yaw'], math.tau))
                row['robot_off_by_cm'] = _round(off, 0, 100)
                row['robot_turned_off_by_degrees'] = _round(math.degrees(turned))
                # A small model does not compare numbers well
                row['robot_in_place'] = off <= IN_PLACE_M and turned <= IN_PLACE_RAD
        described.append(row)
    return described


def _describe_delivery(records: Records, delivery: Delivery) -> dict:
    when = records.show_time(delivery.stamp)
    return {
        'source': records.cite(
            ('delivery', delivery.run_id, delivery.seq),
            f'{delivery.colour} box to {_name(delivery.destination)}, {when}: '
            f'{_name(delivery.outcome)}',
            run_id=delivery.run_id,
        ),
        'run': str(delivery.run_id)[:SHORT_ID],
        'time': when,
        'box': delivery.colour,
        'from': delivery.source,
        'to': delivery.destination,
        'outcome': delivery.outcome,
        'message': delivery.message,
        'grasps': delivery.pick_attempts,
        'took': _show_duration(dt.timedelta(seconds=delivery.duration_s)),
    }


async def _list_events(
    session: AsyncSession, records: Records, where: Iterable[ColumnElement[bool]], limit: int
) -> list[dict]:
    events = await session.scalars(
        select(Event)
        .where(*where)
        .order_by(Event.stamp.desc(), Event.run_id, Event.seq.desc())
        .limit(limit)
    )
    return [
        {
            'source': records.cite(
                ('event', event.run_id, event.seq),
                f'{_name(event.code).lower()}, {records.show_time(event.stamp)}',
                run_id=event.run_id,
            ),
            'run': str(event.run_id)[:SHORT_ID],
            'time': records.show_time(event.stamp),
            'level': event.level,
            'node': event.source,
            'code': event.code,
            'message': event.message,
        }
        for event in events
    ]


# conditions -> the newest incidents in the order they happened, which is how models retell them
async def _list_incidents(
    session: AsyncSession, records: Records, where: Iterable[ColumnElement[bool]], limit: int
) -> list[dict]:
    incidents = await session.scalars(
        select(Incident)
        .where(*where)
        .order_by(Incident.started_at.desc(), Incident.run_id, Incident.number.desc())
        .limit(limit)
    )
    return [
        {
            'source': records.cite(
                ('incident', incident.run_id, incident.number),
                f'{_name(incident.kind)}, {records.show_time(incident.started_at)}',
                run_id=incident.run_id,
                shelf=incident.shelf,
                at=incident.started_at,
            ),
            'run': str(incident.run_id)[:SHORT_ID],
            'time': records.show_time(incident.started_at),
            'took': _show_duration(incident.ended_at - incident.started_at),
            'kind': _name(incident.kind),
            'near_shelf': incident.shelf,
            'what_happened': incident.detail,
        }
        for incident in reversed(incidents.all())
    ]


def _describe_period(arguments: InPeriod) -> str:
    return str(arguments.day or arguments.period.replace('_', ' '))


# result of an inspection -> words for it, or a small model would answer with the name
def _say(status: str) -> str:
    return RESULTS_IN_WORDS.get(status, status)


# 3 and its causes -> 3 (2 blurry, 1 missing), since a small model mixes up what stands apart
def _show_failures(failed: int, causes: dict[str, int]) -> str:
    named = ', '.join(f'{count} {cause}' for cause, count in causes.items())
    return named if len(causes) == 1 else f'{failed} ({named})' if causes else '0'


def _in_words(counts: dict[str, int]) -> dict[str, int]:
    return {_say(status): count for status, count in counts.items()}


# shelf_B3 -> shelf B3
def _name(name: str) -> str:
    return name.replace('_', ' ')


# value, digits and a factor for its unit -> number to read, None if there is no value
def _round(value: float | None, digits: int = 0, factor: float = 1) -> float | int | None:
    return None if value is None else round(value * factor, digits or None)


def _show_duration(duration: dt.timedelta) -> str:
    minutes, seconds = divmod(max(0, round(duration.total_seconds())), 60)
    return f'{minutes} min {seconds} s' if minutes else f'{seconds} s'


@dataclass(frozen=True)
class Tool:
    # What the model reads to choose one
    description: str
    arguments: type[Arguments]
    find: Callable[[AsyncSession, Records, Any], Awaitable[dict]]


TOOLS = {
    'list_runs': Tool(
        'Counts and lists runs with their results. Use it for how many, how long and when.',
        ListRuns,
        list_runs,
    ),
    'get_run': Tool(
        'Everything about one run: failed inspections, deliveries, warnings, errors, incidents.',
        GetRun,
        get_run,
    ),
    'list_inspections': Tool(
        'Inspections of one shelf or of all: when, which marker, the result, the focus score and '
        'how the robot stood. Use it for what went wrong, and why.',
        ListInspections,
        list_inspections,
    ),
    'compare_shelves': Tool(
        'All shelves side by side: how often each failed and why, and mean measurements. '
        'Use it for which shelves failed.',
        CompareShelves,
        compare_shelves,
    ),
    'list_deliveries': Tool(
        'Counts and lists deliveries: which box, from where to where, and how it went.',
        ListDeliveries,
        list_deliveries,
    ),
    'list_events': Tool(
        'Counts and lists warnings and errors that the robot reported.', ListEvents, list_events
    ),
    'list_incidents': Tool(
        'Counts and lists what went wrong with the driving in recorded runs: the robot was stuck, '
        'lost its position, came too close to something, gave up, or its computer was overloaded.',
        ListIncidents,
        list_incidents,
    ),
    'get_robots': Tool(
        'The robots, whether they are online, and their open tasks now.', GetRobots, get_robots
    ),
}


# -> the tools in the form that the chat API takes
def describe_tools() -> list[dict[str, Any]]:
    return [
        {
            'type': 'function',
            'function': {
                'name': name,
                'description': tool.description,
                'parameters': _simplify(tool.arguments.model_json_schema()),
            },
        }
        for name, tool in TOOLS.items()
    ]


# Titles only repeat the names, and each word costs a small model time
def _simplify(schema: Any) -> Any:
    if isinstance(schema, dict):
        return {
            key: _simplify(value)
            for key, value in schema.items()
            if key != 'title' or not isinstance(value, str)
        }
    return [_simplify(item) for item in schema] if isinstance(schema, list) else schema


# name of a tool and its arguments as the model wrote them -> arguments with the ones left out
# Raises ArgumentProblem with what is wrong with them
def read_arguments(name: str, written: str) -> Arguments:
    if name not in TOOLS:
        raise ArgumentProblem(f"There is no lookup '{name}', only {', '.join(TOOLS)}")
    try:
        given = json.loads(written)
    except (ValueError, RecursionError):
        raise ArgumentProblem(f'The arguments of {name} have to be a JSON object') from None
    if isinstance(given, dict):
        # Models write null for what they leave out
        given = {key: value for key, value in given.items() if value is not None}
    try:
        return TOOLS[name].arguments.model_validate(given)
    except ValidationError as e:
        # A misspelled name is in there too, and Postgres cannot store NUL characters
        raise ArgumentProblem(describe_problems(e, name).replace('\0', '')) from None


# tool and its arguments -> what it found, as JSON that names a source for each part
# Raises LookupProblem if what it should look at does not exist
async def look_up(name: str, arguments: Arguments, records: Records) -> dict[str, Any]:
    async with records.sessions() as session:
        # The database itself refuses changes in here, and stops what takes too long
        await session.connection(execution_options={'postgresql_readonly': True})
        await session.execute(text(f"SET LOCAL statement_timeout = '{QUERY_TIMEOUT_MS}'"))
        return await TOOLS[name].find(session, records, arguments)
