# Stores what the robot reports about its runs, and sums it up

import uuid

from sqlalchemy import Float, func, select, update
from sqlalchemy.dialects.postgresql import insert
from sqlalchemy.ext.asyncio import AsyncSession

from app.hub import Hub
from app.messages import Report, RunEnd, RunStart
from app.models import Delivery, Event, Inspection, InspectionStatus, Pose, Run, RunStatus, Task
from app.schemas import RunOut, RunSummary

# Message type -> table it is stored in
TABLES = {'pose': Pose, 'inspection': Inspection, 'delivery': Delivery, 'event': Event}


# Stores a new run, and gives up on earlier ones that never ended
# Raises ValueError if the run or its task belongs to another robot
async def start_run(session: AsyncSession, hub: Hub, robot_id: int, message: RunStart) -> None:
    if message.task_id is not None:
        task = await session.get(Task, message.task_id)
        if task is None or task.robot_id != robot_id:
            raise ValueError(f'Task {message.task_id} was not sent to this robot')
    run = await session.scalar(
        insert(Run)
        .values(
            id=message.run_id,
            robot_id=robot_id,
            task_id=message.task_id,
            kind=message.kind,
            status=RunStatus.RUNNING,
            started_at=message.stamp,
        )
        .on_conflict_do_nothing()
        .returning(Run)
    )
    if run is None:
        # The message came twice, unless another robot took the same name for its run
        await _get_run(session, robot_id, message.run_id)
        return
    await give_up_runs(session, hub, robot_id, message.run_id)
    _tell_dashboards(hub, run)


# Marks the robot's runs that have not ended as lost, except the current one, and commits
async def give_up_runs(
    session: AsyncSession, hub: Hub, robot_id: int, current: uuid.UUID | None
) -> None:
    lost = await session.scalars(
        update(Run)
        .where(Run.robot_id == robot_id, Run.status == RunStatus.RUNNING, Run.id != current)
        .values(status=RunStatus.LOST)
        .returning(Run)
    )
    runs = lost.all()
    await session.commit()
    for run in runs:
        _tell_dashboards(hub, run)


# Stores how a run ended, also if it was given up before
# Raises ValueError if the robot has no such run, or said before that it ended otherwise
async def end_run(session: AsyncSession, hub: Hub, robot_id: int, message: RunEnd) -> None:
    run = await _get_run(session, robot_id, message.run_id)
    if run.status == message.status:
        return
    if run.status not in (RunStatus.RUNNING, RunStatus.LOST):
        raise ValueError(f'Run {run.id} has already {run.status}')
    run.status = message.status
    run.ended_at = message.stamp
    await session.commit()
    _tell_dashboards(hub, run)


# Stores a report and passes it on, or only passes it on if it is a position between runs
# Raises ValueError if the robot has no such run
async def store(session: AsyncSession, hub: Hub, robot_id: int, report: Report) -> None:
    if report.run_id is not None:
        await _get_run(session, robot_id, report.run_id)
        result = await session.execute(
            insert(TABLES[report.type])
            .values(run_id=report.run_id, seq=report.seq, **report.data.model_dump())
            .on_conflict_do_nothing()
        )
        await session.commit()
        if result.rowcount == 0:
            return
    message = {
        'type': report.type,
        'robot_id': robot_id,
        'run_id': report.run_id and str(report.run_id),
        'data': report.data.model_dump(mode='json'),
    }
    if report.type == 'pose':
        hub.broadcast_pose(robot_id, message)
    else:
        hub.broadcast(message)


# run and how many markers a patrol looks at -> the run with its distance and results
async def summarise(session: AsyncSession, run: Run, markers_total: int) -> RunSummary:
    here = func.point(Pose.x, Pose.y)
    before = func.point(
        func.lag(Pose.x).over(order_by=Pose.seq), func.lag(Pose.y).over(order_by=Pose.seq)
    )
    # Distance between two points in Postgres, which cannot underflow like squares can
    steps = select(here.op('<->', return_type=Float)(before).label('m')).where(
        Pose.run_id == run.id
    )
    distance = await session.scalar(select(func.coalesce(func.sum(steps.subquery().c.m), 0.0)))
    counts = await session.execute(
        select(Inspection.status, func.count())
        .where(Inspection.run_id == run.id)
        .group_by(Inspection.status)
    )
    markers_read = await session.scalar(
        select(func.count(Inspection.expected_marker.distinct())).where(
            Inspection.run_id == run.id, Inspection.status == InspectionStatus.OK
        )
    )
    return RunSummary(
        **RunOut.model_validate(run).model_dump(),
        distance_m=distance,
        inspections={status: count for status, count in counts},
        markers_read=markers_read,
        markers_total=markers_total,
    )


async def _get_run(session: AsyncSession, robot_id: int, run_id: uuid.UUID) -> Run:
    run = await session.get(Run, run_id)
    if run is None or run.robot_id != robot_id:
        raise ValueError(f'This robot has no run {run_id}')
    return run


def _tell_dashboards(hub: Hub, run: Run) -> None:
    hub.broadcast({'type': 'run', 'run': RunOut.model_validate(run).model_dump(mode='json')})
