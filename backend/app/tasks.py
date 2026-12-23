# Queue of tasks for each robot, which gets one at a time

from typing import Any

from fastapi import HTTPException, status
from sqlalchemy import select
from sqlalchemy.ext.asyncio import AsyncSession

from app.hub import Hub, RobotConnection
from app.messages import Ready, TaskReport
from app.models import Robot, Task, TaskStatus
from app.schemas import DriveIn, InspectIn, MoveBoxIn, TaskOut
from app.warehouse import Warehouse

# The robot has these, so it gets no other task before they end
ACTIVE = (TaskStatus.SENT, TaskStatus.RUNNING, TaskStatus.CANCELLING)
# Those that have not ended
OPEN = (TaskStatus.PENDING, *ACTIVE)


# requested task -> why the robot could never do it, None if it could
def find_problem(task: DriveIn | InspectIn | MoveBoxIn, warehouse: Warehouse) -> str | None:
    if isinstance(task, DriveIn):
        if not warehouse.fits(task.x, task.y):
            return f'The robot does not fit at ({task.x:.2f}, {task.y:.2f})'
        return None
    if isinstance(task, InspectIn):
        return _find_unknown(task.shelves, warehouse.shelves, 'shelf')
    if task.destination in task.sources:
        return f"'{task.destination}' is both a source and the destination"
    stations = [*task.sources, task.destination]
    return _find_unknown([task.colour], warehouse.colours, 'colour') or _find_unknown(
        stations, list(warehouse.stations), 'station'
    )


def _find_unknown(names: list[str], known: list[str], what: str) -> str | None:
    for name in names:
        if name not in known:
            return f"There is no {what} '{name}', only {', '.join(known)}"
    return None


# Makes other changes to this robot's tasks wait until the session commits
# robot -> its row, None if there is no such robot
async def lock_robot(session: AsyncSession, robot_id: int) -> Robot | None:
    return await session.get(Robot, robot_id, with_for_update=True)


# robot and checked task -> stored task, sent at once if the robot is free
# Raises HTTPException if there is no such robot
async def add_task(
    session: AsyncSession,
    hub: Hub,
    robot_id: int,
    user_id: int,
    data: DriveIn | InspectIn | MoveBoxIn,
) -> Task:
    if await lock_robot(session, robot_id) is None:
        raise HTTPException(status.HTTP_404_NOT_FOUND, 'Robot not found')
    params = data.model_dump(exclude={'kind'})
    task = Task(robot_id=robot_id, created_by=user_id, kind=data.kind, params=params)
    session.add(task)
    await session.commit()
    _tell_dashboards(hub, task)
    await send_next(session, hub, robot_id)
    await session.refresh(task)
    return task


# Sends the oldest waiting task if the robot is ready for one
async def send_next(session: AsyncSession, hub: Hub, robot_id: int) -> None:
    await lock_robot(session, robot_id)
    tasks = await session.scalars(
        select(Task)
        .where(Task.robot_id == robot_id, Task.status.in_((*ACTIVE, TaskStatus.PENDING)))
        .order_by(Task.id)
        # The lock was let go since this session read them
        .execution_options(populate_existing=True)
    )
    open_tasks = tasks.all()
    robot = hub.robot(robot_id)
    busy = any(task.status in ACTIVE for task in open_tasks)
    send = bool(open_tasks) and not busy and robot is not None and robot.ready
    if send:
        open_tasks[0].status = TaskStatus.SENT
    await session.commit()
    if send:
        robot.send({'type': 'task', 'task': to_json(open_tasks[0])})
        _tell_dashboards(hub, open_tasks[0])


# task -> the same task, stopped or about to be
# Raises HTTPException if there is no such task, or if it has ended
async def cancel_task(session: AsyncSession, hub: Hub, task_id: int) -> Task:
    robot_id = await session.scalar(select(Task.robot_id).where(Task.id == task_id))
    if robot_id is None:
        raise HTTPException(status.HTTP_404_NOT_FOUND, 'Task not found')
    await lock_robot(session, robot_id)
    task = await session.get_one(Task, task_id)
    if task.status == TaskStatus.PENDING:
        task.status = TaskStatus.CANCELLED
    elif task.status in ACTIVE:
        task.status = TaskStatus.CANCELLING
    else:
        raise HTTPException(status.HTTP_409_CONFLICT, f'The task has already {task.status}')
    await session.commit()
    if task.status == TaskStatus.CANCELLING:
        _send_cancel(hub, task)
    _tell_dashboards(hub, task)
    return task


# Tells the robot to stop, or leaves it to resume() if the robot is not ready
def _send_cancel(hub: Hub, task: Task) -> None:
    robot = hub.robot(task.robot_id)
    if robot is not None and robot.ready:
        robot.send({'type': 'cancel_task', 'task_id': task.id})


# Stores how a task goes, and sends the next one once it has ended
# Raises ValueError if the robot does not have this task, or said before that it ended otherwise
async def store_status(session: AsyncSession, hub: Hub, robot_id: int, report: TaskReport) -> None:
    await lock_robot(session, robot_id)
    task = await session.get(Task, report.task_id)
    if task is None or task.robot_id != robot_id or task.status == TaskStatus.PENDING:
        raise ValueError(f'Task {report.task_id} was not sent to this robot')
    if task.status == report.status:
        return
    if task.status not in ACTIVE:
        # Reports may come twice, and by the second time the task has moved on
        if report.status == TaskStatus.RUNNING:
            return
        raise ValueError(f'Task {task.id} has already {task.status}')
    if report.status == TaskStatus.RUNNING and task.status == TaskStatus.CANCELLING:
        # The robot may have heard of the cancel before it had the task
        await session.commit()
        _send_cancel(hub, task)
        return
    task.status = report.status
    task.detail = report.detail
    await session.commit()
    _tell_dashboards(hub, task)
    await send_next(session, hub, robot_id)


# Brings the tasks in line with what a robot does that has just connected, then sends the next one
async def resume(
    session: AsyncSession, hub: Hub, robot_id: int, robot: RobotConnection, report: Ready
) -> None:
    await lock_robot(session, robot_id)
    # Only now, or else a task sent just before would look like one that got lost
    robot.ready = True
    tasks = await session.scalars(
        select(Task).where(Task.robot_id == robot_id, Task.status.in_(ACTIVE)).order_by(Task.id)
    )
    changed = []
    for task in tasks.all():
        if task.id == report.task_id:
            if task.status == TaskStatus.CANCELLING:
                robot.send({'type': 'cancel_task', 'task_id': task.id})
            continue
        changed.append(task)
        if task.status == TaskStatus.SENT:
            # It got lost on the way
            task.status = TaskStatus.PENDING
        elif task.status == TaskStatus.CANCELLING:
            task.status = TaskStatus.CANCELLED
        else:
            task.status = TaskStatus.FAILED
            task.detail = 'The robot restarted before the task ended'
    await session.commit()
    for task in changed:
        _tell_dashboards(hub, task)
    await send_next(session, hub, robot_id)


def to_json(task: Task) -> dict[str, Any]:
    return TaskOut.model_validate(task).model_dump(mode='json')


def _tell_dashboards(hub: Hub, task: Task) -> None:
    hub.broadcast({'type': 'task', 'task': to_json(task)})
