# Tasks that users give the robots

from typing import Annotated

from fastapi import APIRouter, Depends, HTTPException, Path, status
from sqlalchemy import select

from app import tasks
from app.dependencies import (
    HubDep,
    Limit,
    Offset,
    SessionDep,
    UserDep,
    WarehouseDep,
    get_user,
)
from app.models import Task
from app.schemas import TaskIn, TaskOut

router = APIRouter(tags=['tasks'], dependencies=[Depends(get_user)])

# Fits the id columns
Id = Annotated[int, Path(ge=1, lt=2**31)]


@router.post('/robots/{robot_id}/tasks', status_code=status.HTTP_201_CREATED)
async def add_task(
    robot_id: Id,
    data: TaskIn,
    session: SessionDep,
    hub: HubDep,
    warehouse: WarehouseDep,
    user: UserDep,
) -> TaskOut:
    problem = tasks.find_problem(data, warehouse)
    if problem:
        raise HTTPException(status.HTTP_422_UNPROCESSABLE_CONTENT, problem)
    return TaskOut.model_validate(await tasks.add_task(session, hub, robot_id, user.id, data))


# Newest first, and only those that have not ended if only_open is true
@router.get('/robots/{robot_id}/tasks', response_model=list[TaskOut])
async def list_tasks(
    robot_id: Id,
    session: SessionDep,
    only_open: bool = False,
    limit: Limit = 50,
    offset: Offset = 0,
) -> list[Task]:
    query = select(Task).where(Task.robot_id == robot_id).order_by(Task.id.desc())
    if only_open:
        query = query.where(Task.status.in_(tasks.OPEN))
    return list(await session.scalars(query.limit(limit).offset(offset)))


# A task that the robot already has stays "cancelling" until the robot has stopped
@router.post('/tasks/{task_id}/cancel')
async def cancel_task(task_id: Id, session: SessionDep, hub: HubDep) -> TaskOut:
    return TaskOut.model_validate(await tasks.cancel_task(session, hub, task_id))
