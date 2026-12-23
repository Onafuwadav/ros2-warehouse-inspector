# Runs of the robots and everything they reported, for reading only

import uuid
from typing import Annotated, Any

from fastapi import APIRouter, Depends, HTTPException, Query, status
from sqlalchemy import select
from sqlalchemy.ext.asyncio import AsyncSession

from app import telemetry
from app.dependencies import Limit, Offset, SessionDep, WarehouseDep, get_user
from app.models import Delivery, Event, Inspection, Kind, Pose, Run
from app.schemas import DeliveryData, EventData, InspectionData, PoseData, RunOut, RunSummary

router = APIRouter(prefix='/runs', tags=['runs'], dependencies=[Depends(get_user)])


# run id in the path -> run
# Raises HTTPException if there is none
async def get_run(run_id: uuid.UUID, session: SessionDep) -> Run:
    run = await session.get(Run, run_id)
    if run is None:
        raise HTTPException(status.HTTP_404_NOT_FOUND, 'Run not found')
    return run


RunDep = Annotated[Run, Depends(get_run)]


# Newest first
@router.get('', response_model=list[RunOut])
async def list_runs(
    session: SessionDep,
    robot_id: Annotated[int | None, Query(ge=1, lt=2**31)] = None,
    kind: Kind | None = None,
    limit: Limit = 50,
    offset: Offset = 0,
) -> list[Run]:
    query = select(Run).order_by(Run.started_at.desc(), Run.id)
    if robot_id is not None:
        query = query.where(Run.robot_id == robot_id)
    if kind is not None:
        query = query.where(Run.kind == kind)
    return list(await session.scalars(query.limit(limit).offset(offset)))


@router.get('/{run_id}')
async def summarise_run(run: RunDep, session: SessionDep, warehouse: WarehouseDep) -> RunSummary:
    return await telemetry.summarise(session, run, len(warehouse.waypoints))


@router.get('/{run_id}/poses', response_model=list[PoseData])
async def list_poses(
    run: RunDep, session: SessionDep, limit: Limit = 1000, offset: Offset = 0
) -> list[Pose]:
    return await _list_reports(session, Pose, run, limit, offset)


@router.get('/{run_id}/inspections', response_model=list[InspectionData])
async def list_inspections(
    run: RunDep, session: SessionDep, limit: Limit = 1000, offset: Offset = 0
) -> list[Inspection]:
    return await _list_reports(session, Inspection, run, limit, offset)


@router.get('/{run_id}/deliveries', response_model=list[DeliveryData])
async def list_deliveries(
    run: RunDep, session: SessionDep, limit: Limit = 1000, offset: Offset = 0
) -> list[Delivery]:
    return await _list_reports(session, Delivery, run, limit, offset)


@router.get('/{run_id}/events', response_model=list[EventData])
async def list_events(
    run: RunDep, session: SessionDep, limit: Limit = 1000, offset: Offset = 0
) -> list[Event]:
    return await _list_reports(session, Event, run, limit, offset)


# table and run -> its rows, in the order the robot sent them
async def _list_reports(
    session: AsyncSession, table: type, run: Run, limit: int, offset: int
) -> list[Any]:
    query = select(table).where(table.run_id == run.id).order_by(table.seq)
    return list(await session.scalars(query.limit(limit).offset(offset)))
