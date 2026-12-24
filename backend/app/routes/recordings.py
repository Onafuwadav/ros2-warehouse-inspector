# Recordings of the runs, and what went wrong in them, for reading only

from typing import Annotated

from fastapi import APIRouter, Depends, HTTPException, Path, Query, Response, status
from pydantic import AwareDatetime
from sqlalchemy import select

from app.dependencies import Limit, Offset, SessionDep, get_user
from app.models import Incident, IncidentKind, Picture, Recording, Run, Signal
from app.routes.runs import RunDep
from app.schemas import IncidentOut, Name, RecordingOut, SignalOut
from app.storing import ends_early

router = APIRouter(tags=['recordings'], dependencies=[Depends(get_user)])


# Newest first
@router.get('/incidents', response_model=list[IncidentOut])
async def search_incidents(
    session: SessionDep,
    kind: IncidentKind | None = None,
    shelf: Name | None = None,
    robot_id: Annotated[int | None, Query(ge=1, lt=2**31)] = None,
    since: AwareDatetime | None = None,
    until: AwareDatetime | None = None,
    limit: Limit = 50,
    offset: Offset = 0,
) -> list[Incident]:
    query = select(Incident).order_by(
        Incident.started_at.desc(), Incident.run_id, Incident.number.desc()
    )
    if kind is not None:
        query = query.where(Incident.kind == kind)
    if shelf is not None:
        query = query.where(Incident.shelf == shelf)
    if robot_id is not None:
        query = query.join(Run, Run.id == Incident.run_id).where(Run.robot_id == robot_id)
    if since is not None:
        query = query.where(Incident.started_at >= since)
    if until is not None:
        query = query.where(Incident.started_at < until)
    return list(await session.scalars(query.limit(limit).offset(offset)))


@router.get('/runs/{run_id}/incidents', response_model=list[IncidentOut])
async def list_incidents(run: RunDep, session: SessionDep) -> list[Incident]:
    query = select(Incident).where(Incident.run_id == run.id).order_by(Incident.number)
    return list(await session.scalars(query))


@router.get('/runs/{run_id}/recording')
async def get_recording(run: RunDep, session: SessionDep) -> RecordingOut:
    recording = await session.get(Recording, run.id)
    if recording is None:
        raise HTTPException(status.HTTP_404_NOT_FOUND, 'This run has no recording')
    signals = await session.scalars(select(Signal).where(Signal.run_id == run.id))
    taken: dict[str, list[float]] = {}
    pictures = await session.execute(
        select(Picture.camera, Picture.stamp_s)
        .where(Picture.run_id == run.id)
        .order_by(Picture.camera, Picture.number)
    )
    for camera, stamp_s in pictures:
        taken.setdefault(camera, []).append(stamp_s)
    return RecordingOut(
        started_at=recording.started_at,
        length_s=recording.length_s,
        is_cut_off=ends_early(recording, run),
        signals={signal.name: SignalOut.model_validate(signal) for signal in signals},
        pictures=taken,
    )


@router.get('/runs/{run_id}/recording/{camera}/{number}', response_class=Response)
async def get_picture(
    run: RunDep,
    session: SessionDep,
    camera: Name,
    number: Annotated[int, Path(ge=0, lt=2**31)],
) -> Response:
    picture = await session.get(Picture, (run.id, camera, number))
    if picture is None:
        raise HTTPException(status.HTTP_404_NOT_FOUND, 'Picture not found')
    return Response(picture.jpeg, media_type='image/jpeg')
