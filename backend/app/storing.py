# Recording of a run and its incidents -> the database

import datetime as dt
import math
import pathlib
from typing import Any

import numpy as np
from sqlalchemy import delete, insert, select
from sqlalchemy.ext.asyncio import AsyncSession

from app import models
from app.incidents import Incident, find_incidents
from app.models import Pose, Run
from app.recordings import Picture, Recording, Signal, read_recording
from app.warehouse import Warehouse

# More than a screen has across, in pixels
MOST_POINTS = 2000
# One picture a second of each camera shows enough, and a run takes some megabytes
PICTURE_PERIOD_S = 1.0
# The robot sends its position at least every 2 s
POSITION_WINDOW = dt.timedelta(seconds=10)
# A recording goes on for longer than this after its run
SAME_END = dt.timedelta(seconds=1)
# Closer than this, an incident is next to a shelf (m)
NEAR_SHELF_M = 1.3


# signal -> at most MOST_POINTS of its points, with the lowest and highest of each part
# Infinite values, such as endless room around the robot, are left out as a line cannot show them
def thin(signal: Signal) -> Signal:
    is_finite = np.isfinite(signal.values)
    signal = Signal(signal.stamps[is_finite], signal.values[is_finite])
    count = len(signal.stamps)
    if count <= MOST_POINTS:
        return signal
    kept: set[int] = set()
    for part in np.array_split(np.arange(count), MOST_POINTS // 2):
        kept |= {part[signal.values[part].argmin()], part[signal.values[part].argmax()]}
    index = sorted(kept)
    return Signal(signal.stamps[index], signal.values[index])


# all pictures in order -> by camera, about one in each PICTURE_PERIOD_S
def choose(pictures: list[Picture]) -> dict[str, list[Picture]]:
    chosen: dict[str, list[Picture]] = {}
    for picture in pictures:
        earlier = chosen.setdefault(picture.camera, [])
        # Those that come a little too early count as in time
        if not earlier or picture.stamp_s - earlier[-1].stamp_s > PICTURE_PERIOD_S * 0.9:
            earlier.append(picture)
    return chosen


# position (m) -> shelf that the robot is next to there, None if there is none
def find_shelf(warehouse: Warehouse, x: float, y: float) -> str | None:
    distance, shelf = min(
        (math.hypot(point['x'] - x, point['y'] - y), point['shelf'])
        for point in warehouse.waypoints
    )
    return shelf if distance <= NEAR_SHELF_M else None


# Where the robot said it was when the incident began
async def _locate(session: AsyncSession, run: Run, warehouse: Warehouse, at: dt.datetime) -> dict:
    pose = await session.scalar(
        select(Pose)
        .where(Pose.run_id == run.id, Pose.stamp <= at, Pose.stamp >= at - POSITION_WINDOW)
        .order_by(Pose.stamp.desc())
        .limit(1)
    )
    if pose is None:
        return {'x': None, 'y': None, 'shelf': None}
    return {'x': pose.x, 'y': pose.y, 'shelf': find_shelf(warehouse, pose.x, pose.y)}


# Whether the recording stopped before its run, for example since the disk was full
def ends_early(recording: models.Recording, run: Run) -> bool:
    if run.ended_at is None:
        return recording.is_cut_off
    ended_at = recording.started_at + dt.timedelta(seconds=recording.length_s)
    return ended_at < run.ended_at - SAME_END


# Replaces what was stored of a recording of the run, and leaves the commit to the caller
# Raises ValueError if the robot did not report this run, or if a longer part of it is stored
async def store_recording(
    session: AsyncSession, warehouse: Warehouse, recording: Recording
) -> list[Incident]:
    run = await session.get(Run, recording.run_id)
    if run is None:
        raise ValueError(
            f'the backend knows no run {recording.run_id}. The bridge has to be running, and it '
            'reports drives only if they are tasks from the backend'
        )
    started_at = dt.datetime.fromtimestamp(recording.start_ns * 1e-9, dt.UTC)
    # There are two if the recorder was started again during the run
    stored = await session.get(models.Recording, run.id)
    if stored and stored.started_at != started_at and stored.length_s > recording.length_s:
        raise ValueError(f'there is a longer recording of run {recording.run_id} already')

    def at(stamp_s: float) -> dt.datetime:
        return started_at + dt.timedelta(seconds=stamp_s)

    async def add(table: type, rows: list[dict[str, Any]]) -> None:
        if rows:
            await session.execute(insert(table), [{'run_id': run.id, **row} for row in rows])

    await session.execute(delete(models.Recording).where(models.Recording.run_id == run.id))
    await add(
        models.Recording,
        [
            {
                'started_at': started_at,
                'length_s': recording.length_s,
                'is_cut_off': recording.is_cut_off,
            }
        ],
    )
    signals = {name: thin(signal) for name, signal in recording.signals.items()}
    await add(
        models.Signal,
        [
            {
                'name': name,
                'stamps': signal.stamps.tolist(),
                'values': signal.values.round(4).tolist(),
            }
            for name, signal in signals.items()
            if len(signal.stamps)
        ],
    )
    await add(
        models.Picture,
        [
            {'camera': camera, 'number': i, 'stamp_s': picture.stamp_s, 'jpeg': picture.jpeg}
            for camera, pictures in choose(recording.pictures).items()
            for i, picture in enumerate(pictures)
        ],
    )
    incidents = find_incidents(recording)
    await add(
        models.Incident,
        [
            {
                'number': number,
                'kind': incident.kind,
                'started_at': at(incident.start_s),
                'ended_at': at(incident.end_s),
                'detail': incident.detail,
                **await _locate(session, run, warehouse, at(incident.start_s)),
            }
            for number, incident in enumerate(incidents, start=1)
        ],
    )
    return incidents


# Raises OSError if the file cannot be read, and ValueError if it cannot be used
async def import_recording(
    session: AsyncSession, warehouse: Warehouse, path: pathlib.Path
) -> tuple[Recording, list[Incident]]:
    recording = read_recording(path)
    return recording, await store_recording(session, warehouse, recording)
