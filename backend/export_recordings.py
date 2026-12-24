# Recorded runs from the database, with their incidents -> what the demo of the dashboard shows

# Writes recordings.json, and <id of the run>.json with its pictures, both into dashboard/public
# The runs that were in there before are removed

# Usage from backend/, after import_recording.py. START moves a run to that time, in UTC:
#   python export_recordings.py RUN_ID[=START] [RUN_ID[=START] ...]

import argparse
import asyncio
import base64
import datetime as dt
import json
import pathlib
import shutil
import subprocess
import tempfile
import uuid
from typing import Any

from fastapi import HTTPException
from sqlalchemy import select

from app.config import Settings
from app.database import make_engine, make_sessions
from app.models import Picture, Run
from app.routes.recordings import get_recording, list_incidents
from app.schemas import IncidentOut
from app.warehouse import Warehouse, load_warehouse
from export_demo import PUBLIC_DIR, export_run, shorten
from measure_assistant import NOW, RECORDINGS, is_in_time, move, read_start

# What makes the pictures small but still clear enough
PICTURE_OPTIONS = ('-vf', 'scale=320:-2', '-q:v', '9')


# run and when it should have started, None to leave it -> everything about it, as the demo has it
# Raises SystemExit if there is no such run, or if it was not recorded
async def export_recorded(
    session: Any, warehouse: Warehouse, run_id: uuid.UUID, start: dt.datetime | None
) -> dict[str, Any]:
    exported = await export_run(session, run_id, warehouse)
    run = await session.get(Run, run_id)
    try:
        recording = await get_recording(run, session)
    except HTTPException as error:
        raise SystemExit(f'Run {run_id}: {error.detail}') from None
    incidents = await list_incidents(run, session)
    exported['recording'] = shorten(recording.model_dump(mode='json'))
    exported['incidents'] = [
        shorten(IncidentOut.model_validate(incident).model_dump(mode='json'))
        for incident in incidents
    ]
    return move(exported, start or run.started_at)


# run -> its smaller pictures by camera, as base64 and in the order in which they were taken
# Raises SystemExit if ffmpeg fails
async def export_pictures(session: Any, run_id: uuid.UUID) -> dict[str, list[str]]:
    pictures = await session.scalars(
        select(Picture).where(Picture.run_id == run_id).order_by(Picture.camera, Picture.number)
    )
    by_camera: dict[str, list[bytes]] = {}
    for picture in pictures:
        by_camera.setdefault(picture.camera, []).append(picture.jpeg)
    return {
        camera: [base64.b64encode(jpeg).decode() for jpeg in shrink(jpegs)]
        for camera, jpegs in by_camera.items()
    }


# pictures in order -> the same ones, smaller. Raises SystemExit if ffmpeg fails
def shrink(jpegs: list[bytes]) -> list[bytes]:
    with tempfile.TemporaryDirectory() as folder:
        for i, jpeg in enumerate(jpegs):
            pathlib.Path(folder, f'{i:06}.jpg').write_bytes(jpeg)
        made = subprocess.run(
            ['ffmpeg', '-v', 'error', '-i', f'{folder}/%06d.jpg', *PICTURE_OPTIONS]
            + ['-start_number', '0', f'{folder}/small_%06d.jpg']
        )
        small = sorted(pathlib.Path(folder).glob('small_*.jpg'))
        if made.returncode != 0 or len(small) != len(jpegs):
            raise SystemExit('ffmpeg could not make the pictures smaller')
        return [path.read_bytes() for path in small]


# runs and when each should have started -> everything about them, and their pictures
# Raises SystemExit if one of them cannot be exported
async def export_all(chosen: list[tuple[uuid.UUID, dt.datetime | None]]) -> tuple[list, dict]:
    settings = Settings()
    warehouse = load_warehouse(settings.bringup_dir)
    engine = make_engine(settings)
    try:
        async with make_sessions(engine)() as session:
            runs = [
                await export_recorded(session, warehouse, run_id, start)
                for run_id, start in chosen
            ]
            pictures = {run_id: await export_pictures(session, run_id) for run_id, _ in chosen}
    finally:
        await engine.dispose()
    return runs, pictures


# files and what goes into them -> all of them written, or none if there is an error before the end
def write_all(files: dict[pathlib.Path, Any]) -> None:
    unfinished = {path: path.with_suffix('.tmp') for path in files}
    try:
        for path, value in files.items():
            unfinished[path].write_text(json.dumps(value, separators=(',', ':')) + '\n')
        for path in files:
            unfinished[path].replace(path)
    finally:
        for leftover in unfinished.values():
            leftover.unlink(missing_ok=True)


def read_run(value: str) -> tuple[uuid.UUID, dt.datetime | None]:
    return read_start(value) if '=' in value else (uuid.UUID(value), None)


def main() -> None:
    parser = argparse.ArgumentParser(description='Write recorded runs for the demo')
    parser.add_argument('runs', metavar='RUN_ID[=START]', type=read_run, nargs='+')
    args = parser.parse_args()
    if shutil.which('ffmpeg') is None:
        parser.error('ffmpeg is not installed')
    if len({run_id for run_id, _ in args.runs}) < len(args.runs):
        parser.error('each run can only be named once')
    runs, pictures = asyncio.run(export_all(args.runs))
    if not all(is_in_time(run) for run in runs):
        parser.error(f'the runs have to end before {NOW:%Y-%m-%d %H:%M} UTC, name a START')
    old = json.loads(RECORDINGS.read_text())['runs'] if RECORDINGS.exists() else []
    files = {PUBLIC_DIR / f'{run_id}.json': content for run_id, content in pictures.items()}
    # Last, so that it never names pictures that are not there yet
    write_all({**files, RECORDINGS: {'runs': runs}})
    for run in old:
        if uuid.UUID(run['run']['id']) not in pictures:
            (PUBLIC_DIR / f'{run["run"]["id"]}.json').unlink(missing_ok=True)
    print(f'Exported {len(runs)} recorded runs')


if __name__ == '__main__':
    main()
