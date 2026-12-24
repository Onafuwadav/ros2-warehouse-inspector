# Runs from the database and pictures of the cameras -> what the dashboard replays as a demo

# Usage from backend/, with folders that eval/record_frames.py filled during the runs:
#   python export_demo.py --cameras DIR [DIR ...] --runs RUN_ID [RUN_ID ...]

import argparse
import asyncio
import datetime as dt
import json
import pathlib
import shutil
import subprocess
import tempfile
import uuid
from typing import Any

from sqlalchemy import select

from app.config import BACKEND_DIR, Settings
from app.database import make_engine, make_sessions
from app.models import Delivery, Event, Inspection, Pose, Run, RunStatus
from app.routes.robots import describe_warehouse
from app.schemas import DeliveryData, EventData, InspectionData, PoseData
from app.telemetry import summarise
from app.warehouse import Warehouse, load_warehouse

PUBLIC_DIR = BACKEND_DIR.parent / 'dashboard' / 'public'
# Pictures per second of a video, and what makes it small but still clear enough
VIDEO_FPS = 5
# A picture that is complete in itself every 2 s makes jumping quick
VIDEO_OPTIONS = (
    *('-c:v', 'libx264', '-preset', 'veryslow', '-crf', '32', '-g', str(2 * VIDEO_FPS)),
    *('-pix_fmt', 'yuv420p', '-movflags', '+faststart'),
)
REPORTS = {
    'poses': (Pose, PoseData),
    'inspections': (Inspection, InspectionData),
    'deliveries': (Delivery, DeliveryData),
    'events': (Event, EventData),
}


# Raises SystemExit if there is no such run, or if it has not ended
async def export_run(session: Any, run_id: uuid.UUID, warehouse: Warehouse) -> dict[str, Any]:
    run = await session.get(Run, run_id)
    if run is None or run.ended_at is None or run.status == RunStatus.RUNNING:
        raise SystemExit(f'There is no run {run_id} that has ended')
    exported = {
        'run': (await summarise(session, run, len(warehouse.waypoints))).model_dump(mode='json')
    }
    for name, (table, schema) in REPORTS.items():
        rows = await session.scalars(
            select(table).where(table.run_id == run.id).order_by(table.seq)
        )
        exported[name] = [schema.model_validate(row).model_dump(mode='json') for row in rows]
    return shorten(exported)


async def export(run_ids: list[uuid.UUID]) -> dict[str, Any]:
    settings = Settings()
    warehouse = load_warehouse(settings.bringup_dir)
    engine = make_engine(settings)
    try:
        async with make_sessions(engine)() as session:
            runs = [await export_run(session, run_id, warehouse) for run_id in run_ids]
    finally:
        await engine.dispose()
    return {'warehouse': describe_warehouse(warehouse).model_dump(mode='json'), 'runs': runs}


# Three decimals are enough to look at, and make the file a third smaller
def shorten(value: Any) -> Any:
    if isinstance(value, float):
        return round(value, 3)
    if isinstance(value, dict):
        return {key: shorten(item) for key, item in value.items()}
    if isinstance(value, list):
        return [shorten(item) for item in value]
    return value


# folder with a JPEG per picture, named by its time (ms since 1970), and start and end of a run
# -> the picture to show at each moment of the video, none if the camera was off for the whole run
def choose_pictures(
    folder: pathlib.Path, start: dt.datetime, end: dt.datetime
) -> list[pathlib.Path]:
    first, last = 1000 * start.timestamp(), 1000 * end.timestamp()
    pictures = sorted((int(file.stem), file) for file in folder.glob('*.jpg'))
    pictures = [(stamp, file) for stamp, file in pictures if first <= stamp <= last]
    if not pictures:
        return []
    chosen = []
    at = 0
    for i in range(int((last - first) / 1000 * VIDEO_FPS) + 1):
        while at + 1 < len(pictures) and pictures[at + 1][0] <= first + 1000 * i / VIDEO_FPS:
            at += 1
        chosen.append(pictures[at][1])
    return chosen


# run as exported, and folders of the cameras -> video of the run, one camera below the other
# Raises SystemExit if there are no pictures of the run, or ffmpeg fails
def make_video(run: dict[str, Any], cameras: list[pathlib.Path], video: pathlib.Path) -> None:
    start, end = (dt.datetime.fromisoformat(run[name]) for name in ('started_at', 'ended_at'))
    views = [view for view in (choose_pictures(folder, start, end) for folder in cameras) if view]
    if not views:
        raise SystemExit(f'There are no pictures of run {run["id"]}')
    with tempfile.TemporaryDirectory() as folder:
        inputs = []
        for camera, pictures in enumerate(views):
            for number, picture in enumerate(pictures):
                pathlib.Path(folder, f'{camera}_{number:06}.jpg').symlink_to(picture.resolve())
            inputs += ['-framerate', str(VIDEO_FPS), '-i', f'{folder}/{camera}_%06d.jpg']
        stack = ['-filter_complex', f'vstack=inputs={len(views)}'] if len(views) > 1 else []
        made = subprocess.run(
            ['ffmpeg', '-v', 'error', '-y', *inputs, *stack, *VIDEO_OPTIONS, str(video)]
        )
    if made.returncode != 0:
        raise SystemExit(f'ffmpeg could not make the video of run {run["id"]}')


# folder with an older demo or none, what was exported, and folder with its videos -> the new demo
# Raises OSError if a file cannot be written, and then leaves the older demo as it was
def replace_demo(output: pathlib.Path, exported: dict[str, Any], videos: pathlib.Path) -> None:
    file = output / 'demo.json'
    old = json.loads(file.read_text())['runs'] if file.exists() else []
    kept = {video.name for video in videos.iterdir()}
    unfinished = file.with_suffix('.tmp')
    leftovers = [unfinished, *(output / name for name in kept if not (output / name).exists())]
    try:
        for name in kept:
            shutil.move(videos / name, output / name)
        unfinished.write_text(json.dumps(exported, separators=(',', ':')) + '\n')
        unfinished.replace(file)
    except OSError:
        for leftover in leftovers:
            leftover.unlink(missing_ok=True)
        raise
    for name in {f'{part["run"]["id"]}.mp4' for part in old} - kept:
        (output / name).unlink(missing_ok=True)


def main() -> None:
    parser = argparse.ArgumentParser(description='Write runs for the demo of the dashboard')
    parser.add_argument('--runs', metavar='RUN_ID', type=uuid.UUID, nargs='+', required=True)
    parser.add_argument('--cameras', metavar='DIR', type=pathlib.Path, nargs='+', required=True)
    parser.add_argument('--output', type=pathlib.Path, default=PUBLIC_DIR, help='folder')
    args = parser.parse_args()
    if shutil.which('ffmpeg') is None:
        parser.error('ffmpeg is not installed')
    if not args.output.is_dir():
        parser.error('--output must be a folder')
    exported = asyncio.run(export(args.runs))
    with tempfile.TemporaryDirectory() as folder:
        for part in exported['runs']:
            make_video(part['run'], args.cameras, pathlib.Path(folder, f'{part["run"]["id"]}.mp4'))
        # Only now, so that a mistake leaves the old files as they are
        replace_demo(args.output, exported, pathlib.Path(folder))
    print(f'Exported {len(args.runs)} runs')


if __name__ == '__main__':
    main()
