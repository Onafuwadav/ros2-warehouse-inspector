# Runs from the database -> JSON that the dashboard replays when it has no backend

# Usage from backend/, with the ids of the runs in the order they are to be replayed:
#   python export_demo.py [--output FILE] RUN_ID [RUN_ID ...]

import argparse
import asyncio
import json
import pathlib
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

DEMO_FILE = BACKEND_DIR.parent / 'dashboard' / 'public' / 'demo.json'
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


def main() -> None:
    parser = argparse.ArgumentParser(description='Write runs for the demo of the dashboard')
    parser.add_argument('run_ids', metavar='RUN_ID', type=uuid.UUID, nargs='+')
    parser.add_argument('--output', type=pathlib.Path, default=DEMO_FILE, help='JSON file')
    args = parser.parse_args()
    exported = asyncio.run(export(args.run_ids))
    # Only now, so that a wrong id leaves the old file as it is
    args.output.write_text(json.dumps(exported, separators=(',', ':')) + '\n')
    print(f'Exported {len(args.run_ids)} runs')


if __name__ == '__main__':
    main()
