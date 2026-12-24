# Recordings of runs, as inspector_recorder writes them -> the database, with their incidents

# Usage from backend/, for the folder of each recording. Importing one again replaces it, and of
# two recordings of the same run the longer one is kept:
#   python import_recording.py ../recordings/*

# Exits 1 if one of them could not be imported, after the others

import argparse
import asyncio
import pathlib

from app.config import Settings
from app.database import make_engine, make_sessions
from app.storing import import_recording
from app.warehouse import load_warehouse


# recordings -> how many could not be imported
async def import_all(paths: list[pathlib.Path]) -> int:
    settings = Settings()
    warehouse = load_warehouse(settings.bringup_dir)
    engine = make_engine(settings)
    failed = 0
    try:
        for path in paths:
            try:
                async with make_sessions(engine).begin() as session:
                    recording, incidents = await import_recording(session, warehouse, path)
            except (OSError, ValueError) as e:
                failed += 1
                # An OSError names the whole path
                why = e.strerror if isinstance(e, OSError) else e
                print(f'{path.name} was not imported: {why}')
                continue
            count = f'{len(incidents)} incident{"" if len(incidents) == 1 else "s"}'
            print(
                f'{path.name}: {recording.length_s:.0f} s, {count}'
                f'{", it ends in the middle" if recording.is_cut_off else ""}'
            )
            for incident in incidents:
                print(f'  {incident.start_s:.0f} s: {incident.detail}')
    finally:
        await engine.dispose()
    return failed


def main() -> None:
    parser = argparse.ArgumentParser(description='Import recordings and find their incidents')
    parser.add_argument('recordings', type=pathlib.Path, nargs='+', help='folders or .mcap files')
    args = parser.parse_args()
    if asyncio.run(import_all(args.recordings)):
        raise SystemExit(1)


if __name__ == '__main__':
    main()
