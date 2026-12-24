# Runs with known results for the tests of the assistant

import datetime as dt
import uuid
import zoneinfo

from conftest import run_sql
from sqlalchemy import insert

from app.models import Delivery, Event, Inspection, Pose, Run, Task

# The clocks went forward in London on the day before, so that day had 23 hours
LONDON = zoneinfo.ZoneInfo('Europe/London')
NOW = dt.datetime(2026, 3, 30, 10, 0, tzinfo=LONDON)
PATROL, OLD_PATROL, MOVE, DRIVE = (
    uuid.UUID(f'{i}aaaaaaa-0000-4000-8000-000000000000') for i in range(1, 5)
)


def at(day, hour, minute=0, month=3):
    return dt.datetime(2026, month, day, hour, minute, tzinfo=LONDON)


# A drive that failed today, a patrol from today and one from 3 weeks ago, and a delivery that
# failed yesterday. On the patrols B3 was blurry twice, and once A2 had the marker of A3
def add_records(settings):
    runs = [
        (PATROL, 'inspect', 'succeeded', at(30, 9), at(30, 9, 5), 1),
        (OLD_PATROL, 'inspect', 'cancelled', at(9, 9), at(9, 9, 2), None),
        (MOVE, 'move_box', 'failed', at(29, 0, 30), at(29, 2, 30), None),
        (DRIVE, 'drive', 'failed', at(30, 0), None, None),
    ]
    inspections = [
        # Run, seq, minute, shelf, marker, marker that was seen, result, focus score, error (m)
        (PATROL, 1, at(30, 9, 1), 'shelf_A1', 0, 0, 'ok', 4000.4, 0.021),
        (PATROL, 2, at(30, 9, 2), 'shelf_A2', 1, 2, 'wrong_id', 3000.0, None),
        (PATROL, 3, at(30, 9, 3), 'shelf_B3', 14, 14, 'blurry', 900.6, 0.034),
        (PATROL, 4, at(30, 9, 4), 'shelf_B3', 6, None, 'missing', 409.4, None),
        (OLD_PATROL, 1, at(9, 9, 1), 'shelf_B3', 14, 14, 'blurry', 1100.0, 0.05),
    ]
    # At marker 14 it stood 30 cm to the side and turned by 10 degrees, then it drove on
    poses = [
        (1, at(30, 9, 0), 0.0, 0.0, 0.0),
        (2, at(30, 9, 3), 7.5, -2.301, 1.5708 + 0.1745),
        (3, at(30, 9, 3) + dt.timedelta(seconds=5), 7.2, 0.0, 0.0),
    ]
    events = [
        (PATROL, 5, at(30, 9, 3), 'warn', 'mission_node', 'MARKER_BLURRY', 'shelf_B3 marker 14'),
        (PATROL, 6, at(30, 9, 5), 'info', 'mission_node', 'MISSION_FINISHED', 'done'),
        # The same number as in the other run
        (MOVE, 5, at(29, 2, 30), 'error', 'delivery_node', 'PICK_FAILED', 'lost the red box'),
    ]
    run_sql(
        settings,
        insert(Task).values(
            robot_id=1, kind='inspect', params={'shelves': [], 'laps': 1}, status='succeeded'
        ),
        insert(Task).values(
            robot_id=2, kind='drive', params={'x': 1.0}, status='pending', detail=''
        ),
        insert(Run).values(
            [
                dict(
                    zip(
                        ('id', 'kind', 'status', 'started_at', 'ended_at', 'task_id'),
                        run,
                        strict=True,
                    ),
                    robot_id=1,
                )
                for run in runs
            ]
        ),
        insert(Inspection).values(
            [
                {
                    'run_id': run,
                    'seq': seq,
                    'stamp': stamp,
                    'shelf': shelf,
                    'expected_marker': marker,
                    'observed_marker': seen,
                    'status': status,
                    'focus_score': focus,
                    'marker_error_m': error,
                    'dwell_s': 0.4,
                }
                for run, seq, stamp, shelf, marker, seen, status, focus, error in inspections
            ]
        ),
        insert(Pose).values(
            [
                {
                    'run_id': PATROL,
                    'seq': seq,
                    'stamp': stamp,
                    'x': x,
                    'y': y,
                    'yaw': yaw,
                    'linear': 0.0,
                    'angular': 0.0,
                }
                for seq, stamp, x, y, yaw in poses
            ]
        ),
        insert(Event).values(
            [
                dict(
                    zip(
                        ('run_id', 'seq', 'stamp', 'level', 'source', 'code', 'message'),
                        event,
                        strict=True,
                    )
                )
                for event in events
            ]
        ),
        insert(Delivery).values(
            run_id=MOVE,
            seq=1,
            stamp=at(29, 2, 30),
            colour='red',
            source=None,
            destination='loading_bay',
            outcome='pick_failed',
            message='lost the red box',
            pick_attempts=3,
            duration_s=61.6,
        ),
    )
