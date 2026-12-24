# What the assistant can look up, on runs with known results

import asyncio
import datetime as dt
import json
import math

import pytest
from conftest import run_sql
from records import DRIVE, MOVE, NOW, OLD_PATROL, PATROL, add_records, at
from sqlalchemy import false, insert, literal, select, text, update
from sqlalchemy.exc import DBAPIError

from app import lookups
from app.config import BACKEND_DIR
from app.database import make_engine, make_sessions
from app.hub import Hub, RobotConnection
from app.lookups import LookupProblem, Records, find_limits, look_up, read_arguments
from app.models import (
    Delivery,
    Event,
    Incident,
    IncidentKind,
    Inspection,
    Pose,
    Recording,
    Robot,
    Run,
    Task,
)
from app.warehouse import load_warehouse

WAREHOUSE = load_warehouse(BACKEND_DIR.parent / 'ros2_ws' / 'src' / 'inspector_bringup')


# Function that looks something up -> what it found, and the sources it named
@pytest.fixture
def find(client, settings):
    add_records(settings)

    def find(tool, now=NOW, hub=None, **arguments):
        async def run():
            engine = make_engine(settings)
            records = Records(make_sessions(engine), hub or Hub(), WAREHOUSE, now)
            try:
                checked = read_arguments(tool, json.dumps(arguments))
                return await look_up(tool, checked, records), records.sources
            finally:
                await engine.dispose()

        return asyncio.run(run())

    return find


def test_runs_are_counted_and_listed_newest_first(find):
    found, sources = find('list_runs')
    assert (found['found'], found['by_status']) == (
        4,
        {'failed': 2, 'cancelled': 1, 'succeeded': 1},
    )
    assert [run['kind'] for run in found['newest_first']] == [
        'inspect',
        'drive',
        'move_box',
        'inspect',
    ]
    assert found['newest_first'][0] == {
        'source': '[1]',
        'run': '1aaaaaaa',
        'robot': 'robot_1',
        'kind': 'inspect',
        'status': 'succeeded',
        'started': 'Mon 30 Mar 2026 09:00',
        'took': '5 min 0 s',
        'inspections': {'blurry': 1, 'missing': 1, 'ok': 1, 'wrong marker': 1},
        'asked_for': {'shelves': [], 'laps': 1},
    }
    assert found['newest_first'][1]['took'] is None
    assert [source.number for source in sources] == [1, 2, 3, 4, 5]
    # The count is of no single run
    assert found['source'] == '[5]'
    assert (sources[4].run_id, sources[4].label) == (None, 'Runs, all time: 4')
    assert (sources[0].run_id, sources[0].label) == (
        PATROL,
        'Inspect, Mon 30 Mar 2026 09:00: succeeded',
    )


@pytest.mark.parametrize(
    'arguments, kinds',
    [
        ({'kind': 'inspect'}, ['inspect', 'inspect']),
        ({'status': 'failed'}, ['drive', 'move_box']),
        ({'kind': 'drive', 'status': 'succeeded'}, []),
        ({'period': 'today'}, ['inspect', 'drive']),
        ({'period': 'yesterday'}, ['move_box']),
        ({'period': 'last_24_hours'}, ['inspect', 'drive']),
        ({'period': 'last_7_days'}, ['inspect', 'drive', 'move_box']),
        ({'day': '2026-03-09'}, ['inspect']),
        # The day counts, whatever the period says
        ({'day': '2026-03-29', 'period': 'today'}, ['move_box']),
    ],
)
def test_runs_can_be_chosen(find, arguments, kinds):
    found, _ = find('list_runs', **arguments)
    assert [run['kind'] for run in found['newest_first']] == kinds
    assert found['found'] == len(kinds)


@pytest.mark.parametrize(
    'tool, arguments, label',
    [
        ('list_runs', {'kind': 'move_box'}, 'Runs (move box), all time: 1'),
        ('list_runs', {'kind': 'drive', 'status': 'failed'}, 'Runs (drive, failed), all time: 1'),
        (
            'list_inspections',
            {'shelf': 'B3', 'period': 'today'},
            'Inspections of shelf B3, today: 2',
        ),
        ('list_deliveries', {'outcome': 'delivered'}, 'Deliveries, all time: 1'),
        ('list_events', {'day': '2026-03-29'}, 'Warnings and errors, 2026-03-29: 1'),
        ('list_events', {'level': 'info'}, 'Events (info), all time: 1'),
    ],
)
def test_counts_have_a_source_that_says_what_was_counted(find, tool, arguments, label):
    found, sources = find(tool, **arguments)
    assert found['source'] == f'[{len(sources)}]'
    assert sources[-1].label == label
    assert sources[-1].shelf == ('shelf_B3' if 'shelf' in arguments else None)


def test_detail_of_a_task_is_told_and_no_run_takes_less_than_no_time(find, settings):
    run_sql(
        settings,
        update(Task).where(Task.id == 1).values(detail='The robot stopped'),
        # The clock of the robot was set back meanwhile
        update(Run).where(Run.id == PATROL).values(ended_at=at(30, 8)),
    )
    found, _ = find('get_run')
    assert (found['detail'], found['took']) == ('The robot stopped', '0 s')


def test_all_runs_are_counted_even_if_few_are_listed(find):
    found, sources = find('list_runs', limit=1)
    assert (found['found'], len(found['newest_first']), len(sources)) == (4, 1, 2)


def test_nothing_after_the_question_is_found(find):
    found, _ = find('list_runs', now=at(29, 12))
    assert [run['kind'] for run in found['newest_first']] == ['move_box', 'inspect']
    # Also not on the day of the question
    found, _ = find('list_runs', now=at(30, 8), day='2026-03-30')
    assert [run['kind'] for run in found['newest_first']] == ['drive']
    found, _ = find('get_run', now=at(29, 12))
    assert found['kind'] == 'move_box'


# Answers would else be about the wrong run
def test_sources_keep_their_numbers_and_their_runs(client, settings):
    add_records(settings)

    async def run():
        engine = make_engine(settings)
        records = Records(make_sessions(engine), Hub(), WAREHOUSE, NOW)
        calls = [
            ('list_inspections', '{"shelf": "B3"}'),
            ('list_inspections', '{"shelf": "A1"}'),
            ('list_inspections', '{"shelf": "B3", "limit": 1}'),
            ('compare_shelves', '{"period": "today"}'),
            ('compare_shelves', '{}'),
            ('list_events', '{}'),
            ('get_robots', '{}'),
            ('list_events', '{"period": "today"}'),
        ]
        try:
            found = [
                await look_up(tool, read_arguments(tool, written), records)
                for tool, written in calls
            ]
        finally:
            await engine.dispose()
        return found, records.sources

    found, sources = asyncio.run(run())
    history, other, again, today, ever, events, robots, events_today = found
    # One of the sources of each result is for its counts
    assert [found['source'] for found in (history, other, again)] == ['[4]', '[6]', '[4]']
    # The inspections of both patrols have the same number in their run
    assert [row['source'] for row in history['newest_first']] == ['[1]', '[2]', '[3]']
    assert [source.run_id for source in sources[:4]] == [PATROL, PATROL, OLD_PATROL, None]
    assert [row['source'] for row in other['newest_first']] == ['[5]']
    assert again['newest_first'] == history['newest_first'][:1]
    # The same shelf over other times is another source
    assert today['most_failures_first'][0]['source'] == '[7]'
    assert ever['most_failures_first'][0]['source'] == '[11]'
    parts = [*events['newest_first'], *robots['robots'], events, events_today, today, ever]
    assert len({part['source'] for part in parts}) == len(parts)


@pytest.mark.parametrize(
    'arguments, start, end',
    [
        ({'period': 'today'}, at(30, 0), None),
        # 23 hours long
        ({'period': 'yesterday'}, at(29, 0), at(30, 0)),
        ({'period': 'last_24_hours'}, at(29, 10), None),
        # 10:00 in summer is 9:00 in winter
        ({'period': 'last_7_days'}, at(23, 9), None),
        ({'period': 'last_30_days'}, at(28, 9, month=2), None),
        ({'period': 'all_time'}, None, None),
        ({'day': '2026-03-29'}, at(29, 0), at(30, 0)),
    ],
)
def test_periods_follow_the_calendar(arguments, start, end):
    limits = find_limits(read_arguments('list_runs', json.dumps(arguments)), NOW)
    in_utc = [limit and limit.astimezone(dt.UTC) for limit in limits]
    assert in_utc == [limit and limit.astimezone(dt.UTC) for limit in (start, end)]


# The first one begins before the calendar does in a zone ahead of UTC
@pytest.mark.parametrize('day, hours', [('9999-12-31', 0), ('0001-01-01', 9)])
def test_first_and_last_day_of_the_calendar_are_refused(day, hours):
    arguments = read_arguments('list_runs', json.dumps({'day': day}))
    now = NOW.astimezone(dt.timezone(dt.timedelta(hours=hours)))
    with pytest.raises(LookupProblem, match=day):
        find_limits(arguments, now)


@pytest.mark.parametrize('run', ['latest', '1aaaaaaa', '1AAAAAAA', str(PATROL)])
def test_one_run_is_described_with_what_went_wrong(find, run):
    found, sources = find('get_run', run=run)
    assert (found['run'], found['driven_m']) == ('1aaaaaaa', 10.2)
    assert found['shelves_inspected'] == ['shelf_A1', 'shelf_A2', 'shelf_B3']
    failed = found['failed_inspections']
    assert [row['result'] for row in failed] == ['missing', 'blurry', 'wrong marker']
    assert failed[1] == {
        'source': '[3]',
        'run': '1aaaaaaa',
        'time': 'Mon 30 Mar 2026 09:03',
        'shelf': 'shelf_B3',
        'marker': 14,
        'result': 'blurry',
        'focus_score': 901,
        'marker_error_cm': 3.4,
        'side': 'wall',
        'robot_off_by_cm': 30,
        'robot_turned_off_by_degrees': 10,
        'robot_in_place': False,
    }
    assert 'focus_score' not in failed[0]
    assert failed[2]['saw_marker_instead'] == 2
    assert [event['code'] for event in found['warnings_and_errors']] == ['MARKER_BLURRY']
    assert found['warnings_and_errors_by_code'] == {'MARKER_BLURRY': 1}
    assert found['blurry_below_focus_score'] == 1700
    assert 'deliveries' not in found
    source = sources[2]
    assert (source.run_id, source.shelf) == (PATROL, 'shelf_B3')
    assert source.label == 'shelf B3, marker 14, Mon 30 Mar 2026 09:03: blurry'


def test_latest_run_of_a_kind_is_found(find):
    found, _ = find('get_run', kind='move_box')
    assert found['run'] == str(MOVE)[:8]
    assert [row['outcome'] for row in found['deliveries']] == ['pick_failed']
    assert found['deliveries_by_outcome'] == {'pick_failed': 1}
    assert 'shelves_inspected' not in found


def test_deliveries_of_a_run_are_told_in_their_order_and_listed_newest_first(find, settings):
    second = {
        'run_id': MOVE,
        'seq': 2,
        'stamp': at(29, 2, 40),
        'colour': 'green',
        'source': 'shelf_A1',
        'destination': 'loading_bay',
        'outcome': 'delivered',
        'message': '',
        'pick_attempts': 1,
        'duration_s': 60.0,
    }
    run_sql(settings, insert(Delivery).values([second, second | {'seq': 3, 'colour': 'blue'}]))
    found, _ = find('get_run', kind='move_box')
    assert [row['box'] for row in found['deliveries']] == ['red', 'green', 'blue']
    # Each is a source of its own
    assert len({row['source'] for row in found['deliveries']}) == 3
    found, _ = find('list_deliveries')
    assert [row['box'] for row in found['newest_first']] == ['green', 'blue', 'red']
    # Most first
    assert list(found['by_outcome'].items()) == [('delivered', 2), ('pick_failed', 1)]


@pytest.mark.parametrize(
    'x, turned, is_in_place', [(0.2, 0, True), (0.3, 0, False), (0, 15, True), (0, 25, False)]
)
def test_robot_is_in_place_within_what_its_navigation_allows(
    find, settings, x, turned, is_in_place
):
    yaw = 1.5708 + math.radians(turned)
    run_sql(settings, update(Pose).where(Pose.seq == 2).values(x=7.2 + x, yaw=yaw))
    found, _ = find('list_inspections', result='blurry', period='today')
    (row,) = found['newest_first']
    assert (row['robot_off_by_cm'], row['robot_turned_off_by_degrees']) == (100 * x, turned)
    assert row['robot_in_place'] is is_in_place


# More warnings than a result lists, each with a code of its own
def test_events_that_are_not_listed_are_counted(find, settings):
    event = {
        'run_id': PATROL,
        'stamp': at(30, 9, 4),
        'level': 'warn',
        'source': 'a',
        'message': '',
    }
    run_sql(
        settings,
        insert(Event).values([event | {'seq': i, 'code': f'C{i}'} for i in range(10, 32)]),
    )
    for found, counts in (
        (find('get_run')[0], 'warnings_and_errors_by_code'),
        (find('list_events', limit=20, level='warn')[0], 'by_code'),
    ):
        assert len(found.get('warnings_and_errors') or found['newest_first']) == 20
        # Of 23, one is from the test data
        assert len(found[counts]) == 21 and found[counts]['others'] == 3


# A turn from just below 180 degrees to just above is a small one
def test_turn_is_measured_the_short_way(find, settings):
    turned = dt.timedelta(seconds=1)
    pose = {'run_id': PATROL, 'x': 2.45, 'y': 2.301, 'linear': 0.0, 'angular': 0.0}
    run_sql(
        settings,
        insert(Pose).values(pose | {'seq': 9, 'stamp': at(30, 9, 4) + turned, 'yaw': 4.7124}),
        # Another run was somewhere else at the time
        insert(Pose).values(
            pose | {'seq': 10, 'run_id': DRIVE, 'stamp': at(30, 9, 4) + turned, 'yaw': 0.0}
        ),
        insert(Inspection).values(
            run_id=PATROL,
            seq=9,
            stamp=at(30, 9, 4) + 2 * turned,
            shelf='shelf_A1',
            expected_marker=8,
            observed_marker=None,
            status='missing',
            focus_score=0.0,
            marker_error_m=None,
            dwell_s=0.4,
        ),
    )
    found, _ = find('list_inspections', shelf='A1', result='missing')
    (row,) = found['newest_first']
    assert (row['robot_off_by_cm'], row['robot_turned_off_by_degrees']) == (5, 0)
    assert row['robot_in_place'] is True


@pytest.mark.parametrize('run', ['1aaaaaab', '1aaa', '%aaaaaaaa', '________'])
def test_unknown_run_is_a_problem(find, run):
    with pytest.raises(LookupProblem, match='run'):
        find('get_run', run=run)


@pytest.mark.parametrize('shelf', ['B3', 'shelf_B3', 'shelf b3', 'Shelf-B3'])
def test_history_of_a_shelf_is_found_by_any_of_its_names(find, shelf):
    found, _ = find('list_inspections', shelf=shelf)
    assert (found['shelf'], found['inspections']) == ('shelf_B3', 3)
    assert found['by_result'] == {'blurry': 2, 'missing': 1}
    assert [row['marker'] for row in found['newest_first']] == [6, 14, 14]
    # No position is known from the old run
    assert 'robot_off_by_cm' not in found['newest_first'][2]


def test_inspections_of_all_shelves_are_found(find):
    found, sources = find('list_inspections', period='today', result='failed')
    assert (found['shelf'], found['inspections']) == ('all', 4)
    assert [(row['shelf'], row['marker']) for row in found['newest_first']] == [
        ('shelf_B3', 6),
        ('shelf_B3', 14),
        ('shelf_A2', 1),
    ]
    assert (sources[-1].label, sources[-1].shelf) == ('Inspections, today: 4', None)


# In the words of the dashboard, which the model repeats
def test_results_are_named_in_words(find, settings):
    changes = update(Inspection).where(Inspection.run_id == OLD_PATROL).values(status='nav_failed')
    run_sql(settings, changes)
    found, sources = find('list_inspections', shelf='B3', result='nav_failed')
    assert found['by_result'] == {'blurry': 1, 'missing': 1, 'not reached': 1}
    assert [row['result'] for row in found['newest_first']] == ['not reached']
    assert sources[0].label.endswith('not reached')
    found, _ = find('compare_shelves')
    assert found['most_failures_first'][0]['failures'] == '3 (1 blurry, 1 missing, 1 not reached)'


@pytest.mark.parametrize(
    'shelf, result, listed',
    [('B3', 'missing', 1), ('B3', 'ok', 0), ('A1', 'failed', 0), ('A2', 'failed', 1)],
)
def test_results_of_a_shelf_can_be_chosen(find, shelf, result, listed):
    found, _ = find('list_inspections', shelf=shelf, result=result)
    assert len(found['newest_first']) == listed
    # What was not chosen is counted all the same
    assert found['inspections'] == (3 if shelf == 'B3' else 1)


def test_unknown_shelf_is_a_problem_that_names_the_known_ones(find):
    with pytest.raises(LookupProblem, match="'C7', only shelf_A1, .*shelf_B4"):
        find('list_inspections', shelf='C7')


def test_shelves_are_compared_worst_first(find):
    found, sources = find('compare_shelves')
    assert found['most_failures_first'][0] == {
        'source': '[1]',
        'shelf': 'shelf_B3',
        'inspections': 3,
        'failures': '3 (2 blurry, 1 missing)',
        # Without the marker that was never seen
        'mean_focus_score': 1000,
        'mean_marker_error_cm': 4.2,
    }
    assert [row['shelf'] for row in found['most_failures_first']] == [
        'shelf_B3',
        'shelf_A2',
        'shelf_A1',
    ]
    assert sources[-1].label == 'Inspections, all time: 5'
    assert found['source'] == f'[{len(sources)}]'
    assert found['not_inspected'] == ['shelf_A3', 'shelf_A4', 'shelf_B1', 'shelf_B2', 'shelf_B4']
    assert sources[0].label == 'shelf B3, all time: 3 of 3 inspections failed'
    today, _ = find('compare_shelves', period='today')
    assert [row['failures'] for row in today['most_failures_first']] == [
        '2 (1 blurry, 1 missing)',
        '1 wrong marker',
        '0',
    ]


@pytest.mark.parametrize(
    'outcome, listed',
    [('any', 1), ('not_delivered', 1), ('pick_failed', 1), ('delivered', 0), ('returned', 0)],
)
def test_deliveries_can_be_chosen(find, outcome, listed):
    found, _ = find('list_deliveries', outcome=outcome)
    assert (found['deliveries'], found['by_outcome']) == (1, {'pick_failed': 1})
    assert len(found['newest_first']) == listed


def test_delivery_is_described(find):
    found, sources = find('list_deliveries')
    assert found['newest_first'] == [
        {
            'source': '[1]',
            'run': str(MOVE)[:8],
            'time': 'Sun 29 Mar 2026 02:30',
            'box': 'red',
            'from': None,
            'to': 'loading_bay',
            'outcome': 'pick_failed',
            'message': 'lost the red box',
            'grasps': 3,
            'took': '1 min 2 s',
        }
    ]
    assert sources[0].label == 'red box to loading bay, Sun 29 Mar 2026 02:30: pick failed'


@pytest.mark.parametrize(
    'level, codes',
    [
        ('problems', ['MARKER_BLURRY', 'PICK_FAILED']),
        ('warn', ['MARKER_BLURRY']),
        ('error', ['PICK_FAILED']),
        ('info', ['MISSION_FINISHED']),
    ],
)
def test_events_can_be_chosen(find, level, codes):
    found, _ = find('list_events', level=level)
    assert [event['code'] for event in found['newest_first']] == codes
    assert (found['found'], found['by_code']) == (len(codes), dict.fromkeys(codes, 1))


# The patrol of today got stuck and used a recovery, the delivery of yesterday came too close
@pytest.fixture
def incidents(find, settings):
    rows = [
        (PATROL, 1, at(30, 9, 1), 75, 'stuck', 'shelf_A1'),
        (PATROL, 2, at(30, 9, 2), 9, 'recovery', None),
        (MOVE, 1, at(29, 2, 30), 0, 'too_close', 'shelf_A1'),
    ]
    run_sql(
        settings,
        insert(Recording).values(
            [
                {'run_id': run, 'started_at': start, 'length_s': 300.0, 'is_cut_off': False}
                for run, start in ((PATROL, at(30, 9)), (MOVE, at(29, 0, 30)))
            ]
        ),
        insert(Incident).values(
            [
                {
                    **{'run_id': run, 'number': number, 'kind': kind, 'shelf': shelf},
                    **{'started_at': start, 'ended_at': start + dt.timedelta(seconds=took)},
                    **{'x': None, 'y': None, 'detail': f'It was {kind}'},
                }
                for run, number, start, took, kind, shelf in rows
            ]
        ),
    )


def test_incidents_are_listed_with_their_moment(find, incidents):
    found, sources = find('list_incidents', period='today')
    assert found == {
        'source': '[1]',
        'recorded_runs': 1,
        'runs_not_recorded': '1, whether they had incidents is not known',
        'incidents': 2,
        'by_kind': {'recovery': 1, 'stuck': 1},
        'oldest_first': [
            {
                **{'source': '[2]', 'run': '1aaaaaaa', 'time': 'Mon 30 Mar 2026 09:01'},
                **{'took': '1 min 15 s', 'kind': 'stuck', 'near_shelf': 'shelf_A1'},
                'what_happened': 'It was stuck',
            },
            {
                **{'source': '[3]', 'run': '1aaaaaaa', 'time': 'Mon 30 Mar 2026 09:02'},
                **{'took': '9 s', 'kind': 'recovery', 'near_shelf': None},
                'what_happened': 'It was recovery',
            },
        ],
    }
    assert [source.at for source in sources] == [None, at(30, 9, 1), at(30, 9, 2)]
    assert (sources[1].run_id, sources[1].shelf) == (PATROL, 'shelf_A1')
    assert sources[1].label == 'stuck, Mon 30 Mar 2026 09:01'


@pytest.mark.parametrize(
    'arguments, kinds, count, label',
    [
        ({}, ['too close', 'stuck', 'recovery'], 3, 'Incidents, all time: 3'),
        # All are counted, whichever are listed
        ({'kind': 'stuck'}, ['stuck'], 3, 'Incidents, all time: 3'),
        ({'shelf': 'a1'}, ['too close', 'stuck'], 2, 'Incidents near shelf A1, all time: 2'),
        ({'day': '2026-03-29'}, ['too close'], 1, 'Incidents, 2026-03-29: 1'),
        # The newest are kept if there are too many
        ({'limit': 1}, ['recovery'], 3, 'Incidents, all time: 3'),
    ],
)
def test_incidents_can_be_chosen(find, incidents, arguments, kinds, count, label):
    found, sources = find('list_incidents', **arguments)
    assert [incident['kind'] for incident in found['oldest_first']] == kinds
    assert (found['incidents'], sources[0].label) == (count, label)


def test_a_recorded_run_is_told_with_its_incidents(find, incidents):
    found, _ = find('get_run', kind='inspect')
    assert [one['kind'] for one in found['incidents_in_recording']] == ['stuck', 'recovery']
    assert found['incidents_by_kind'] == {'recovery': 1, 'stuck': 1}
    assert 'recording' not in found
    unknown, _ = find('get_run', run=str(OLD_PATROL))
    assert unknown['incidents_in_recording'] == 'not known, since this run was not recorded'
    assert 'incidents_by_kind' not in unknown


def test_a_run_says_if_there_is_more_than_it_lists(find, settings, incidents):
    rows = [
        {
            **{'run_id': PATROL, 'number': number, 'kind': 'recovery', 'shelf': None},
            **{'started_at': at(30, 9, 3), 'ended_at': at(30, 9, 3)},
            **{'x': None, 'y': None, 'detail': ''},
        }
        for number in range(3, 28)
    ]
    run_sql(settings, insert(Incident).values(rows), update(Recording).values(length_s=1.0))
    found, _ = find('get_run', kind='inspect')
    assert len(found['incidents_in_recording']) == lookups.MOST_ROWS
    assert found['incidents_by_kind'] == {'recovery': 26, 'stuck': 1}
    assert found['recording'].startswith('ends before the run did')


# The patrol of the 30th is given a recording that began before midnight
def test_a_recording_counts_on_each_day_that_it_was_on(find, settings, incidents):
    start = dt.datetime(2026, 3, 29, 23, 58, tzinfo=at(30, 9).tzinfo)
    run_sql(
        settings,
        update(Recording).where(Recording.run_id == PATROL).values(started_at=start),
        update(Incident).where(Incident.run_id == PATROL).values(started_at=start),
    )
    counts = {
        day: find('list_incidents', day=f'2026-03-{day}')[0]['recorded_runs']
        for day in (28, 29, 30, 31)
    }
    assert counts == {28: 0, 29: 2, 30: 1, 31: 0}


def test_incidents_tell_how_many_runs_were_not_recorded(find):
    found, _ = find('list_incidents')
    count = find('list_runs')[0]['found']
    assert (found['recorded_runs'], found['incidents']) == (0, 0)
    assert found['runs_not_recorded'].startswith(f'{count}, ')


def test_nothing_is_left_open_if_every_run_was_recorded(find, settings):
    recorded = select(Run.id, Run.started_at, literal(1.0), false())
    columns = ['run_id', 'started_at', 'length_s', 'is_cut_off']
    run_sql(settings, insert(Recording).from_select(columns, recorded))
    found, _ = find('list_incidents')
    assert (found['recorded_runs'] > 0, found['runs_not_recorded']) == (True, 0)


def test_the_assistant_knows_every_kind_of_incident():
    schema = lookups.ListIncidents.model_json_schema()['properties']['kind']
    assert schema['enum'] == ['any', *(kind.value for kind in IncidentKind)]


def test_robots_are_described_with_their_open_tasks(find, settings):
    run_sql(settings, update(Robot).where(Robot.id == 1).values(last_seen_at=at(30, 9, 59)))
    hub = Hub()
    hub.add_robot(2, RobotConnection(None))
    found, _ = find('get_robots', hub=hub)
    assert [(robot['robot'], robot['online']) for robot in found['robots']] == [
        ('robot_1', False),
        ('robot_2', True),
    ]
    assert [robot['last_seen'] for robot in found['robots']] == ['Mon 30 Mar 2026 09:59', None]
    assert [robot['open_tasks_count'] for robot in found['robots']] == [0, 1]
    assert [robot['open_tasks'] for robot in found['robots']] == [
        [],
        [{'kind': 'drive', 'status': 'pending', 'x': 1.0}],
    ]


@pytest.mark.parametrize('tool', lookups.TOOLS)
def test_nothing_is_found_in_an_empty_database(client, settings, tool):
    async def run():
        engine = make_engine(settings)
        records = Records(make_sessions(engine), Hub(), WAREHOUSE, NOW)
        try:
            return await look_up(tool, read_arguments(tool, '{}'), records)
        finally:
            await engine.dispose()

    if tool == 'get_run':
        with pytest.raises(LookupProblem, match='no such run'):
            asyncio.run(run())
    else:
        json.dumps(asyncio.run(run()))


# A tool that would change something, added by mistake or not
def test_database_refuses_changes_and_slow_queries(find, monkeypatch):
    def use(query):
        async def run(session, records, arguments):
            await session.execute(query)

        tool = lookups.Tool('', lookups.GetRobots, run)
        monkeypatch.setitem(lookups.TOOLS, 'get_robots', tool)

    use(insert(Robot).values(name='new', key_hash='new'))
    with pytest.raises(DBAPIError, match='read-only transaction'):
        find('get_robots')
    monkeypatch.setattr(lookups, 'QUERY_TIMEOUT_MS', 50)
    use(text('SELECT pg_sleep(20)'))
    with pytest.raises(DBAPIError, match='statement timeout'):
        find('get_robots')


@pytest.mark.parametrize(
    'tool, written, problem',
    [
        ('drop_table', '{}', "no lookup 'drop_table', only list_runs"),
        ('list_runs', '{"kind": "patrol"}', 'kind: .*inspect'),
        ('list_runs', '{"limit": 21}', 'limit: .*20'),
        ('list_runs', '{"limit": 0}', 'limit: .*1'),
        ('list_runs', '{"colour": "red"}', 'colour'),
        ('list_runs', '{"col\\u0000our": "red"}', 'colour'),
        ('list_inspections', '{"shelf": ""}', 'shelf: '),
        ('list_runs', '{"kind": ', 'JSON object'),
        ('list_runs', '', 'JSON object'),
        ('list_runs', '[]', 'list_runs: '),
        ('get_run', '{"run": "1aaaaaaa\\u0000"}', 'run: .*NUL'),
        ('list_inspections', '{"shelf": "B3\\u0000"}', 'shelf: .*NUL'),
        ('list_runs', '[' * 100_000, 'JSON object'),
    ],
)
def test_wrong_calls_are_explained_to_the_model(tool, written, problem):
    with pytest.raises(LookupProblem, match=problem):
        read_arguments(tool, written)


def test_null_means_left_out():
    arguments = read_arguments('list_runs', '{"kind": null, "day": null, "limit": "5"}')
    assert (arguments.kind, arguments.day, arguments.limit) == ('any', None, 5)


def test_tools_are_described_for_the_model():
    described = {tool['function']['name']: tool['function'] for tool in lookups.describe_tools()}
    assert described.keys() == lookups.TOOLS.keys()
    choices = described['list_inspections']['parameters']
    assert 'required' not in choices
    assert choices['properties']['result']['enum'][0] == 'any'
    # Small models do not follow references
    assert '$ref' not in json.dumps(described) and '"title"' not in json.dumps(described)


# Reads the times of the test data in another time zone
def test_times_are_told_in_the_zone_of_the_question(find):
    now = NOW.astimezone(dt.timezone(dt.timedelta(hours=-5)))
    found, _ = find('list_runs', now=now, kind='inspect', limit=1)
    assert found['newest_first'][0]['started'] == 'Mon 30 Mar 2026 03:00'
