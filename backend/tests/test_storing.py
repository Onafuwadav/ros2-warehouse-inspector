# Recordings -> the database with import_recording.py, and back from there through the API

import datetime as dt
import json
import sys
import uuid

import numpy as np
import pytest
from conftest import run_sql
from records import PATROL, add_records
from sqlalchemy import insert, text, update
from tape import ABORTED, RUNNING, START_NS, SUCCEEDED, Tape

import import_recording
from app.models import Incident, Pose, Recording, Run
from app.recordings import Picture, Signal
from app.storing import MOST_POINTS, choose, find_shelf, thin
from app.warehouse import load_warehouse

START = dt.datetime.fromtimestamp(START_NS / 1e9, dt.UTC)
JPEG = b'\xff\xd8 a picture'
NAME = json.dumps({'run_id': str(PATROL), 'kind': 'inspect'})


@pytest.fixture
def runs(client, settings):
    add_records(settings)
    # Near marker 14 at B3 from 20 s after the start on
    run_sql(
        settings,
        insert(Pose).values(
            [
                {
                    **{
                        'run_id': PATROL,
                        'seq': 100 + i,
                        'yaw': 0.0,
                        'linear': 0.0,
                        'angular': 0.0,
                    },
                    **{'stamp': START + dt.timedelta(seconds=stamp), 'x': x, 'y': y},
                }
                for i, (stamp, x, y) in enumerate([(20.0, 7.2, -2.0), (33.0, 0.0, 0.0)])
            ]
        ),
    )


@pytest.fixture
def run_import(settings, monkeypatch):
    monkeypatch.setenv('DATABASE_URL', settings.database_url.get_secret_value())
    monkeypatch.setenv('JWT_SECRET', settings.jwt_secret.get_secret_value())

    def run(*paths):
        monkeypatch.setattr(sys, 'argv', ['import_recording.py', *map(str, paths)])
        import_recording.main()

    return run


# A patrol in which Nav2 gave up on two drives, the second one 50 s after the start
def make_tape(path, run_id=PATROL, **options):
    path.mkdir()
    tape = Tape(path / 'run_0.mcap', **options)
    tape.add_run(run_id, 'inspect')
    first, second = uuid.uuid4(), uuid.uuid4()
    tape.add_status('navigate_to_pose', 10.0, (first, RUNNING))
    tape.add_status('navigate_to_pose', 25.0, (first, ABORTED))
    tape.add_status('navigate_to_pose', 26.0, (second, RUNNING))
    tape.add_picture('wrist', 30.0, JPEG)
    for i in range(6):
        tape.add_picture('front', 30.0 + i / 2, JPEG + bytes([i]))
    tape.add_status('navigate_to_pose', 50.0, (second, ABORTED))
    tape.add_number('/recorder/cpu_percent', 60.0, 40.0)
    return tape


def test_a_recording_can_be_looked_at(client, runs, run_import, tmp_path, capsys):
    make_tape(tmp_path / 'a').close()
    run_import(tmp_path / 'a')
    said = capsys.readouterr().out
    assert said.splitlines() == [
        'a: 60 s, 2 incidents',
        '  25 s: Nav2 gave up on a drive',
        '  50 s: Nav2 gave up on a drive',
    ]
    found = client.get(f'/runs/{PATROL}/recording').json()
    assert dt.datetime.fromisoformat(found.pop('started_at')) == START
    assert found == {
        'length_s': 60.0,
        'is_cut_off': False,
        'signals': {'load': {'stamps': [60.0], 'values': [40.0]}},
        # One a second
        'pictures': {'front': [30.0, 31.0, 32.0], 'wrist': [30.0]},
    }
    picture = client.get(f'/runs/{PATROL}/recording/front/1')
    assert picture.headers['content-type'] == 'image/jpeg'
    assert picture.content == JPEG + b'\x02'
    first, second = client.get(f'/runs/{PATROL}/incidents').json()
    assert dt.datetime.fromisoformat(first.pop('started_at')) == START + dt.timedelta(seconds=25)
    assert dt.datetime.fromisoformat(first.pop('ended_at')) == START + dt.timedelta(seconds=25)
    assert first == {
        'run_id': str(PATROL),
        'number': 1,
        'kind': 'gave_up',
        **{'x': 7.2, 'y': -2.0, 'shelf': 'shelf_B3'},
        'detail': 'Nav2 gave up on a drive',
    }
    # The last position is too old to say where it was
    assert (second['number'], second['x'], second['shelf']) == (2, None, None)


def test_importing_again_replaces_the_recording(client, runs, run_import, tmp_path, capsys):
    make_tape(tmp_path / 'a').close()
    tape = Tape(tmp_path / 'b.mcap')
    tape.add_run(PATROL, 'inspect')
    tape.add_number('/recorder/room_m', 5.0, 0.5)
    # A signal without a single number that can be shown
    tape.add_number('/recorder/cpu_percent', 5.0, float('inf'))
    run_import(tmp_path / 'a', tape.close())
    assert 'b.mcap: 5 s, 0 incidents' in capsys.readouterr().out
    found = client.get(f'/runs/{PATROL}/recording').json()
    assert list(found['signals']) == ['room'] and found['pictures'] == {}
    assert client.get(f'/runs/{PATROL}/incidents').json() == []


# The recorder was started again in the middle of the run
@pytest.mark.parametrize('order', ['ab', 'ba'])
def test_the_longer_part_of_a_run_is_kept(client, runs, run_import, tmp_path, capsys, order):
    make_tape(tmp_path / 'a').close()
    tape = Tape(tmp_path / 'b')
    tape.add('/recorder/run', 'std_msgs/msg/String', 70.0, {'data': NAME})
    tape.add_number('/recorder/room_m', 75.0, 0.5)
    tape.close()
    paths = [tmp_path / name for name in order]
    if order == 'ab':
        with pytest.raises(SystemExit):
            run_import(*paths)
        assert f'there is a longer recording of run {PATROL}' in capsys.readouterr().out
    else:
        run_import(*paths)
    assert client.get(f'/runs/{PATROL}/recording').json()['length_s'] == 60.0


def test_a_failed_import_keeps_what_was_stored(client, runs, run_import, tmp_path):
    path = make_tape(tmp_path / 'a').close()
    run_import(path)
    path.write_bytes(b'damaged')
    with pytest.raises(SystemExit):
        run_import(path)
    assert client.get(f'/runs/{PATROL}/recording').json()['length_s'] == 60.0
    assert len(client.get(f'/runs/{PATROL}/incidents').json()) == 2


def test_the_others_are_imported_if_one_fails(client, runs, run_import, tmp_path, capsys):
    unknown = uuid.uuid4()
    make_tape(tmp_path / 'unknown', unknown).close()
    (tmp_path / 'empty').mkdir()
    damaged = make_tape(tmp_path / 'damaged')
    damaged.add('/cmd_vel', 'std_msgs/msg/Float32', 61.0, {'data': 1.0})
    damaged.close()
    make_tape(tmp_path / 'good').close()
    with pytest.raises(SystemExit) as end:
        names = ('unknown', 'empty', 'damaged', 'none', 'good')
        run_import(*(tmp_path / name for name in names))
    assert end.value.code == 1
    said = capsys.readouterr().out
    assert f'unknown was not imported: the backend knows no run {unknown}' in said
    assert 'empty was not imported: empty has 0 files' in said
    assert 'damaged was not imported: run_0.mcap is no recording that can be read' in said
    assert 'none was not imported: No such file or directory' in said
    assert str(tmp_path) not in said
    assert client.get(f'/runs/{PATROL}/recording').status_code == 200


def test_a_recording_that_was_cut_off_says_so(
    client, runs, settings, run_import, tmp_path, capsys
):
    path = make_tape(tmp_path / 'a', chunk_size=300).close()
    path.write_bytes(path.read_bytes()[:-2000])
    run_import(path)
    assert 'it ends in the middle' in capsys.readouterr().out
    # The robot never told the end of its run
    run_sql(settings, update(Run).where(Run.id == PATROL).values(ended_at=None))
    assert client.get(f'/runs/{PATROL}/recording').json()['is_cut_off']


# The recording of a full disk ends properly, but too early. One that ends later has the whole run
@pytest.mark.parametrize(
    'ended_after_s, is_cut_off, expected',
    [(120, False, True), (57, True, False), (60.5, False, False), (None, True, True)],
)
def test_a_recording_is_held_against_its_run(
    client, runs, settings, run_import, tmp_path, ended_after_s, is_cut_off, expected
):
    make_tape(tmp_path / 'a').close()
    run_import(tmp_path / 'a')
    ended_at = None if ended_after_s is None else START + dt.timedelta(seconds=ended_after_s)
    run_sql(
        settings,
        update(Run).where(Run.id == PATROL).values(ended_at=ended_at),
        update(Recording).values(is_cut_off=is_cut_off),
    )
    assert client.get(f'/runs/{PATROL}/recording').json()['is_cut_off'] is expected


@pytest.mark.parametrize('path', ['recording', 'recording/front/0'])
def test_a_run_without_a_recording_says_so(client, runs, path):
    assert client.get(f'/runs/{PATROL}/{path}').status_code == 404
    assert client.get(f'/runs/{uuid.uuid4()}/{path}').status_code == 404


def add_incidents(settings):
    other = uuid.UUID(int=9)
    run_sql(
        settings,
        insert(Run).values(
            id=other, robot_id=2, kind='inspect', status='succeeded', started_at=START
        ),
        insert(Recording).values(
            [
                {'run_id': run, 'started_at': START, 'length_s': 9.0, 'is_cut_off': False}
                for run in (PATROL, other)
            ]
        ),
        insert(Incident).values(
            [
                {
                    **{'run_id': run, 'number': number, 'kind': kind, 'shelf': shelf},
                    **{'x': None, 'y': None, 'detail': ''},
                    'started_at': START + dt.timedelta(minutes=minute),
                    'ended_at': START + dt.timedelta(minutes=minute),
                }
                for run, number, minute, kind, shelf in [
                    (PATROL, 1, 0, 'stuck', 'shelf_A1'),
                    (PATROL, 2, 1, 'recovery', 'shelf_A1'),
                    (PATROL, 3, 2, 'stuck', 'shelf_B2'),
                    (other, 1, 3, 'stuck', None),
                ]
            ]
        ),
    )


@pytest.mark.parametrize(
    'query, minutes',
    [
        ({}, [3, 2, 1, 0]),
        ({'kind': 'stuck'}, [3, 2, 0]),
        ({'shelf': 'shelf_A1'}, [1, 0]),
        ({'shelf': 'shelf_A1', 'kind': 'stuck'}, [0]),
        ({'robot_id': 2}, [3]),
        ({'since': (START + dt.timedelta(minutes=1)).isoformat()}, [3, 2, 1]),
        ({'until': (START + dt.timedelta(minutes=1)).isoformat()}, [0]),
        ({'limit': 2, 'offset': 1}, [2, 1]),
    ],
)
def test_incidents_can_be_searched(client, settings, runs, query, minutes):
    add_incidents(settings)
    found = client.get('/incidents', params=query).json()
    started = [dt.datetime.fromisoformat(one['started_at']) - START for one in found]
    assert started == [dt.timedelta(minutes=minute) for minute in minutes]


@pytest.mark.parametrize(
    'query', [{'kind': 'other'}, {'since': '2026-12-24T10:00'}, {'shelf': 'a\0'}, {'limit': 0}]
)
def test_wrong_searches_are_refused(client, query):
    assert client.get('/incidents', params=query).status_code == 422


def test_a_run_takes_its_recording_with_it(client, settings, runs):
    add_incidents(settings)
    run_sql(settings, text(f"DELETE FROM runs WHERE id = '{PATROL}'"))
    assert len(client.get('/incidents').json()) == 1


def test_long_signals_keep_their_highest_and_lowest_points():
    stamps = np.arange(50_000) / 10
    values = np.sin(stamps / 100)
    values[12_345], values[30_001] = 9.0, -9.0
    short = thin(Signal(stamps, values))
    assert MOST_POINTS / 2 < len(short.stamps) <= MOST_POINTS
    assert (np.diff(short.stamps) > 0).all()
    found = dict(zip(short.stamps, short.values, strict=True))
    assert found[1234.5] == 9.0 and found[3000.1] == -9.0
    values = values[:MOST_POINTS]
    values[3] = np.inf
    whole = thin(Signal(stamps[:MOST_POINTS], values))
    assert len(whole.stamps) == MOST_POINTS - 1 and whole.stamps[3] == 0.4


def test_pictures_that_come_a_little_early_are_kept():
    stamps = [0.0, 0.5, 0.95, 1.9, 2.0, 5.0]
    chosen = choose([Picture('front', stamp, JPEG) for stamp in stamps])
    assert [picture.stamp_s for picture in chosen['front']] == [0.0, 0.95, 1.9, 5.0]


@pytest.mark.parametrize(
    'x, y, shelf',
    [(2.4, 0.1, 'shelf_A1'), (2.4, -2.3, 'shelf_B1'), (3.4, 2.3, 'shelf_A1'), (-1.0, 0.0, None)],
)
def test_the_shelf_next_to_the_robot_is_found(settings, x, y, shelf):
    assert find_shelf(load_warehouse(settings.bringup_dir), x, y) == shelf


def test_a_robot_that_ended_well_has_no_incident(client, runs, run_import, tmp_path, capsys):
    tape = Tape(tmp_path / 'run.mcap')
    tape.add_run(PATROL, 'inspect')
    drive = uuid.uuid4()
    tape.add_status('navigate_to_pose', 1.0, (drive, RUNNING))
    tape.add_status('navigate_to_pose', 9.0, (drive, SUCCEEDED))
    run_import(tape.close())
    assert '0 incidents' in capsys.readouterr().out
