# Export of recorded runs for the demo of the dashboard, which needs ffmpeg

import base64
import datetime as dt
import json
import pathlib
import subprocess
import sys

import pytest
from records import DRIVE, MOVE, OLD_PATROL, PATROL, add_records
from tape import ABORTED, RUNNING, START_NS, Tape

import export_recordings
import import_recording
import measure_assistant
from app import schemas

RECORDED_AT = dt.datetime.fromtimestamp(START_NS / 1e9, dt.UTC)


def draw(folder, brightness):
    file = folder / f'{brightness}.jpg'
    source = f'color=0x{brightness:02x}{brightness:02x}{brightness:02x}:s=640x480'
    command = ['ffmpeg', '-v', 'error', '-y', '-f', 'lavfi', '-i', source]
    subprocess.run([*command, '-frames:v', '1', str(file)], check=True)
    return file.read_bytes()


# JPEG in base64 -> its width, height and mean brightness
def look_at(tmp_path, jpeg):
    file = tmp_path / 'look.jpg'
    file.write_bytes(base64.b64decode(jpeg))
    show = ['ffprobe', '-v', 'error', '-show_entries', 'stream=width,height', '-of', 'csv=p=0']
    size = subprocess.run([*show, str(file)], check=True, capture_output=True, text=True).stdout
    read = ['ffmpeg', '-v', 'error', '-i', str(file), '-f', 'rawvideo', '-pix_fmt', 'gray', '-']
    pixels = subprocess.run(read, check=True, capture_output=True).stdout
    return *map(int, size.split(',')), sum(pixels) / len(pixels)


# Runs of the test data of which two were recorded, and the folder of the demo
@pytest.fixture
def export(client, settings, monkeypatch, tmp_path):
    add_records(settings)
    monkeypatch.setenv('DATABASE_URL', settings.database_url.get_secret_value())
    monkeypatch.setenv('JWT_SECRET', settings.jwt_secret.get_secret_value())
    monkeypatch.setattr(export_recordings, 'PUBLIC_DIR', tmp_path)
    monkeypatch.setattr(export_recordings, 'RECORDINGS', tmp_path / 'recordings.json')
    for run_id in (PATROL, OLD_PATROL):
        tape = Tape(tmp_path / f'{run_id}.mcap')
        tape.add_run(run_id, 'inspect')
        tape.add_status('navigate_to_pose', 10.0, (run_id, RUNNING))
        for stamp, brightness in ((20.0, 40), (30.0, 120), (40.0, 200)):
            tape.add_picture('front', stamp, draw(tmp_path, brightness))
        tape.add_number('/recorder/cpu_percent', 45.0, 40.12345)
        tape.add_status('navigate_to_pose', 50.0, (run_id, ABORTED))
        monkeypatch.setattr(sys, 'argv', ['import_recording.py', str(tape.close())])
        import_recording.main()

    def run(*runs):
        monkeypatch.setattr(sys, 'argv', ['export_recordings.py', *map(str, runs)])
        export_recordings.main()
        return json.loads((tmp_path / 'recordings.json').read_text())['runs']

    return run


def test_recorded_runs_are_exported_with_their_pictures(export, tmp_path):
    (one,) = export(PATROL)
    assert one['run']['id'] == str(PATROL)
    assert dt.datetime.fromisoformat(one['recording']['started_at']) == RECORDED_AT
    assert one['recording']['signals'] == {'load': {'stamps': [45.0], 'values': [40.123]}}
    assert one['recording']['pictures'] == {'front': [20.0, 30.0, 40.0]}
    assert [incident['kind'] for incident in one['incidents']] == ['gave_up']
    pictures = json.loads((tmp_path / f'{PATROL}.json').read_text())['front']
    seen = [look_at(tmp_path, picture) for picture in pictures]
    assert [size for *size, _ in seen] == [[320, 240]] * 3
    assert [round(light, -1) for *_, light in seen] == [40, 120, 200]


def test_a_recorded_run_can_be_moved_to_another_time(export):
    (one,) = export(f'{PATROL}=2026-12-14T10:00')
    start = dt.datetime(2026, 12, 14, 10, tzinfo=dt.UTC)
    was = dt.datetime.fromisoformat('2026-03-30T08:00+00:00')
    assert dt.datetime.fromisoformat(one['run']['started_at']) == start
    moved = dt.datetime.fromisoformat(one['recording']['started_at'])
    assert moved - start == RECORDED_AT - was
    (incident,) = one['incidents']
    for name in ('started_at', 'ended_at'):
        at = dt.datetime.fromisoformat(incident[name])
        assert at - moved == dt.timedelta(seconds=50)


def test_an_export_replaces_the_one_before(export, tmp_path):
    export(PATROL, OLD_PATROL)
    assert (tmp_path / f'{PATROL}.json').exists()
    assert [one['run']['id'] for one in export(OLD_PATROL)] == [str(OLD_PATROL)]
    assert not (tmp_path / f'{PATROL}.json').exists()
    assert (tmp_path / f'{OLD_PATROL}.json').exists()


def test_a_run_that_was_not_recorded_leaves_the_demo_as_it_was(export, tmp_path):
    before = export(PATROL)
    with pytest.raises(SystemExit, match='that has ended'):
        export(PATROL, DRIVE)
    with pytest.raises(SystemExit, match='has no recording'):
        export(MOVE)
    assert json.loads((tmp_path / 'recordings.json').read_text())['runs'] == before


def test_an_export_that_fails_leaves_the_demo_as_it_was(export, tmp_path, monkeypatch):
    export(PATROL)
    before = {path: path.read_bytes() for path in tmp_path.glob('*.json')}
    write = pathlib.Path.write_text

    def fail(path, text):
        if path.name == 'recordings.tmp':
            raise OSError('no room left')
        return write(path, text)

    monkeypatch.setattr(pathlib.Path, 'write_text', fail)
    with pytest.raises(OSError, match='no room'):
        export(OLD_PATROL)
    assert {path: path.read_bytes() for path in tmp_path.glob('*.json')} == before
    assert not list(tmp_path.glob('*.tmp'))


@pytest.mark.parametrize(
    'runs, why',
    [
        ([PATROL, f'{PATROL}=2026-12-14T10:00'], 'only be named once'),
        ([f'{PATROL}=2026-12-24T18:00'], 'have to end before 2026-12-24 18:00'),
    ],
)
def test_runs_that_the_assistant_cannot_use_are_refused(export, tmp_path, capsys, runs, why):
    with pytest.raises(SystemExit):
        export(*runs)
    assert why in capsys.readouterr().err
    assert not (tmp_path / 'recordings.json').exists()


def test_recordings_of_the_demo_are_up_to_date():
    runs = json.loads(measure_assistant.RECORDINGS.read_text())['runs']
    assert any(one['incidents'] for one in runs)
    for one in runs:
        pairs = [
            (one['run'], schemas.RunSummary),
            (one['recording'], schemas.RecordingOut),
            *((incident, schemas.IncidentOut) for incident in one['incidents']),
        ]
        for data, schema in pairs:
            assert set(schema.model_validate(data).model_dump()) == set(data)
        file = export_recordings.PUBLIC_DIR / f'{one["run"]["id"]}.json'
        pictures = json.loads(file.read_text())
        taken = one['recording']['pictures']
        assert {name: len(stamps) for name, stamps in taken.items()} == {
            name: len(jpegs) for name, jpegs in pictures.items()
        }
