# Export of runs and videos for the demo of the dashboard, which needs ffmpeg

import datetime as dt
import json
import pathlib
import subprocess
import sys
import uuid

import pytest
from test_robot_socket import DELIVERY, EVENT, INSPECTION, OTHER_RUN, POSE, RUN, STAMP, start_run

import export_demo
from app import schemas

START = dt.datetime.fromisoformat(STAMP)
START_MS = round(1000 * START.timestamp())
SIZE = (64, 48)


# folder and colour of each picture by its time after STAMP (ms) -> the folder with these pictures
def draw_pictures(folder, colours):
    folder.mkdir()
    for after, colour in colours.items():
        file = folder / f'{START_MS + after}.jpg'
        source = f'color={colour}:s={SIZE[0]}x{SIZE[1]}'
        command = [
            'ffmpeg',
            '-v',
            'error',
            '-f',
            'lavfi',
            '-i',
            source,
            '-frames:v',
            '1',
            str(file),
        ]
        subprocess.run(command, check=True)
    return folder


# video -> brightness of each of its pictures, as rows of pixels
def read_video(video):
    command = [
        'ffmpeg',
        '-v',
        'error',
        '-i',
        str(video),
        '-f',
        'rawvideo',
        '-pix_fmt',
        'gray',
        '-',
    ]
    data = subprocess.run(command, check=True, capture_output=True).stdout
    rows = [data[i : i + SIZE[0]] for i in range(0, len(data), SIZE[0])]
    return rows


def make_run(seconds):
    end = START + dt.timedelta(seconds=seconds)
    return {'id': RUN, 'started_at': STAMP, 'ended_at': end.isoformat()}


def test_demo_of_the_dashboard_is_up_to_date():
    demo = json.loads((export_demo.PUBLIC_DIR / 'demo.json').read_text())
    pairs = [(demo['warehouse'], schemas.WarehouseOut)]
    for part in demo['runs']:
        pairs.append((part['run'], schemas.RunSummary))
        for name, (_, schema) in export_demo.REPORTS.items():
            pairs += [(row, schema) for row in part[name]]
    for data, schema in pairs:
        assert set(schema.model_validate(data).model_dump()) == set(data)
    assert len(pairs) > 100
    videos = {file.stem for file in export_demo.PUBLIC_DIR.glob('*.mp4')}
    assert videos == {part['run']['id'] for part in demo['runs']}


def test_video_shows_the_last_picture_of_each_moment(tmp_path):
    # The first one is from before the run and the last one from after it
    colours = {-100: 'gray', 0: 'black', 450: 'white', 500: 'black', 1300: 'gray'}
    folder = draw_pictures(tmp_path / 'robot', colours)
    end = START + dt.timedelta(seconds=1.2)
    chosen = export_demo.choose_pictures(folder, START, end)
    # At 0, 0.2, 0.4, 0.6, 0.8, 1 and 1.2 s, so the white one is never the last
    assert [int(file.stem) - START_MS for file in chosen] == [0, 0, 0, 500, 500, 500, 500]


def test_video_puts_the_cameras_that_were_on_below_each_other(tmp_path):
    robot = draw_pictures(tmp_path / 'robot', {0: 'black', 1000: 'white'})
    arm = draw_pictures(tmp_path / 'arm', {100: 'white'})
    off = draw_pictures(tmp_path / 'off', {5000: 'white'})
    video = tmp_path / 'both.mp4'
    export_demo.make_video(make_run(2), [robot, arm, off], video)
    rows = read_video(video)
    # Every 0.2 s from 0 to 2 s, with two pictures of 48 rows
    assert len(rows) == 11 * 2 * SIZE[1]
    first, last = rows[: 2 * SIZE[1]], rows[-2 * SIZE[1] :]
    assert [picture[row][0] > 128 for picture in (first, last) for row in (10, 58)] == [
        False,
        True,
        True,
        True,
    ]


def test_missing_pictures_and_a_failing_ffmpeg_are_told(tmp_path, monkeypatch):
    folder = draw_pictures(tmp_path / 'robot', {5000: 'black'})
    with pytest.raises(SystemExit, match='no pictures of run'):
        export_demo.make_video(make_run(1), [folder], tmp_path / 'none.mp4')
    (folder / f'{START_MS}.jpg').write_text('not a picture')
    with pytest.raises(SystemExit, match='ffmpeg could not'):
        export_demo.make_video(make_run(1), [folder], tmp_path / 'broken.mp4')


def test_problems_are_told_before_anything_is_exported(tmp_path, monkeypatch, capsys):
    options = ['--runs', RUN, '--cameras', str(tmp_path), '--output', str(tmp_path / 'none')]
    monkeypatch.setattr(sys, 'argv', ['export_demo.py', *options])
    with pytest.raises(SystemExit):
        export_demo.main()
    assert '--output must be a folder' in capsys.readouterr().err
    monkeypatch.setattr(export_demo.shutil, 'which', lambda _: None)
    with pytest.raises(SystemExit):
        export_demo.main()
    assert 'ffmpeg is not installed' in capsys.readouterr().err


def test_old_demo_stays_whole_if_the_new_one_cannot_be_written(tmp_path, monkeypatch):
    output, videos = tmp_path / 'public', tmp_path / 'videos'
    output.mkdir()
    videos.mkdir()
    old = json.dumps({'runs': [{'run': {'id': 'old'}}]})
    (output / 'demo.json').write_text(old)
    (output / 'old.mp4').write_text('old')
    (videos / 'new.mp4').write_text('new')

    def fail(*_):
        raise OSError('the disk is full')

    # The last step, when all the new files are there
    monkeypatch.setattr(pathlib.Path, 'replace', fail)
    with pytest.raises(OSError, match='full'):
        export_demo.replace_demo(output, {'runs': []}, videos)
    assert (output / 'demo.json').read_text() == old
    assert {file.name for file in output.iterdir()} == {'demo.json', 'old.mp4'}


def test_runs_can_be_exported_for_the_demo(client, connect_robot, settings, monkeypatch, tmp_path):
    monkeypatch.setattr(export_demo, 'Settings', lambda: settings)
    camera = draw_pictures(tmp_path / 'camera', {0: 'black'})
    output = tmp_path / 'public'
    output.mkdir()
    file = output / 'demo.json'
    # A video of the old demo, and one that has nothing to do with it
    old = json.dumps({'runs': [{'run': {'id': 'old'}}]})
    file.write_text(old)
    for name in ('old', 'other'):
        (output / f'{name}.mp4').write_text(name)

    def export(*runs):
        options = ['--runs', *runs, '--cameras', str(camera), '--output', str(output)]
        monkeypatch.setattr(sys, 'argv', ['export_demo.py', *options])
        export_demo.main()
        return json.loads(file.read_text())

    with connect_robot() as robot:
        for run in (RUN, OTHER_RUN):
            start_run(robot, run)
            for x in (0.00049, 1.23456):
                robot.send('pose', run_id=run, data=POSE | {'x': x})
            robot.send('inspection', run_id=run, data=INSPECTION)
            robot.send('delivery', run_id=run, data=DELIVERY)
            robot.send('event', run_id=run, data=EVENT)
            if run == RUN:
                robot.send('run_end', run_id=run, status='succeeded', stamp=STAMP)
        for unknown in (OTHER_RUN, str(uuid.UUID(int=9))):
            with pytest.raises(SystemExit, match='that has ended'):
                export(RUN, unknown)
            assert file.read_text() == old
            assert (output / 'old.mp4').exists()
        robot.send('run_end', run_id=OTHER_RUN, status='failed', stamp=STAMP)
    exported = export(OTHER_RUN, RUN)
    assert {video.stem for video in output.glob('*.mp4')} == {'other', OTHER_RUN, RUN}
    assert exported['warehouse'] == client.get('/warehouse').json()
    assert [part['run']['id'] for part in exported['runs']] == [OTHER_RUN, RUN]
    part = exported['runs'][1]
    assert part['run'] == client.get(f'/runs/{RUN}').json() | {'distance_m': 1.234}
    assert [pose['x'] for pose in part['poses']] == [0.0, 1.235]
    assert part['inspections'] == [INSPECTION]
    assert part['deliveries'] == [DELIVERY]
    assert part['events'] == [EVENT]
