# Counting of the staged faults that are found, in recordings like those of eval/run_faults.sh

import json
import sys
import uuid

import pytest
import update_readme
from tape import ABORTED, RUNNING, START_NS, Tape

import measure_incidents
from app.models import IncidentKind
from measure_incidents import Tried, summarise, try_run

JUMP, STUCK = IncidentKind.POSITION_JUMP, IncidentKind.STUCK


def push(*incidents, staged_s=20.0):
    return Tried('push_1/a', 60.0, 0.1, list(incidents), 'push', staged_s)


@pytest.mark.parametrize(
    'incidents, after',
    [
        ([], None),
        ([(STUCK, 25.0)], None),
        ([(JUMP, 25.0)], 5.0),
        # The first one after the fault
        ([(JUMP, 10.0), (JUMP, 30.0), (JUMP, 40.0)], 10.0),
        # One that began before it is not found because of it
        ([(JUMP, 18.0)], None),
        ([(JUMP, 19.5)], 0.0),
        ([(JUMP, 80.0)], 60.0),
        ([(JUMP, 80.5)], None),
    ],
)
def test_a_fault_is_found_by_its_own_incident_soon_after(incidents, after):
    assert push(*incidents).found_after_s == after


def test_incidents_before_a_fault_were_not_provoked():
    one = push((STUCK, 5.0), (JUMP, 21.0), (STUCK, 50.0))
    assert one.unprovoked == [STUCK]
    assert one.normal_s == 20.0
    normal = Tried('patrol_1/a', 60.0, 0.1, [(STUCK, 5.0), (STUCK, 50.0)])
    assert normal.unprovoked == [STUCK, STUCK]
    assert (normal.normal_s, normal.found_after_s, normal.provoked) == (60.0, None, [])
    assert one.provoked == [JUMP, STUCK]
    # Never less than nothing, or more than all of it
    assert (push(staged_s=-3.0).normal_s, push(staged_s=70.0).normal_s) == (0.0, 60.0)


def test_the_summary_counts_faults_and_normal_driving():
    patrol = Tried('patrol_1/a', 480.0, 0.7, [(STUCK, 5.0)])
    metrics = summarise([push((JUMP, 24.0)), push((JUMP, 26.0), (STUCK, 40.0)), push(), patrol])
    first, *others = metrics['faults']
    assert first == {
        **{'fault': 'push', 'kind': 'position_jump', 'staged': 3, 'found': 2},
        **{'others': {'stuck': 1}, 'mean_after_s': 5.0},
    }
    assert {one['fault']: one['staged'] for one in others} == {'wall_in': 0, 'crowd': 0, 'load': 0}
    assert others[0]['mean_after_s'] is None
    assert metrics['normal'] == {'minutes': 9.0, 'incidents': {'stuck': 1}}
    # 1 s for 11 minutes
    assert (metrics['recorded_minutes'], metrics['s_per_10_minutes']) == (11.0, 0.91)


def test_the_readme_has_a_name_for_every_incident():
    assert update_readme.INCIDENT_NAMES.keys() == {kind.value for kind in IncidentKind}
    assert update_readme.FAULT_NAMES.keys() == measure_incidents.FAULTS.keys()


# A run in which Nav2 gives up on a drive 30 s after the start
def write_run(folder, name, began_s=0.0):
    (folder / name).mkdir(parents=True)
    tape = Tape(folder / name / 'run_0.mcap')
    tape.add_number('/recorder/room_m', 0.0, 0.5)
    tape.add_run(uuid.uuid4(), 'inspect', began_s)
    drive = uuid.uuid4()
    tape.add_status('navigate_to_pose', 11.0, (drive, RUNNING))
    tape.add_status('navigate_to_pose', 30.0, (drive, ABORTED))
    tape.close()


def test_recordings_are_read_with_what_was_staged(tmp_path):
    # Times count from the start of the run
    write_run(tmp_path / 'load_1', 'a', began_s=10.0)
    staged = {'fault': 'load', 'unix_s': START_NS / 1e9 + 12}
    (tmp_path / 'load_1' / 'staged.json').write_text(json.dumps(staged))
    (one,) = try_run(tmp_path / 'load_1')
    assert (one.name, one.length_s, one.fault) == ('load_1/a', 20.0, 'load')
    assert one.staged_s == pytest.approx(2.0)
    assert one.incidents == [(IncidentKind.GAVE_UP, 20.0)]
    write_run(tmp_path / 'load_1', 'b')
    with pytest.raises(SystemExit, match='2 recordings of one fault'):
        try_run(tmp_path / 'load_1')
    write_run(tmp_path / 'deliveries_1', 'a')
    write_run(tmp_path / 'deliveries_1', 'b')
    assert [run.staged_s for run in try_run(tmp_path / 'deliveries_1')] == [None, None]


def test_a_fault_that_was_not_staged_is_no_normal_run(tmp_path):
    write_run(tmp_path / 'wall_in_3', 'a')
    with pytest.raises(SystemExit, match='fault of wall_in_3 was not staged'):
        try_run(tmp_path / 'wall_in_3')


def test_a_run_without_a_recording_ends_the_measurement(tmp_path, monkeypatch):
    (tmp_path / 'push_1').mkdir()
    with pytest.raises(SystemExit, match='push_1 has no recording'):
        try_run(tmp_path / 'push_1')
    monkeypatch.setattr(sys, 'argv', ['measure_incidents.py', str(tmp_path / 'push_1')])
    with pytest.raises(SystemExit, match='no recordings there'):
        measure_incidents.main()
