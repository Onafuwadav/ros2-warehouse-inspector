# Tests of recordings.py: file of a recording -> what is in it

import uuid

import numpy as np
import pytest
from mcap_ros2._dynamic import serialize_dynamic
from tape import ABORTED, DEFINITIONS, RUNNING, START_NS, SUCCEEDED, Tape

from app.models import Kind
from app.recordings import Goal, convert, find_file, read_recording

RUN = uuid.UUID('11111111-1111-4111-8111-111111111111')


@pytest.fixture
def tape(tmp_path) -> Tape:
    tape = Tape(tmp_path / 'run_0.mcap')
    tape.add_run(RUN, 'inspect')
    return tape


def test_it_says_which_run_it_is_of(tape):
    tape.add_number('/recorder/cpu_percent', 12.5, 40.0)
    recording = read_recording(tape.close())
    assert (recording.run_id, recording.kind) == (RUN, Kind.INSPECT)
    assert (recording.start_ns, recording.length_s) == (START_NS, 12.5)
    assert not recording.is_cut_off


# The robot heard of the patrol only after its first drive
def test_the_last_name_of_the_run_counts(tape):
    other = uuid.uuid4()
    tape.add_run(other, 'move_box', 1.0)
    recording = read_recording(tape.close())
    assert (recording.run_id, recording.kind, recording.began_s) == (other, Kind.MOVE_BOX, 0.0)


def test_measured_values_become_signals(tape):
    tape.add_command(0.5, 0.25)
    tape.add_number('/recorder/cpu_percent', 1.0, 40.0)
    tape.add_number('/recorder/cpu_percent', 2.0, 60.0)
    tape.add_number('/recorder/room_m', 1.5, 0.5)
    # Nothing near, and then no number at all
    tape.add_number('/recorder/room_m', 1.7, float('inf'))
    tape.add_number('/recorder/room_m', 1.9, float('nan'))
    tape.add_odometry(2.9, 99.9, 1.0, speed=float('nan'))
    tape.add_odometry(3.0, 100.0, 1.0, speed=0.125)
    signals = read_recording(tape.close()).signals
    found = {name: (s.stamps.tolist(), s.values.tolist()) for name, s in signals.items()}
    assert found == {
        'asked_speed': ([0.5], [0.25]),
        'load': ([1.0, 2.0], [40.0, 60.0]),
        'room': ([1.5, 1.7], [0.5, float('inf')]),
        'speed': ([3.0], [0.125]),
    }


# AMCL corrects the odometry of the EKF if there is one
@pytest.mark.parametrize('topics, x', [(['/odom'], 1.0), (['/odom', '/odometry/filtered'], 2.0)])
def test_the_best_odometry_is_taken(tape, topics, x):
    for i, topic in enumerate(topics, start=1):
        tape.add_odometry(1.0, 100.0, float(i), topic=topic)
    assert read_recording(tape.close()).odometry.tolist() == [[1.0, x, 0.0, 0.0]]


# The filter has died, and what the wheels say goes on
def test_odometry_that_stops_early_is_not_taken(tape):
    tape.add_odometry(1.0, 100.0, 2.0, topic='/odometry/filtered')
    tape.add_odometry(4.0, 103.0, 1.0)
    assert read_recording(tape.close()).odometry[-1].tolist() == [1.0, 2.0, 0.0, 0.0]


def test_only_the_last_simulation_counts(tape):
    tape.add_odometry(1.0, 100.0, 1.0)
    tape.add_place(1.5, 100.0, 5.0, 5.0)
    tape.add_odometry(3.0, 2.0, 0.0)
    tape.add_place(3.5, 2.0, 7.0, 8.0)
    recording = read_recording(tape.close())
    assert recording.clock.tolist() == [[3.0, 2.0]]
    assert recording.places.tolist() == [[3.0, 7.0, 8.0, 0.0]]


# Message at 2 s was late, and then the clock of the robot was set back by 0.5 s
def test_a_clock_that_is_set_back_a_little_loses_only_that_part(tape):
    for stamp_s, robot_s in [(1, 101), (2, 100.9), (3, 103), (4, 102.5), (5, 103.5)]:
        tape.add_odometry(stamp_s, robot_s, 0.0)
    recording = read_recording(tape.close())
    assert recording.clock.tolist() == [[1.0, 101.0], [3.0, 103.0], [5.0, 103.5]]


def test_both_clocks_go_on_outside_of_what_is_known():
    known, wanted = np.array([10.0, 20.0]), np.array([100.0, 105.0])
    found = convert(np.array([7.0, 10.0, 14.0, 20.0, 23.0]), known, wanted)
    assert found.tolist() == [97.0, 100.0, 102.0, 105.0, 108.0]
    assert convert(3.0, known[:0], wanted[:0]) == 3.0


def test_positions_are_dated_by_the_robots_clock(tape):
    # The simulation runs at half the speed
    tape.add_odometry(10.0, 100.0, 0.0)
    tape.add_odometry(20.0, 105.0, 1.0)
    # Arrives late, but is about the time in the middle
    tape.add_place(19.0, 102.5, 7.0, 8.0)
    recording = read_recording(tape.close())
    assert recording.places.tolist() == [[15.0, 7.0, 8.0, 0.0]]
    assert recording.clock.tolist() == [[10.0, 100.0], [20.0, 105.0]]


def test_without_odometry_the_positions_cannot_be_dated(tape):
    tape.add_place(1.0, 100.0, 7.0, 8.0)
    recording = read_recording(tape.close())
    assert len(recording.places) == len(recording.odometry) == len(recording.clock) == 0


def test_goals_are_followed_until_they_end(tape):
    first, second, third, old = (uuid.uuid4() for _ in range(4))
    tape.add_status('spin', 1.0, (old, SUCCEEDED), (first, RUNNING))
    tape.add_status('spin', 2.0, (first, SUCCEEDED), (second, RUNNING))
    tape.add_status('spin', 3.0, (first, SUCCEEDED), (second, ABORTED))
    tape.add_status('spin', 4.0, (second, ABORTED), (third, RUNNING))
    assert read_recording(tape.close()).goals == [
        Goal('spin', 1.0, 2.0),
        Goal('spin', 2.0, 3.0, was_aborted=True),
        Goal('spin', 4.0),
    ]


# The recorder cannot write this one down
def test_goals_are_read_without_their_definition(tape):
    known = DEFINITIONS['action_msgs/msg/GoalStatusArray']
    goal = uuid.uuid4()
    encode = serialize_dynamic('action_msgs/msg/GoalStatusArray', known)[
        'action_msgs/msg/GoalStatusArray'
    ]
    writer = tape._writer._writer
    schema = writer.register_schema('action_msgs/msg/GoalStatusArray', '', b'')
    channel = writer.register_channel('/spin/_action/status', 'cdr', schema)
    info = {'goal_id': {'uuid': list(goal.bytes)}, 'stamp': {'sec': 0, 'nanosec': 0}}
    data = encode({'status_list': [{'goal_info': info, 'status': RUNNING}]})
    writer.add_message(channel, START_NS + 10**9, data, START_NS)
    assert read_recording(tape.close()).goals == [Goal('spin', 1.0)]


def test_pictures_keep_their_camera(tape):
    tape.add_picture('front', 1.0, b'first')
    tape.add_picture('wrist', 1.5, b'second')
    pictures = read_recording(tape.close()).pictures
    assert [(p.camera, p.stamp_s, p.jpeg) for p in pictures] == [
        ('front', 1.0, b'first'),
        ('wrist', 1.5, b'second'),
    ]


# Without chunks each message is a record of its own, as it is within a chunk
def make_long(path) -> bytes:
    tape = Tape(path, chunk_size=400)
    tape.add_run(RUN, 'inspect')
    for second in range(100):
        tape.add_number('/recorder/cpu_percent', second, 40.0)
    return tape.close().read_bytes()


# The robot can be switched off at any time, so what was written before that still counts
def test_a_recording_can_end_anywhere(tmp_path):
    path = tmp_path / 'run_0.mcap'
    whole = make_long(path)
    lengths = []
    for size in range(len(whole) // 4, len(whole) - 1, 7):
        path.write_bytes(whole[:size])
        recording = read_recording(path)
        assert recording.is_cut_off
        lengths.append(recording.length_s)
    assert lengths == sorted(lengths)
    assert 0 < lengths[0] < lengths[-1] == 99


@pytest.mark.parametrize('content', [b'', b'no recording at all', b'\x89MCAP0\r\n' + b'\xff' * 99])
def test_other_files_are_refused(tmp_path, content):
    path = tmp_path / 'other.mcap'
    path.write_bytes(content)
    with pytest.raises(ValueError, match='other.mcap'):
        read_recording(path)


def test_a_damaged_recording_is_refused(tmp_path):
    path = tmp_path / 'run_0.mcap'
    whole = bytearray(make_long(path))
    middle = len(whole) // 3
    whole[middle : middle + 200] = b'\xee' * 200
    path.write_bytes(whole)
    with pytest.raises(ValueError, match='run_0.mcap'):
        read_recording(path)


def test_a_recording_has_to_say_its_run(tmp_path):
    tape = Tape(tmp_path / 'run_0.mcap')
    tape.add_number('/recorder/cpu_percent', 1.0, 40.0)
    with pytest.raises(ValueError, match='which run'):
        read_recording(tape.close())


@pytest.mark.parametrize(
    'text', ['{"kind": "inspect"}', '{"run_id": "x", "kind": "inspect"}', '[']
)
def test_a_run_without_a_proper_name_is_refused(tape, text):
    tape.add('/recorder/run', 'std_msgs/msg/String', 1.0, {'data': text})
    with pytest.raises(ValueError, match='run_0.mcap'):
        read_recording(tape.close())


# What a message says is not always what its topic promises
@pytest.mark.parametrize(
    'topic, type_name, message',
    [
        ('/cmd_vel', 'std_msgs/msg/Float32', {'data': 1.0}),
        ('/recorder/run', 'std_msgs/msg/String', {'data': '{"run_id": 5, "kind": "inspect"}'}),
        ('/recorder/run', 'std_msgs/msg/String', {'data': '[' * 100_000}),
    ],
)
def test_messages_that_make_no_sense_are_refused(tape, topic, type_name, message):
    tape.add(topic, type_name, 1.0, message)
    with pytest.raises(ValueError, match='run_0.mcap'):
        read_recording(tape.close())


@pytest.mark.parametrize('name', ['a' * 65, 'a\0', ''])
def test_wrong_names_of_cameras_are_refused(tape, name):
    tape.add(f'/recorder/{name}/compressed', 'std_msgs/msg/String', 1.0, {'data': ''})
    with pytest.raises(ValueError, match='^.{,70} is no name of a camera$'):
        read_recording(tape.close())


def test_a_message_that_is_too_short_is_refused(tape):
    writer = tape._writer._writer
    schema = writer.register_schema('std_msgs/msg/Float32', 'ros2msg', b'float32 data')
    channel = writer.register_channel('/recorder/cpu_percent', 'cdr', schema)
    writer.add_message(channel, START_NS + 10**9, b'\0\1\0\0\0', START_NS)
    with pytest.raises(ValueError, match='run_0.mcap'):
        read_recording(tape.close())


def test_a_clock_that_went_back_is_refused(tape):
    tape.add_number('/recorder/cpu_percent', 5.0, 40.0)
    tape.add_number('/recorder/cpu_percent', 3.0, 40.0)
    with pytest.raises(ValueError, match='^the clock of the computer went back in it$'):
        read_recording(tape.close())


def test_a_folder_stands_for_its_file(tape, tmp_path):
    path = tape.close()
    assert find_file(tmp_path) == find_file(path) == path
    (tmp_path / 'run_1.mcap').touch()
    with pytest.raises(ValueError, match='2 files'):
        find_file(tmp_path)


def test_a_missing_file_is_an_error(tmp_path):
    with pytest.raises(OSError):
        read_recording(tmp_path / 'none.mcap')
    with pytest.raises(ValueError, match='0 files'):
        read_recording(tmp_path)


def test_numbers_are_arrays(tape):
    tape.add_odometry(1.0, 100.0, 1.0)
    recording = read_recording(tape.close())
    assert all(isinstance(s.values, np.ndarray) for s in recording.signals.values())
