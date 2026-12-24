# Recording of a run, as inspector_recorder writes it -> what the dashboard shows of it

# Needs no ROS: the file describes its own messages

import json
import logging
import math
import pathlib
import struct
import uuid
from collections.abc import Iterator
from dataclasses import dataclass, field, replace
from typing import Any, BinaryIO

import numpy as np
from mcap.exceptions import EndOfFile, McapError
from mcap.records import Channel, McapRecord, Message, Schema
from mcap.stream_reader import StreamReader
from mcap.well_known import SchemaEncoding
from mcap_ros2.decoder import DecoderFactory
from zstandard import ZstdError

from app.models import Kind

log = logging.getLogger(__name__)

# Far more than a picture or a laser scan, a larger record means that the file is damaged
LARGEST_RECORD_BYTES = 64 * 2**20
# How messages are built for which rosbag2 leaves that out of the file
MISSING_DEFINITIONS = {
    'action_msgs/msg/GoalStatusArray': b"""GoalStatus[] status_list
================================================================================
MSG: action_msgs/GoalStatus
GoalInfo goal_info
int8 status
================================================================================
MSG: action_msgs/GoalInfo
unique_identifier_msgs/UUID goal_id
builtin_interfaces/Time stamp
================================================================================
MSG: unique_identifier_msgs/UUID
uint8[16] uuid
""",
}
STATUS = '/_action/status'
# Values of action_msgs/GoalStatus for a goal that goes on
ACTIVE = (1, 2, 3)
ABORTED = 6
# The first one that was recorded is the one that AMCL corrects
ODOMETRY = ('/odometry/filtered', '/odom')


# A measured value over time, stamps count from the start of the recording (s)
@dataclass
class Signal:
    stamps: np.ndarray
    values: np.ndarray


# One goal that an action of Nav2 or the robot had, end is None if it was not seen to end
@dataclass
class Goal:
    action: str
    start_s: float
    end_s: float | None = None
    was_aborted: bool = False


@dataclass
class Picture:
    camera: str
    stamp_s: float
    jpeg: bytes


@dataclass
class Recording:
    run_id: uuid.UUID
    kind: Kind
    # Real time of the first message (ns since 1970), and how long it goes on (s)
    start_ns: int
    length_s: float
    signals: dict[str, Signal]
    # Rows of stamp (s), x, y (m) and yaw (rad), by the odometry and by AMCL
    odometry: np.ndarray
    places: np.ndarray
    goals: list[Goal]
    pictures: list[Picture]
    # Rows of stamp in the recording and on the robot's clock (s), which is slower in simulation
    clock: np.ndarray
    # Whether the file ends in the middle, because the robot was switched off
    is_cut_off: bool


# Collects what the messages say, by topic
@dataclass
class _Notes:
    run: tuple[uuid.UUID, Kind] | None = None
    numbers: dict[str, list[tuple[float, float]]] = field(default_factory=dict)
    odometry: dict[str, list[tuple[float, ...]]] = field(default_factory=dict)
    places: list[tuple[float, ...]] = field(default_factory=list)
    goals: dict[tuple[str, bytes], Goal] = field(default_factory=dict)
    pictures: list[Picture] = field(default_factory=list)

    def add_number(self, name: str, stamp_s: float, value: float) -> None:
        # Such as endless room around the robot, which a line cannot show
        if math.isfinite(value):
            self.numbers.setdefault(name, []).append((stamp_s, value))


# header stamp of a message -> seconds on the robot's clock
def _seconds(header: Any) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def _yaw(q: Any) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


# goals that an action server knows -> what is new about them
def _note_goals(notes: _Notes, action: str, stamp_s: float, message: Any) -> None:
    for status in message.status_list:
        key = (action, bytes(status.goal_info.goal_id.uuid))
        if key not in notes.goals:
            if status.status not in ACTIVE:
                # It ended before the recording began
                continue
            notes.goals[key] = Goal(action, stamp_s)
        goal = notes.goals[key]
        if goal.end_s is None and status.status not in ACTIVE:
            goal.end_s = stamp_s
            goal.was_aborted = status.status == ABORTED


# topic, when it was recorded (s) and the message -> added to the notes
def _note(notes: _Notes, topic: str, stamp_s: float, message: Any) -> None:
    if topic.endswith(STATUS):
        _note_goals(notes, topic.removesuffix(STATUS).lstrip('/'), stamp_s, message)
    elif topic in ODOMETRY:
        pose, speed = message.pose.pose, message.twist.twist.linear.x
        notes.odometry.setdefault(topic, []).append(
            (
                *(stamp_s, _seconds(message.header)),
                *(pose.position.x, pose.position.y, _yaw(pose.orientation), speed),
            )
        )
    elif topic == '/amcl_pose':
        pose = message.pose.pose
        notes.places.append(
            (_seconds(message.header), pose.position.x, pose.position.y, _yaw(pose.orientation))
        )
    elif topic == '/cmd_vel':
        notes.add_number('asked_speed', stamp_s, message.linear.x)
    elif topic == '/focus_score':
        notes.add_number('focus', stamp_s, message.tenengrad)
    elif topic == '/recorder/room_m':
        notes.add_number('room', stamp_s, message.data)
    elif topic == '/recorder/cpu_percent':
        notes.add_number('load', stamp_s, message.data)
    elif topic == '/recorder/run':
        said = json.loads(message.data)
        notes.run = uuid.UUID(said['run_id']), Kind(said['kind'])
    elif topic.startswith('/recorder/') and topic.endswith('/compressed'):
        notes.pictures.append(Picture(topic.split('/')[2], stamp_s, bytes(message.data)))


# Raises EndOfFile if the file ends in the middle, and McapError or ValueError if it is damaged
def _read_records(file: BinaryIO) -> Iterator[McapRecord]:
    records = iter(StreamReader(file, record_size_limit=LARGEST_RECORD_BYTES).records)
    while True:
        try:
            record = next(records)
        except StopIteration:
            return
        except struct.error as e:
            # Some records are read without a look at how much is left
            if file.read(1):
                raise ValueError(str(e)) from e
            raise EndOfFile from e
        except (ZstdError, RuntimeError) as e:
            raise ValueError(f'a part of it cannot be unpacked: {e}') from e
        yield record


# file -> its messages as (topic, stamp in ns since 1970, message), those of unknown types left out
# Raises EndOfFile after the last whole message if the file ends in the middle
def _read_messages(path: pathlib.Path) -> Iterator[tuple[str, int, Any]]:
    schemas: dict[int, Schema] = {}
    channels: dict[int, Channel] = {}
    decoders = DecoderFactory()
    with path.open('rb') as file:
        for record in _read_records(file):
            if isinstance(record, Schema):
                known = MISSING_DEFINITIONS.get(record.name)
                if not record.data and known is not None:
                    record = replace(record, encoding=SchemaEncoding.ROS2, data=known)
                schemas[record.id] = record
            elif isinstance(record, Channel):
                channels[record.id] = record
            elif isinstance(record, Message):
                channel = channels[record.channel_id]
                schema = schemas.get(channel.schema_id)
                if schema is None or not schema.data:
                    continue
                decode = decoders.decoder_for(channel.message_encoding, schema)
                if decode is not None:
                    yield channel.topic, record.log_time, decode(record.data)


# recording, or the folder that rosbag2 made for it -> its file
# Raises ValueError if there is not exactly one in the folder
def find_file(path: pathlib.Path) -> pathlib.Path:
    if not path.is_dir():
        return path
    files = sorted(path.glob('*.mcap'))
    if len(files) != 1:
        raise ValueError(f'{path.name} has {len(files)} files that end with .mcap, instead of one')
    return files[0]


# Raises OSError if it cannot be read, and ValueError if it is no recording of a run
def read_recording(path: pathlib.Path) -> Recording:
    file = find_file(path)
    notes = _Notes()
    start_ns, length_s, is_cut_off = None, 0.0, False
    try:
        for topic, stamp_ns, message in _read_messages(file):
            if start_ns is None:
                start_ns = stamp_ns
            stamp_s = round((stamp_ns - start_ns) / 1e9, 3)
            length_s = max(length_s, stamp_s)
            _note(notes, topic, stamp_s, message)
    except EndOfFile:
        is_cut_off = True
    except (McapError, ArithmeticError, LookupError, TypeError, ValueError) as e:
        raise ValueError(f'{file.name} is no recording that can be read: {e!r}') from e
    if start_ns is None or notes.run is None:
        raise ValueError(f'{file.name} does not say which run it is of')

    odometry = next((notes.odometry[topic] for topic in ODOMETRY if topic in notes.odometry), [])
    rows = np.array(odometry).reshape(-1, 6)
    clock = rows[:, :2]
    # Stamps of the robot's clock -> stamps of the recording
    places = np.array(notes.places).reshape(-1, 4)
    if len(clock):
        places[:, 0] = np.interp(places[:, 0], clock[:, 1], clock[:, 0])
    signals = {
        name: Signal(*np.array(numbers).T) for name, numbers in sorted(notes.numbers.items())
    }
    if len(rows):
        signals['speed'] = Signal(rows[:, 0], rows[:, 5])
    run_id, kind = notes.run
    return Recording(
        run_id=run_id,
        kind=kind,
        start_ns=start_ns,
        length_s=length_s,
        signals=signals,
        odometry=rows[:, [0, 2, 3, 4]],
        places=places if len(clock) else places[:0],
        goals=list(notes.goals.values()),
        pictures=notes.pictures,
        clock=clock,
        is_cut_off=is_cut_off,
    )
