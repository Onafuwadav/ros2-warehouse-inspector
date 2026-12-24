# Writes recordings like those of inspector_recorder, for the tests

import json
import pathlib
import uuid
from typing import Any

from mcap_ros2.writer import Writer

START_NS = 1_798_106_400_000_000_000
LINE = '=' * 80 + '\nMSG: '
HEADER = f"""{LINE}std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
{LINE}builtin_interfaces/Time
int32 sec
uint32 nanosec
"""
VECTOR = f'{LINE}geometry_msgs/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n'
TWIST = f'geometry_msgs/Vector3 linear\ngeometry_msgs/Vector3 angular\n{VECTOR}'
POSE = f"""{LINE}geometry_msgs/PoseWithCovariance
geometry_msgs/Pose pose
float64[36] covariance
{LINE}geometry_msgs/Pose
geometry_msgs/Point position
geometry_msgs/Quaternion orientation
{LINE}geometry_msgs/Point
float64 x
float64 y
float64 z
{LINE}geometry_msgs/Quaternion
float64 x
float64 y
float64 z
float64 w
"""
# As the .msg files of ROS 2 have them, without their comments
DEFINITIONS = {
    'std_msgs/msg/String': 'string data\n',
    'std_msgs/msg/Float32': 'float32 data\n',
    'geometry_msgs/msg/Twist': TWIST,
    'nav_msgs/msg/Odometry': 'std_msgs/Header header\nstring child_frame_id\n'
    'geometry_msgs/PoseWithCovariance pose\ngeometry_msgs/TwistWithCovariance twist\n'
    f'{HEADER}{POSE}{LINE}geometry_msgs/TwistWithCovariance\ngeometry_msgs/Twist twist\n'
    f'float64[36] covariance\n{LINE}geometry_msgs/Twist\n{TWIST}',
    'geometry_msgs/msg/PoseWithCovarianceStamped': 'std_msgs/Header header\n'
    f'geometry_msgs/PoseWithCovariance pose\n{HEADER}{POSE}',
    'sensor_msgs/msg/CompressedImage': 'std_msgs/Header header\nstring format\nuint8[] data\n'
    + HEADER,
    'action_msgs/msg/GoalStatusArray': f"""action_msgs/GoalStatus[] status_list
{LINE}action_msgs/GoalStatus
action_msgs/GoalInfo goal_info
int8 status
{LINE}action_msgs/GoalInfo
unique_identifier_msgs/UUID goal_id
builtin_interfaces/Time stamp
{LINE}unique_identifier_msgs/UUID
uint8[16] uuid
{LINE}builtin_interfaces/Time
int32 sec
uint32 nanosec
""",
}
RUNNING, SUCCEEDED, ABORTED = 2, 4, 6


# seconds on the robot's clock -> header of a message
def header(stamp_s: float) -> dict[str, Any]:
    whole = int(stamp_s)
    return {
        'stamp': {'sec': whole, 'nanosec': round((stamp_s - whole) * 1e9)},
        'frame_id': 'map',
    }


def pose(x: float, y: float) -> dict[str, Any]:
    return {
        'pose': {
            'position': {'x': x, 'y': y, 'z': 0.0},
            'orientation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
        },
        'covariance': [0.0] * 36,
    }


def twist(speed: float) -> dict[str, Any]:
    none = {'x': 0.0, 'y': 0.0, 'z': 0.0}
    return {'linear': {**none, 'x': speed}, 'angular': none}


# A file that messages are added to, with stamps in seconds since START_NS
class Tape:
    def __init__(self, path: pathlib.Path, **options: Any) -> None:
        self.path = path
        self._file = path.open('wb')
        self._writer = Writer(self._file, **options)
        self._schemas: dict[str, Any] = {}

    def add(self, topic: str, type_name: str, stamp_s: float, message: Any) -> None:
        if type_name not in self._schemas:
            self._schemas[type_name] = self._writer.register_msgdef(
                type_name, DEFINITIONS[type_name]
            )
        self._writer.write_message(
            topic, self._schemas[type_name], message, START_NS + round(stamp_s * 1e9)
        )

    def add_run(self, run_id: uuid.UUID, kind: str, stamp_s: float = 0.0) -> None:
        text = json.dumps({'run_id': str(run_id), 'kind': kind})
        self.add('/recorder/run', 'std_msgs/msg/String', stamp_s, {'data': text})

    def add_number(self, topic: str, stamp_s: float, value: float) -> None:
        self.add(topic, 'std_msgs/msg/Float32', stamp_s, {'data': value})

    def add_picture(self, camera: str, stamp_s: float, jpeg: bytes) -> None:
        message = {'header': header(stamp_s), 'format': 'jpeg', 'data': jpeg}
        self.add(
            f'/recorder/{camera}/compressed', 'sensor_msgs/msg/CompressedImage', stamp_s, message
        )

    # robot_s is the time on the robot's clock
    def add_odometry(
        self, stamp_s: float, robot_s: float, x: float, speed: float = 0.2, topic: str = '/odom'
    ) -> None:
        message = {
            'header': header(robot_s),
            'child_frame_id': 'base',
            'pose': pose(x, 0.0),
            'twist': {'twist': twist(speed), 'covariance': [0.0] * 36},
        }
        self.add(topic, 'nav_msgs/msg/Odometry', stamp_s, message)

    def add_place(self, stamp_s: float, robot_s: float, x: float, y: float) -> None:
        message = {'header': header(robot_s), 'pose': pose(x, y)}
        self.add('/amcl_pose', 'geometry_msgs/msg/PoseWithCovarianceStamped', stamp_s, message)

    # goals as (id, status), all that the action server knows
    def add_status(self, action: str, stamp_s: float, *goals: tuple[uuid.UUID, int]) -> None:
        message = {
            'status_list': [
                {
                    'goal_info': {
                        'goal_id': {'uuid': list(goal.bytes)},
                        'stamp': {'sec': 0, 'nanosec': 0},
                    },
                    'status': status,
                }
                for goal, status in goals
            ]
        }
        self.add(f'/{action}/_action/status', 'action_msgs/msg/GoalStatusArray', stamp_s, message)

    def add_command(self, stamp_s: float, speed: float) -> None:
        self.add('/cmd_vel', 'geometry_msgs/msg/Twist', stamp_s, twist(speed))

    # -> the finished file
    def close(self) -> pathlib.Path:
        self._writer.finish()
        self._file.close()
        return self.path
