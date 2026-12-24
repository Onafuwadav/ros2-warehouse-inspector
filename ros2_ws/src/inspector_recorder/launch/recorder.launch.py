# Records each run of the robot to a file

# Usage from the repo root (with navigation.launch.py running, before the run starts):
#   ros2 launch inspector_recorder recorder.launch.py folder:=recordings

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('folder', default_value='recordings',
                              description='Where the recordings go, one folder for each run'),
        DeclareLaunchArgument('camera_rate_hz', default_value='2.0',
                              description='Pictures per second of each camera'),
        DeclareLaunchArgument('keep', default_value='50',
                              description='Most recordings, after that the oldest is deleted'),
        Node(
            package='inspector_recorder', executable='recorder_node', name='recorder_node',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'folder': ParameterValue(LaunchConfiguration('folder'), value_type=str),
                'camera_rate_hz': ParameterValue(
                    LaunchConfiguration('camera_rate_hz'), value_type=float),
                'keep': ParameterValue(LaunchConfiguration('keep'), value_type=int),
            }],
        ),
    ])
