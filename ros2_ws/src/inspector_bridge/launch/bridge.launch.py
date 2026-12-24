# Connects the robot to the backend

# Usage (with the backend and navigation.launch.py running, and the key from backend/manage.py):
#   ROBOT_KEY=... ros2 launch inspector_bridge bridge.launch.py backend_url:=ws://localhost:8000

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('backend_url', default_value='ws://localhost:8000',
                              description='Address of the backend, wss:// if it is on the web'),
        DeclareLaunchArgument('pose_rate_hz', default_value='5.0',
                              description='How often the position is sent while the robot moves'),
        DeclareLaunchArgument('camera_rate_hz', default_value='5.0',
                              description='Most pictures per second of a camera that is watched'),
        Node(
            package='inspector_bridge', executable='bridge_node', name='bridge_node',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'backend_url': LaunchConfiguration('backend_url'),
                'pose_rate_hz': ParameterValue(
                    LaunchConfiguration('pose_rate_hz'), value_type=float),
                'camera_rate_hz': ParameterValue(
                    LaunchConfiguration('camera_rate_hz'), value_type=float),
            }],
        ),
    ])
