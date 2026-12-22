# Starts the inspection nodes: blur injector, ArUco detector, focus scorer and mission

# Usage (with navigation.launch.py already running):
#   ros2 launch inspector_bringup inspection.launch.py
#   ros2 launch inspector_bringup inspection.launch.py blur_sigma_px:=4.0

# Then start a mission:
#   ros2 action send_goal --feedback /inspect_shelves \
#     inspector_interfaces/action/InspectShelves "{shelves: [], laps: 1}"

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

PROCESSED_IMAGE = '/inspection_camera/image_processed'


def load_yaml(path):
    with open(path) as f:
        return yaml.safe_load(f)


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('inspector_bringup'), 'config')
    markers_file = os.path.join(config_dir, 'warehouse_markers.yaml')
    markers = load_yaml(markers_file)
    camera = load_yaml(os.path.join(config_dir, 'inspection_camera.yaml'))
    sim_time = {'use_sim_time': True}

    args = [
        DeclareLaunchArgument('camera_topic', default_value='/inspection_camera/image_raw'),
        DeclareLaunchArgument('camera_info_topic',
                              default_value='/inspection_camera/camera_info'),
        DeclareLaunchArgument('blur_sigma_px', default_value='0.0',
                              description='Gaussian blur added to every frame, 0 = none'),
        DeclareLaunchArgument('focus_threshold', default_value=str(camera['focus_threshold']),
                              description='Tenengrad score below which a marker is BLURRY'),
        DeclareLaunchArgument('debug_image', default_value='false',
                              description='Publish markers drawn on /aruco_detector/debug_image'),
    ]

    # Always in the image path so blur can be changed live with ros2 param set
    blur_injector = Node(
        package='inspector_perception', executable='blur_injector_node',
        name='blur_injector', output='screen',
        parameters=[sim_time, {
            'sigma_px': ParameterValue(LaunchConfiguration('blur_sigma_px'), value_type=float),
        }],
        remappings=[('image_in', LaunchConfiguration('camera_topic')),
                    ('image_out', PROCESSED_IMAGE)],
    )

    detector = Node(
        package='inspector_perception', executable='aruco_detector_node',
        name='aruco_detector', output='screen',
        parameters=[sim_time, {
            'dictionary': markers['dictionary'],
            'marker_size_m': float(markers['marker_size_m']),
            'min_side_px': float(camera['min_marker_side_px']),
            'threshold_window_min_px': camera['threshold_window_min_px'],
            'threshold_window_step_px': camera['threshold_window_step_px'],
            'publish_debug_image': ParameterValue(
                LaunchConfiguration('debug_image'), value_type=bool),
        }],
        remappings=[('image', PROCESSED_IMAGE),
                    ('camera_info', LaunchConfiguration('camera_info_topic')),
                    ('detections', '/detections')],
    )

    focus = Node(
        package='inspector_focus', executable='focus_node',
        name='focus_node', output='screen',
        parameters=[sim_time, {
            'threshold': ParameterValue(LaunchConfiguration('focus_threshold'), value_type=float),
        }],
        remappings=[('image', PROCESSED_IMAGE), ('focus_score', '/focus_score')],
    )

    mission = Node(
        package='inspector_mission', executable='mission_node',
        name='mission_node', output='screen',
        parameters=[sim_time, {
            'waypoints_file': os.path.join(config_dir, 'inspection_waypoints.yaml'),
            'markers_file': markers_file,
        }],
    )

    return LaunchDescription(args + [blur_injector, detector, focus, mission])
