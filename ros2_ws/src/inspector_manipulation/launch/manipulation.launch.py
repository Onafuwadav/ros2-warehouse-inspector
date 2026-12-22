# Starts MoveIt, the box detector, the pick and place node and the delivery node

# Usage (with navigation.launch.py arm:=true and inspection.launch.py running):
#   ros2 launch inspector_manipulation manipulation.launch.py

# Get a box from the shelves, wherever it stands:
#   ros2 action send_goal --feedback /move_box inspector_interfaces/action/MoveBox \
#     "{colour: red, destination: loading_bay}"

# Stock a shelf with a box that came in:
#   ros2 action send_goal --feedback /move_box inspector_interfaces/action/MoveBox \
#     "{colour: green, sources: [offloading_bay], destination: shelf_A2}"

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
import yaml


def load_yaml(path):
    with open(path) as f:
        return yaml.safe_load(f)


def generate_launch_description():
    bringup_dir = get_package_share_directory('inspector_bringup')
    config_dir = os.path.join(get_package_share_directory('inspector_manipulation'), 'config')
    cabinet = load_yaml(os.path.join(bringup_dir, 'config', 'cabinet.yaml'))
    stock = load_yaml(os.path.join(bringup_dir, 'config', 'stock.yaml'))
    settings = os.path.join(config_dir, 'manipulation.yaml')
    sim_time = {'use_sim_time': True}

    moveit = (
        MoveItConfigsBuilder('inspector_arm', package_name='inspector_manipulation')
        .robot_description(
            os.path.join(bringup_dir, 'urdf', 'inspector_waffle.urdf.xacro'), {'arm': 'true'})
        .robot_description_semantic('config/inspector_arm.srdf')
        .joint_limits('config/joint_limits.yaml')
        .trajectory_execution('config/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )

    move_group = Node(
        package='moveit_ros_move_group', executable='move_group', output='screen',
        parameters=[moveit.to_dict(), sim_time],
    )

    box_detector = Node(
        package='inspector_perception', executable='box_detector_node',
        name='box_detector', output='screen',
        parameters=[sim_time, {
            'colours': list(stock['colours']),
            'colours_rgb': [float(v) for rgb in stock['colours'].values() for v in rgb],
            'box_size_m': stock['size_m'],
            'surface_z_m': cabinet['height_m'],
            # Up to the cabinet front everything is the robot or a box it carries
            'min_x_m': cabinet['dock_distance_m'],
        }],
        remappings=[('image', '/wrist_camera/image'),
                    ('depth_image', '/wrist_camera/depth_image'),
                    ('camera_info', '/wrist_camera/camera_info')],
    )

    pick_place = Node(
        package='inspector_manipulation', executable='pick_place_node',
        name='pick_place_node', output='screen',
        parameters=[moveit.robot_description, moveit.robot_description_semantic,
                    moveit.joint_limits, settings, sim_time,
                    {'cabinet': cabinet, 'box_size_m': stock['size_m']}],
        remappings=[('gripper_command', '/gripper_controller/gripper_cmd')],
    )

    delivery = Node(
        package='inspector_mission', executable='delivery_node',
        name='delivery_node', output='screen',
        parameters=[sim_time, {
            'docks_file': os.path.join(bringup_dir, 'config', 'docks.yaml'),
            'colours': list(stock['colours']),
        }],
    )

    return LaunchDescription([move_group, box_detector, pick_place, delivery])
