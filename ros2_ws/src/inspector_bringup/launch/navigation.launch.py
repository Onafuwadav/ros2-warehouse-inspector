# Navigates the warehouse with Nav2, localised by AMCL on the saved map

# Run command, arm:=true puts the arm on, and controller:=policy lets the network drive:
#   ros2 launch inspector_bringup navigation.launch.py arm:=false controller:=nav2

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    bringup_dir = get_package_share_directory('inspector_bringup')
    nav2_dir = get_package_share_directory('nav2_bringup')
    learning_dir = get_package_share_directory('inspector_learning')

    sim = LaunchConfiguration('sim')
    rviz = LaunchConfiguration('rviz')
    policy_drives = EqualsSubstitution(LaunchConfiguration('controller'), 'policy')

    args = [
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('arm', default_value='false',
                              description='true = robot carries the arm, and shelves hold boxes'),
        DeclareLaunchArgument('camera', default_value='true',
                              description='false = no inspection camera, which saves computing'),
        DeclareLaunchArgument('ekf', default_value='true',
                              description='false = odometry from the wheels alone, no gyro'),
        DeclareLaunchArgument('controller', default_value='nav2', choices=['nav2', 'policy'],
                              description='What follows the path: Nav2 or the trained network'),
        DeclareLaunchArgument(
            'model',
            default_value=os.path.join(learning_dir, 'models', 'reinforcement.onnx'),
            description='Network that drives with controller:=policy'),
        DeclareLaunchArgument('slam', default_value='False',
                              description='True = map live with slam_toolbox instead of AMCL'),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(bringup_dir, 'maps', 'warehouse.yaml'),
            description='Map yaml saved from slam.launch.py'),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(bringup_dir, 'config', 'nav2_params.yaml')),
    ]

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'warehouse.launch.py')),
        launch_arguments={'headless': LaunchConfiguration('headless'),
                          'arm': LaunchConfiguration('arm'),
                          'camera': LaunchConfiguration('camera'),
                          'ekf': LaunchConfiguration('ekf'),
                          'rviz': 'false'}.items(),
        condition=IfCondition(sim),
    )

    # The position estimate shifts as the robot turns, so at the patrol's 0.05 m it turned back and
    # forth for 20 s at each stop, while docking steers by the marker and does not need that
    params_file = LaunchConfiguration('params_file')
    nav2_params = IfElseSubstitution(
        LaunchConfiguration('arm'),
        if_value=RewrittenYaml(
            source_file=params_file, param_rewrites={'xy_goal_tolerance': '0.2'},
            convert_types=True),
        else_value=params_file)
    # Nav2's controller keeps running, but the robot listens to the policy
    nav2_params = IfElseSubstitution(
        policy_drives,
        if_value=RewrittenYaml(
            source_file=nav2_params, param_rewrites={'cmd_vel_in_topic': 'cmd_vel_policy'},
            convert_types=True),
        else_value=nav2_params)

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'slam': LaunchConfiguration('slam'),
            'map': LaunchConfiguration('map'),
            'params_file': nav2_params,
            'use_sim_time': 'true',
            # autostart brings lifecycle nodes to active
            'autostart': 'true',
            'use_composition': 'False',
        }.items(),
    )

    policy = Node(
        package='inspector_learning', executable='policy_node',
        name='policy_node', output='screen',
        parameters=[
            os.path.join(learning_dir, 'config', 'policy.yaml'),
            {'use_sim_time': True, 'model': LaunchConfiguration('model')}],
        condition=IfCondition(policy_drives),
    )

    # Nav2's own RViz layout (2D Pose Estimate, Nav2 Goal, costmaps, path),
    # started directly rather than through nav2_bringup's rviz_launch.py.
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(nav2_dir, 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
        output='screen',
    )

    return LaunchDescription(args + [GroupAction([sim_launch]), nav2, policy, rviz_node])
