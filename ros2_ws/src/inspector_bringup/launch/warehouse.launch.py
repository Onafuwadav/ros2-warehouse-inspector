# Starts Gazebo and spawns a TurtleBot with the inspection camera in the warehouse

# - Gazebo loads warehouse file
# - robot_state_publisher publishes fixed transforms between parts
# - Adds TurtleBot model and starts the ROS 2 to Gazebo bridges
# - robot_localization turns wheel speed and gyro into the robot's pose in odom

# Run command:
#   ros2 launch inspector_bringup warehouse.launch.py

# To drive from second terminal:
#   ros2 run teleop_twist_keyboard teleop_twist_keyboard

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml


# inspector_bringup share folder and a launch condition -> one spawner per box in config/stock.yaml
def box_spawners(bringup_dir, condition):
    slots = yaml.safe_load(Path(bringup_dir, 'config', 'box_slots.yaml').read_text())
    stock = yaml.safe_load(Path(bringup_dir, 'config', 'stock.yaml').read_text())
    model = os.path.join(bringup_dir, 'urdf', 'box.sdf.xacro')
    spawners = []
    for index, box in enumerate(stock['boxes']):
        x, y, z = slots[box['station']][box['slot']]
        spawners.append(Node(
            package='ros_gz_sim',
            executable='create',
            output='screen',
            arguments=['-name', f"box_{index}_{box['colour']}",
                       '-string', Command(['xacro ', model, ' colour:=', box['colour']]),
                       '-x', str(x), '-y', str(y), '-z', str(z)],
            condition=condition,
        ))
    return spawners


def generate_launch_description():
    bringup_dir = get_package_share_directory('inspector_bringup')
    tb3_sim_dir = get_package_share_directory('nav2_minimal_tb3_sim')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')
    rviz = LaunchConfiguration('rviz')
    arm = LaunchConfiguration('arm')
    ekf = LaunchConfiguration('ekf')

    # Launch arguments
    args = [
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(bringup_dir, 'worlds', 'warehouse.sdf'),
            description='Full path to worlds sdf file',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='true = simulation run on server only (no 3D window)',
        ),
        DeclareLaunchArgument('rviz', default_value='false', description='Open RViz'),
        DeclareLaunchArgument('arm', default_value='false',
                              description='true = robot carries the arm, and shelves hold boxes'),

        DeclareLaunchArgument('camera', default_value='true',
                              description='false = no inspection camera, which saves computing'),
        DeclareLaunchArgument('ekf', default_value='true',
                              description='false = odometry from the wheels alone, no gyro'),

        # Spawn pose
        DeclareLaunchArgument('x_pose', default_value='-6.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
    ]

    # Gazebo finds marker model by searching GZ_SIM_RESOURCE_PATH
    set_model_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.join(bringup_dir, 'models')
    )

    # Gazebo looks for nav2_minimal_tb3_sim folder on the same path
    set_tb3_mesh_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.dirname(tb3_sim_dir)
    )

    # Same for the arm meshes in open_manipulator_description
    set_arm_mesh_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', [FindPackageShare('open_manipulator_description'), '/..'],
        condition=IfCondition(arm)
    )

    #   -r                    start the simulation running (not paused)
    #   -s                    server only (no GUI)
    #   --headless-rendering  render camera images without display
    gz_args = PythonExpression(
        ['"-r -s --headless-rendering " if "', headless, '" == "true" else "-r "']
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': [gz_args, world],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # URDF describes robot Gazebo spawns but in format ROS tools understand, camera included
    robot_description = ParameterValue(
        Command(['xacro ', os.path.join(bringup_dir, 'urdf', 'inspector_waffle.urdf.xacro'),
                 ' arm:=', arm]),
        value_type=str)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        # use_sim_time: follow Gazebo clock so timestamps line up even when the sim runs slower
        parameters=[{'use_sim_time': True, 'robot_description': robot_description}],
    )

    spawn_tb3 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_sim_dir, 'launch', 'spawn_tb3.launch.py')
        ),
        launch_arguments={
            'x_pose': LaunchConfiguration('x_pose'),
            'y_pose': LaunchConfiguration('y_pose'),
            'z_pose': '0.01',
            'yaw': LaunchConfiguration('yaw'),
            # spawn_tb3 puts this at the end of its xacro command, so arguments can follow the path
            'robot_sdf': [os.path.join(bringup_dir, 'urdf', 'inspector_waffle.sdf.xacro'),
                          ' arm:=', arm, ' ekf:=', ekf],
        }.items(),
    )

    # Runs either way, so that its pose can be compared with that of the wheels
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(bringup_dir, 'config', 'ekf.yaml'),
                    {'use_sim_time': True, 'publish_tf': ParameterValue(ekf, value_type=bool)}],
    )

    # TurtleBot bridge above only covers its own sensors, camera topics are bridged here
    camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='camera_bridge',
        output='screen',
        parameters=[{
            'config_file': os.path.join(bringup_dir, 'config', 'camera_bridge.yaml'),
            'use_sim_time': True,
        }],
        condition=IfCondition(LaunchConfiguration('camera')),
    )

    ground_truth_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ground_truth_bridge',
        output='screen',
        parameters=[{
            'config_file': os.path.join(bringup_dir, 'config', 'ground_truth_bridge.yaml'),
            'use_sim_time': True,
        }],
    )

    # Lazy: Gazebo only renders the wrist camera while something subscribes
    wrist_camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='wrist_camera_bridge',
        output='screen',
        parameters=[{
            'config_file': os.path.join(bringup_dir, 'config', 'wrist_camera_bridge.yaml'),
            'use_sim_time': True,
        }],
        condition=IfCondition(arm),
    )

    # Waits for the controller manager that the Gazebo plugin starts, then loads each controller
    # On a busy computer a controller can take longer to start than the usual limit of 5 s
    arm_controllers = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=['joint_state_broadcaster', 'arm_controller', 'gripper_controller',
                   '--controller-manager-timeout', '120',
                   '--switch-timeout', '120', '--service-call-timeout', '130'],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(arm),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(bringup_dir, 'rviz', 'warehouse.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
        output='screen',
    )

    return LaunchDescription(
        args
        + [
            set_model_path,
            set_tb3_mesh_path,
            set_arm_mesh_path,
            gazebo,
            robot_state_publisher,
            spawn_tb3,
            ekf_node,
            camera_bridge,
            ground_truth_bridge,
            wrist_camera_bridge,
            arm_controllers,
            rviz_node,
        ]
        + box_spawners(bringup_dir, IfCondition(arm))
    )
