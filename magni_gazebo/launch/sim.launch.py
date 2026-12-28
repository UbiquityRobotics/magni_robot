#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_magni_description = get_package_share_directory('magni_description')
    pkg_magni_gazebo = get_package_share_directory('magni_gazebo')

    arg_robot_type = DeclareLaunchArgument(
        'robot_type',
        default_value='gen_6_mini',
        choices=['gen_5_silver', 'gen_6_mini', 'gen_6_midi', 'gen_6_microtractor'],
        description='Robot variant to spawn in Gazebo Harmonic',
    )
    arg_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='true')
    arg_gui = DeclareLaunchArgument('gui', default_value='true', description='Start RViz2 automatically')

    world_path = os.path.join(pkg_magni_gazebo, 'worlds', 'empty.world')
    arg_world = DeclareLaunchArgument('world', default_value=world_path, description='Gazebo world file path or name')

    arg_x = DeclareLaunchArgument('x', default_value='0.0')
    arg_y = DeclareLaunchArgument('y', default_value='0.0')
    arg_z = DeclareLaunchArgument('z', default_value='0.05')
    arg_roll = DeclareLaunchArgument('R', default_value='0.0')
    arg_pitch = DeclareLaunchArgument('P', default_value='0.0')
    arg_yaw = DeclareLaunchArgument('Y', default_value='0.0')

    robot_type = LaunchConfiguration('robot_type')
    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    world_file = LaunchConfiguration('world')
    resolved_world_file = PythonExpression([
        "'", world_file, "' if '/' in '", world_file, "' else '",
        os.path.join(pkg_magni_gazebo, 'worlds'), "/' + '", world_file, "'"
    ])

    # Layer 1: Robot Description (robot_state_publisher + /tf_static)
    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_magni_description, 'launch', 'robot_description.launch.py'])
        ),
        launch_arguments={
            'robot_type': robot_type,
            'use_sim_time': use_sim_time,
        }.items(),
    )

    # Ensure Gazebo Harmonic resolves package://magni_description/ even if env hook wasn't sourced
    install_share = os.path.dirname(pkg_magni_description)
    resource_paths = [install_share, pkg_magni_description]
    existing = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    for p in resource_paths:
        if p not in existing.split(':'):
            existing = f'{existing}:{p}' if existing else p
    os.environ['GZ_SIM_RESOURCE_PATH'] = existing

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': ['-r -v4 ', resolved_world_file], 'on_exit_shutdown': 'true'}.items(),
    )

    spawn_model_gazebo_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'magni_robot',
            '-topic', 'robot_description',
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', LaunchConfiguration('z'),
            '-R', LaunchConfiguration('R'),
            '-P', LaunchConfiguration('P'),
            '-Y', LaunchConfiguration('Y'),
            '-allow_renaming', 'false',
        ],
        output='screen',
    )

    gz_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['--ros-args', '-p', f'config_file:={os.path.join(pkg_magni_gazebo, "config", "gz_bridge.yaml")}'],
        output='screen',
    )

    battery_faker = ExecuteProcess(
        cmd=[
            'ros2', 'topic', 'pub',
            '--qos-durability', 'transient_local',
            '/battery_state', 'sensor_msgs/msg/BatteryState',
            "{header: {stamp: {sec: 0, nanosec: 0}, frame_id: ''}, voltage: 0.0, current: 0.0, charge: 0.0, capacity: 0.0, design_capacity: 0.0, percentage: 100.0, power_supply_status: 0, power_supply_health: 0, power_supply_technology: 0, present: false, cell_voltage: [0.0], location: '', serial_number: ''}",
        ],
        output='screen',
    )

    diff_drive_config_file = PythonExpression([
        "'diff_drive_controller_microtractor.yaml' if '", robot_type, "' == 'gen_6_microtractor' "
        "else ('diff_drive_controller_mini.yaml' if '", robot_type, "' == 'gen_6_mini' "
        "else 'diff_drive_controller.yaml')"
    ])
    robot_controllers = PathJoinSubstitution([FindPackageShare('magni_gazebo'), 'config', diff_drive_config_file])

    joint_state_broadcaster_spawner = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['joint_state_broadcaster', '--controller-manager-timeout', '15'],
            )
        ],
    )

    diff_drive_robot_controller_spawner = TimerAction(
        period=15.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'diffbot_base_controller',
                    '--param-file', robot_controllers,
                    '--controller-manager-timeout', '15',
                    '--controller-ros-args', '-r /diffbot_base_controller/cmd_vel:=/cmd_vel',
                ],
                output='screen',
            )
        ],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-d', PathJoinSubstitution([FindPackageShare('magni_gazebo'), 'config', 'robot_config.rviz'])],
        condition=IfCondition(gui),
        output='screen',
    )

    return LaunchDescription([
        arg_robot_type, arg_use_sim_time, arg_gui, arg_world,
        arg_x, arg_y, arg_z, arg_roll, arg_pitch, arg_yaw,
        robot_description_launch,
        gazebo_launch,
        spawn_model_gazebo_node,
        gz_bridge_node,
        joint_state_broadcaster_spawner,
        diff_drive_robot_controller_spawner,
        battery_faker,
        rviz_node,
    ])
