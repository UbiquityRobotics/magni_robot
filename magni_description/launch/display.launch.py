from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_magni_description = FindPackageShare('magni_description')

    robot_type_arg = DeclareLaunchArgument(
        'robot_type',
        default_value='gen_6_mini',
        choices=['gen_5_silver', 'gen_6_mini', 'gen_6_midi', 'gen_6_microtractor'],
        description='Robot variant to visualize in RViz2',
    )
    lidar_ext_arg = DeclareLaunchArgument('lidar_extrinsics_file', default_value='')
    camera_ext_arg = DeclareLaunchArgument('camera_extrinsics_file', default_value='')
    gps_ext_arg = DeclareLaunchArgument('gps_extrinsics_file', default_value='')

    robot_desc_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_magni_description, 'launch', 'magni_description.launch.py'])
        ),
        launch_arguments={
            'robot_type': LaunchConfiguration('robot_type'),
            'use_sim_time': 'false',
            'lidar_extrinsics_file': LaunchConfiguration('lidar_extrinsics_file'),
            'camera_extrinsics_file': LaunchConfiguration('camera_extrinsics_file'),
            'gps_extrinsics_file': LaunchConfiguration('gps_extrinsics_file'),
        }.items(),
    )

    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', PathJoinSubstitution([pkg_magni_description, 'config', 'urdf.rviz'])],
    )

    return LaunchDescription([
        robot_type_arg,
        lidar_ext_arg,
        camera_ext_arg,
        gps_ext_arg,
        robot_desc_launch,
        joint_state_publisher_gui,
        rviz_node,
    ])
