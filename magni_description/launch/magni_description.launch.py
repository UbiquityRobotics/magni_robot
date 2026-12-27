from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_magni_description = get_package_share_directory('magni_description')

    declared_args = [
        DeclareLaunchArgument(
            'robot_type',
            default_value='gen_6_mini',
            choices=['gen_5_silver', 'gen_6_mini', 'gen_6_midi', 'gen_6_microtractor'],
            description='Robot variant to launch',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            choices=['true', 'false'],
            description='Use simulation time and enable Gazebo Harmonic URDF plugins',
        ),
        DeclareLaunchArgument('sonars_installed', default_value='true'),
        DeclareLaunchArgument('shell_installed', default_value='false'),
        DeclareLaunchArgument('tower_installed', default_value='false'),
        DeclareLaunchArgument('lidar_extrinsics_file', default_value=''),
        DeclareLaunchArgument('camera_extrinsics_file', default_value=''),
        DeclareLaunchArgument('gps_extrinsics_file', default_value=''),
        DeclareLaunchArgument('camera_installed', default_value='true'),
        DeclareLaunchArgument('gps_installed', default_value='none'),
    ]

    robot_type = LaunchConfiguration('robot_type')
    use_sim_time = LaunchConfiguration('use_sim_time')

    filename_sub = PythonExpression(["'", robot_type, ".urdf.xacro'"])
    xacro_file = PathJoinSubstitution([
        pkg_magni_description,
        'urdf',
        'robots',
        filename_sub,
    ])

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {
                # Force xacro XML to be treated as a plain string (not YAML)
                'robot_description': ParameterValue(
                    Command([
                        'xacro', ' ', xacro_file,
                        ' ', 'use_sim:=', use_sim_time,
                        ' ', 'sonars_installed:=', LaunchConfiguration('sonars_installed'),
                        ' ', 'shell_installed:=', LaunchConfiguration('shell_installed'),
                        ' ', 'tower_installed:=', LaunchConfiguration('tower_installed'),
                        ' ', 'lidar_extrinsics_file:=', LaunchConfiguration('lidar_extrinsics_file'),
                        ' ', 'camera_extrinsics_file:=', LaunchConfiguration('camera_extrinsics_file'),
                        ' ', 'gps_extrinsics_file:=', LaunchConfiguration('gps_extrinsics_file'),
                        ' ', 'camera_installed:=', LaunchConfiguration('camera_installed'),
                        ' ', 'gps_installed:=', LaunchConfiguration('gps_installed'),
                    ]),
                    value_type=str,
                )
            },
        ],
    )

    return LaunchDescription(declared_args + [robot_state_publisher])
