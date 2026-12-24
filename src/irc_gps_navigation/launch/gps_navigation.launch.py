#!/usr/bin/env python3
"""Master launch file for QBotix Ares Stage 1 GPS + Pixhawk autonomous navigation."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    declare_gps_port = DeclareLaunchArgument('gps_port', default_value='/dev/ttyACM0')
    declare_gps_baud = DeclareLaunchArgument('gps_baud', default_value='115200')
    declare_cube_port = DeclareLaunchArgument('cube_port', default_value='/dev/ttyACM1')
    declare_cube_baud = DeclareLaunchArgument('cube_baud', default_value='921600')
    declare_esp32_port = DeclareLaunchArgument('esp32_port', default_value='/dev/ttyUSB0')
    declare_esp32_baud = DeclareLaunchArgument('esp32_baud', default_value='115200')
    declare_dry_run = DeclareLaunchArgument('dry_run', default_value='false')
    declare_enable_motors = DeclareLaunchArgument('enable_motors', default_value='true')
    declare_use_rviz = DeclareLaunchArgument('use_rviz', default_value='false')
    declare_goal_tol = DeclareLaunchArgument('goal_tolerance', default_value='2.0')
    declare_min_qual = DeclareLaunchArgument('min_gps_quality', default_value='SINGLE_FIX')
    declare_max_cov = DeclareLaunchArgument('max_position_covariance', default_value='0.0')
    declare_gps_grace = DeclareLaunchArgument('gps_dropout_grace_sec', default_value='3.0')
    declare_start_sensors = DeclareLaunchArgument('start_sensors', default_value='true')

    pkg_nav = FindPackageShare('irc_gps_navigation')
    pkg_fusion = FindPackageShare('irc_fusion')
    pkg_desc = FindPackageShare('cac_rover_description')

    urdf_path = PathJoinSubstitution([pkg_desc, 'urdf', 'cac_rover.urdf'])
    robot_description = ParameterValue(Command(['cat ', urdf_path]), value_type=str)

    fusion_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_fusion, 'launch', 'irc_fusion.launch.py'])
        ),
        condition=IfCondition(LaunchConfiguration('start_sensors')),
        launch_arguments={
            'gps_port': LaunchConfiguration('gps_port'),
            'gps_baud': LaunchConfiguration('gps_baud'),
            'cube_port': LaunchConfiguration('cube_port'),
            'cube_baud': LaunchConfiguration('cube_baud'),
            'start_robot_state_publisher': 'false',
        }.items(),
    )

    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    joint_state_pub = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    nav_node = Node(
        package='irc_gps_navigation',
        executable='navigation_controller',
        name='navigation_controller',
        output='screen',
        parameters=[
            PathJoinSubstitution([pkg_nav, 'config', 'navigation.yaml']),
            PathJoinSubstitution([pkg_nav, 'config', 'localization.yaml']),
            {
                'dry_run': LaunchConfiguration('dry_run'),
                'goal_tolerance': LaunchConfiguration('goal_tolerance'),
                'min_gps_quality': LaunchConfiguration('min_gps_quality'),
                'max_position_covariance': LaunchConfiguration('max_position_covariance'),
                'gps_dropout_grace_sec': LaunchConfiguration('gps_dropout_grace_sec'),
            },
        ],
    )

    serial_bridge_node = Node(
        package='irc_gps_navigation',
        executable='serial_bridge',
        name='serial_bridge',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_motors')),
        parameters=[
            PathJoinSubstitution([pkg_nav, 'config', 'serial.yaml']),
            {
                'esp32_port': LaunchConfiguration('esp32_port'),
                'esp32_baud': LaunchConfiguration('esp32_baud'),
                'dry_run': LaunchConfiguration('dry_run'),
            },
        ],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        arguments=['-d', PathJoinSubstitution([pkg_nav, 'rviz', 'navigation.rviz'])],
    )

    return LaunchDescription([
        declare_gps_port,
        declare_gps_baud,
        declare_cube_port,
        declare_cube_baud,
        declare_esp32_port,
        declare_esp32_baud,
        declare_dry_run,
        declare_enable_motors,
        declare_use_rviz,
        declare_goal_tol,
        declare_min_qual,
        declare_max_cov,
        declare_gps_grace,
        declare_start_sensors,
        fusion_launch,
        robot_state_pub,
        joint_state_pub,
        nav_node,
        serial_bridge_node,
        rviz_node,
    ])
