#!/usr/bin/env python3
"""
irc_fusion/launch/irc_fusion.launch.py

GPS + Pixhawk IMU + robot_localization launch for QBotix Ares rover.

Starts:
  1. Emlid NMEA driver         -> /fix, /nmea_sentence, /gps/fix_quality, /gps/rtk_state
  2. MAVROS (Cube Orange+)     -> /mavros/imu/data (frame_id: imu_link)
  3. robot_state_publisher     -> URDF static TFs (base_link -> imu_link, gps_link, chassis, wheels)
  4. navsat_transform_node     -> odometry/gps
  5. ekf_filter_node           -> /odometry/filtered + TF (odom -> base_link)
  6. Static TF                 -> map -> odom
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    declare_gps_port = DeclareLaunchArgument(
        'gps_port',
        default_value='/dev/ttyACM0',
        description='Serial port for Emlid GNSS NMEA stream',
    )
    declare_gps_baud = DeclareLaunchArgument(
        'gps_baud',
        default_value='115200',
        description='Baud rate for Emlid GNSS serial port',
    )
    declare_cube_port = DeclareLaunchArgument(
        'cube_port',
        default_value='/dev/ttyACM1',
        description='Serial port for Pixhawk Cube Orange+ MAVLink',
    )
    declare_cube_baud = DeclareLaunchArgument(
        'cube_baud',
        default_value='921600',
        description='Baud rate for Pixhawk Cube Orange+ MAVLink',
    )
    declare_use_ekf = DeclareLaunchArgument(
        'use_ekf',
        default_value='true',
        description='Whether to launch navsat_transform_node and ekf_filter_node',
    )
    declare_start_rsp = DeclareLaunchArgument(
        'start_robot_state_publisher',
        default_value='true',
        description='Publish rover URDF TFs (including base_link -> imu_link and gps_link)',
    )

    gps_port = LaunchConfiguration('gps_port')
    gps_baud = LaunchConfiguration('gps_baud')
    cube_port = LaunchConfiguration('cube_port')
    cube_baud = LaunchConfiguration('cube_baud')
    use_ekf = LaunchConfiguration('use_ekf')
    start_rsp = LaunchConfiguration('start_robot_state_publisher')

    pkg_irc_fusion = FindPackageShare('irc_fusion')
    pkg_emlid_gps = FindPackageShare('emlid_gps')
    pkg_desc = FindPackageShare('cac_rover_description')

    urdf_path = PathJoinSubstitution([pkg_desc, 'urdf', 'cac_rover.urdf'])
    robot_description = ParameterValue(Command(['cat ', urdf_path]), value_type=str)

    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        condition=IfCondition(start_rsp),
        parameters=[{'robot_description': robot_description}],
    )

    joint_state_pub = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        condition=IfCondition(start_rsp),
        parameters=[{'robot_description': robot_description}],
    )

    gps_driver = Node(
        package='emlid_gps',
        executable='emlid_nmea_driver',
        name='nmea_navsat_driver',
        output='screen',
        parameters=[
            PathJoinSubstitution([pkg_emlid_gps, 'config', 'gps.yaml']),
            {
                'port': gps_port,
                'baud': gps_baud,
                'frame_id': 'gps_link',
                'useRMC': False,
            },
        ],
    )

    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        name='mavros',
        output='screen',
        parameters=[
            PathJoinSubstitution([pkg_irc_fusion, 'config', 'mavros.yaml']),
            {
                'fcu_url': [cube_port, ':', cube_baud],
                'gcs_url': '',
                'target_system_id': 1,
                'target_component_id': 1,
                'fcu_protocol': 'v2.0',
                'plugin_denylist': [
                    'actuator_control',
                    'ftp',
                    'altitude',
                ],
            },
        ],
    )

    navsat_transform = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform_node',
        output='screen',
        condition=IfCondition(use_ekf),
        parameters=[
            PathJoinSubstitution([pkg_irc_fusion, 'config', 'navsat_transform.yaml']),
        ],
        remappings=[
            ('imu/data', '/mavros/imu/data'),
            ('gps/fix', '/fix'),
            ('odometry/filtered', '/odometry/filtered'),
            ('odometry/gps', 'odometry/gps'),
        ],
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        condition=IfCondition(use_ekf),
        parameters=[
            PathJoinSubstitution([pkg_irc_fusion, 'config', 'ekf.yaml']),
        ],
        remappings=[
            ('odometry/filtered', '/odometry/filtered'),
        ],
    )

    static_map_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_map_to_odom',
        arguments=[
            '--frame-id', 'map',
            '--child-frame-id', 'odom',
        ],
    )

    return LaunchDescription([
        declare_gps_port,
        declare_gps_baud,
        declare_cube_port,
        declare_cube_baud,
        declare_use_ekf,
        declare_start_rsp,
        robot_state_pub,
        joint_state_pub,
        gps_driver,
        mavros_node,
        navsat_transform,
        ekf_node,
        static_map_odom,
    ])
