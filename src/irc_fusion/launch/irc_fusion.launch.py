#!/usr/bin/env python3
"""
irc_fusion/launch/irc_fusion.launch.py

GPS + IMU sensor fusion launch for IRC autonomous rover.

Starts:
  1. Reach M2 GPS driver  (nmea_serial_driver  → /fix)
  2. MAVROS               (Cube Orange+ EKF3   → /mavros/imu/data)
  3. navsat_transform_node (/fix + IMU yaw      → odometry/gps)
  4. ekf_filter_node      (odometry/gps + IMU   → odometry/filtered + TF)
  5. Static TFs           (map→odom, base_link→gps_link)

NOTE: The goal-entry node (gps_utm wgs84_to_utm) must be run SEPARATELY
      in its own terminal AFTER this launch:
        ros2 run gps_utm wgs84_to_utm

Serial ports:
  gps_port   default /dev/ttyACM0   Reach M2 NMEA
  cube_port  default /dev/ttyACM1   Cube Orange+ MAVLink
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # ----------------------------------------------------------------
    # Launch arguments
    # ----------------------------------------------------------------

    declare_gps_port = DeclareLaunchArgument(
        'gps_port',
        default_value='/dev/ttyACM0',
        description='Serial port for Reach M2 NMEA data',
    )

    declare_cube_port = DeclareLaunchArgument(
        'cube_port',
        default_value='/dev/ttyACM1',
        description='Serial port for Cube Orange+ MAVLink',
    )

    declare_gps_baud = DeclareLaunchArgument(
        'gps_baud',
        default_value='115200',
        description='Baud rate for Reach M2 serial connection',
    )

    gps_port  = LaunchConfiguration('gps_port')
    cube_port = LaunchConfiguration('cube_port')
    gps_baud  = LaunchConfiguration('gps_baud')

    pkg_irc_fusion = FindPackageShare('irc_fusion')

    # ----------------------------------------------------------------
    # 1. Reach M2 GPS driver
    #    Publishes: /fix  (sensor_msgs/NavSatFix, frame_id: gps_link)
    #
    #    NMEA parse warnings ("invalid literal for int") are NORMAL when
    #    the GPS has not yet acquired a fix (empty fields in GSA/GSV
    #    sentences). /fix will start publishing once outdoors with sky view.
    # ----------------------------------------------------------------
    gps_driver = Node(
        package='nmea_navsat_driver',
        executable='nmea_serial_driver',
        name='nmea_serial_driver',
        output='screen',
        parameters=[{
            'port':     gps_port,
            'baud':     gps_baud,
            'frame_id': 'gps_link',
            # Only parse GGA+RMC — reduces parse warnings from GSA/GSV
            'use_RMC':  False,
        }],
    )

    # ----------------------------------------------------------------
    # 2. MAVROS — Cube Orange+ (ArduPilot EKF3)
    #
    #    /mavros/imu/data orientation comes from the ATTITUDE MAVLink
    #    message, which IS the ArduPilot EKF3 fused output.
    #    The "Raw IMU message used" warning is informational only —
    #    it refers to the acceleration source, not the orientation.
    # ----------------------------------------------------------------
    mavros_node = Node(
        package='mavros',
        executable='mavros_node',
        name='mavros',
        output='screen',
        parameters=[
            PathJoinSubstitution([pkg_irc_fusion, 'config', 'mavros.yaml']),
            {
                'fcu_url':             [cube_port, ':921600'],
                'gcs_url':             '',
                'target_system_id':    1,
                'target_component_id': 1,
                'fcu_protocol':        'v2.0',
                # Only deny plugins that definitely don't exist in APM builds
                'plugin_denylist': [
                    'actuator_control',
                    'ftp',
                    'altitude',
                ],
            },
        ],
    )

    # ----------------------------------------------------------------
    # 3. navsat_transform_node
    #    Converts /fix (WGS84) → odometry/gps (ENU local Cartesian metres)
    # ----------------------------------------------------------------
    navsat_transform = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform_node',
        output='screen',
        parameters=[
            PathJoinSubstitution([pkg_irc_fusion, 'config', 'navsat_transform.yaml']),
        ],
        remappings=[
            ('imu/data',          '/mavros/imu/data'),
            ('gps/fix',           '/fix'),
            ('odometry/filtered', 'odometry/filtered'),
            ('odometry/gps',      'odometry/gps'),
        ],
    )

    # ----------------------------------------------------------------
    # 4. EKF filter node
    #    Fuses odometry/gps + /mavros/imu/data → odometry/filtered + TF
    # ----------------------------------------------------------------
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            PathJoinSubstitution([pkg_irc_fusion, 'config', 'ekf.yaml']),
        ],
        remappings=[
            ('odometry/filtered', 'odometry/filtered'),
        ],
    )

    # ----------------------------------------------------------------
    # 5a. Static TF: map → odom  (identity)
    #     New-style arguments: --frame-id / --child-frame-id
    # ----------------------------------------------------------------
    static_map_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_map_to_odom',
        arguments=[
            '--frame-id',       'map',
            '--child-frame-id', 'odom',
        ],
    )

    # ----------------------------------------------------------------
    # 5b. Static TF: base_link → gps_link
    #     Adjust x/y/z if the Reach M2 antenna is offset from rover centre.
    # ----------------------------------------------------------------
    static_base_gps = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_base_to_gps',
        arguments=[
            '--frame-id',       'base_link',
            '--child-frame-id', 'gps_link',
        ],
    )

    return LaunchDescription([
        declare_gps_port,
        declare_cube_port,
        declare_gps_baud,
        gps_driver,
        mavros_node,
        navsat_transform,
        ekf_node,
        static_map_odom,
        static_base_gps,
    ])
