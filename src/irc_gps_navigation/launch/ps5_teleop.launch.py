#!/usr/bin/env python3
"""Launch PS5 teleop -> ESP32 serial bridge.

Supports:
  - Single PC: all 3 nodes enabled (default)
  - Split Joy->Orin:
      Laptop: start_teleop:=false start_serial:=false  (publishes /joy)
      Orin:   start_joy:=false esp32_port:=...         (subscribes /joy -> /cmd_vel -> ESP32)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    declare_esp32_port = DeclareLaunchArgument('esp32_port', default_value='/dev/ttyUSB0')
    declare_esp32_baud = DeclareLaunchArgument('esp32_baud', default_value='115200')
    declare_joy_dev = DeclareLaunchArgument('joy_dev', default_value='/dev/input/js0')
    declare_start_joy = DeclareLaunchArgument(
        'start_joy',
        default_value='true',
        description='Run joy_node (publishes /joy)',
    )
    declare_start_teleop = DeclareLaunchArgument(
        'start_teleop',
        default_value='true',
        description='Run teleop_twist_joy_node (subscribes /joy -> publishes /cmd_vel)',
    )
    declare_start_serial = DeclareLaunchArgument(
        'start_serial',
        default_value='true',
        description='Run serial_bridge (subscribes /cmd_vel -> ESP32 serial)',
    )

    pkg_nav = FindPackageShare('irc_gps_navigation')

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('start_joy')),
        parameters=[{
            'device_id': 0,
            'deadzone': 0.08,
            'autorepeat_rate': 20.0,
        }],
    )

    teleop_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('start_teleop')),
        parameters=[
            PathJoinSubstitution([pkg_nav, 'config', 'ps5_teleop.yaml']),
        ],
    )

    serial_bridge_node = Node(
        package='irc_gps_navigation',
        executable='serial_bridge',
        name='serial_bridge',
        output='screen',
        condition=IfCondition(LaunchConfiguration('start_serial')),
        parameters=[
            PathJoinSubstitution([pkg_nav, 'config', 'serial.yaml']),
            {
                'esp32_port': LaunchConfiguration('esp32_port'),
                'esp32_baud': LaunchConfiguration('esp32_baud'),
                'teleop_passthrough': True,
                'dry_run': False,
            },
        ],
    )

    return LaunchDescription([
        declare_esp32_port,
        declare_esp32_baud,
        declare_joy_dev,
        declare_start_joy,
        declare_start_teleop,
        declare_start_serial,
        joy_node,
        teleop_node,
        serial_bridge_node,
    ])
