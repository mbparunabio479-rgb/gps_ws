from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    gps_driver = Node(
        package='nmea_navsat_driver',
        executable='nmea_serial_driver',
        name='nmea_serial_driver',
        output='screen',
        parameters=[
            {
                'port': '/dev/ttyACM0',
                'baud': 115200,
                'frame_id': 'gps_link',
            }
        ]
    )

    return LaunchDescription([
        gps_driver
    ])
