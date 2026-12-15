from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    declare_gps_port = DeclareLaunchArgument(
        'gps_port',
        default_value='/dev/ttyACM0',
        description='Serial port for Emlid Reach M+ NMEA stream',
    )
    declare_gps_baud = DeclareLaunchArgument(
        'gps_baud',
        default_value='115200',
        description='Baud rate for Emlid Reach M+ serial port',
    )
    declare_frame_id = DeclareLaunchArgument(
        'frame_id',
        default_value='gps_link',
        description='TF frame_id for GPS NavSatFix messages',
    )

    gps_config = PathJoinSubstitution([
        FindPackageShare('emlid_gps'),
        'config',
        'gps.yaml',
    ])

    gps_driver = Node(
        package='emlid_gps',
        executable='emlid_nmea_driver',
        name='nmea_navsat_driver',
        output='screen',
        parameters=[
            gps_config,
            {
                'port': LaunchConfiguration('gps_port'),
                'baud': LaunchConfiguration('gps_baud'),
                'frame_id': LaunchConfiguration('frame_id'),
            },
        ],
    )

    return LaunchDescription([
        declare_gps_port,
        declare_gps_baud,
        declare_frame_id,
        gps_driver,
    ])
