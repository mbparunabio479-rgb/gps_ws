from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # Locate the URDF file
    urdf_file = PathJoinSubstitution([
        FindPackageShare('cac_rover_description'),
        'urdf',
        'cac_rover.urdf'
    ])

    # Read the URDF and pass it as robot_description
    robot_description = ParameterValue(
        Command(['cat ', urdf_file]),
        value_type=str
    )

    # Locate RViz configuration
    rviz_file = PathJoinSubstitution([
        FindPackageShare('cac_rover_description'),
        'rviz',
        'rover.rviz'
    ])

    return LaunchDescription([

        # Joint State Publisher GUI
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            parameters=[{
                'robot_description': robot_description
            }],
            output='screen'
        ),

        # Robot State Publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description
            }],
            output='screen'
        ),

        # RViz2
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_file],
            output='screen'
        )

    ])
