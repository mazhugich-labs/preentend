from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('preentend_perception'), 'config', 'scan_split_polygon.yaml'
            ]),
            description='ROS parameter file for the scan split polygon',
        ),
        Node(
            package='preentend_perception',
            executable='scan_split_polygon',
            name='scan_split_polygon',
            parameters=[LaunchConfiguration('config_file')],
            output='screen',
        ),
    ])
