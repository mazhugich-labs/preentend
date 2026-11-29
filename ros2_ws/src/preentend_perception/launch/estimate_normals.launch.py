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
                FindPackageShare('preentend_perception'), 'config', 'estimate_normals.yaml'
            ]),
            description='ROS parameter file for normal estimation',
        ),
        Node(
            package='preentend_perception',
            executable='estimate_normals',
            name='estimate_normals',
            parameters=[LaunchConfiguration('config_file')],
            output='screen',
        ),
    ])
