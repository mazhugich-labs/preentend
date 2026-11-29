from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration('config_file')
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('preentend_perception'), 'config', 'pc2_preprocessor.yaml'
            ]),
            description='ROS parameter file for the point cloud preprocessor',
        ),
        Node(
            package='preentend_perception',
            executable='pc2_preprocessor',
            name='pc2_preprocessor',
            parameters=[config],
            output='screen',
        ),
    ])
