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
                FindPackageShare('preentend_perception'), 'config', 'snapshot_postprocessor.yaml'
            ]),
            description='ROS parameter file for the snapshot postprocessor',
        ),
        Node(
            package='preentend_perception',
            executable='snapshot_postprocessor',
            name='snapshot_postprocessor',
            parameters=[LaunchConfiguration('config_file')],
            output='screen',
        ),
    ])
