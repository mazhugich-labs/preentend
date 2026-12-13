import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('preentend_perception')
    return LaunchDescription([
        DeclareLaunchArgument('pipeline_config', default_value=os.path.join(share, 'config', 'processing.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='preentend_perception', executable='action_process_scan', output='screen',
             parameters=[{'pipeline_config': LaunchConfiguration('pipeline_config'),
                          'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}]),
    ])
