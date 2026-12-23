"""Read a scan mesh and expose its planning box and longitudinal plane."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('preentend_planning')
    return LaunchDescription([
        DeclareLaunchArgument('planning_preparation_config', default_value=os.path.join(
            share, 'config', 'trajectory_planning_preparation.yaml')),
        Node(package='preentend_planning', executable='prepare_trajectory_planning_service',
             output='screen', parameters=[LaunchConfiguration('planning_preparation_config')]),
    ])
