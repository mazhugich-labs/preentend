"""Plan boundary and intermediate fan-plane surface paths for both robots."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('preentend_planning')
    return LaunchDescription([
        DeclareLaunchArgument('plane_slice_plan_wash_config', default_value=os.path.join(
            share, 'config', 'plane_slice_plan_wash.yaml'),
            description='Offsets, sampling, preparation endpoint, storage and marker settings'),
        Node(package='preentend_planning', executable='plane_slice_plan_wash_service',
             output='screen', parameters=[LaunchConfiguration('plane_slice_plan_wash_config')]),
    ])
