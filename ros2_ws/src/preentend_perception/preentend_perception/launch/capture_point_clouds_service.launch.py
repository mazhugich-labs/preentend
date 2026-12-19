"""Capture fresh clouds from both cameras as PCD files in a common frame."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("preentend_perception")
    return LaunchDescription([
        DeclareLaunchArgument(
            "capture_config",
            default_value=os.path.join(share, "config", "capture_point_clouds.yaml"),
        ),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        Node(
            package="preentend_perception",
            executable="capture_point_clouds_service",
            output="screen",
            parameters=[LaunchConfiguration("capture_config"), {
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool),
            }],
        ),
    ])
