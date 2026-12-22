"""Split the reconstructed exterior mesh into the two robots' working halves."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("preentend_perception")
    return LaunchDescription([
        DeclareLaunchArgument(
            "mesh_segmentation_config",
            default_value=os.path.join(share, "config", "mesh_segmentation.yaml"),
            description="Mesh storage, up direction, and robot side assignment",
        ),
        Node(
            package="preentend_perception",
            executable="mesh_segmentation_service",
            output="screen",
            parameters=[LaunchConfiguration("mesh_segmentation_config")],
        ),
    ])
