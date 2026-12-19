"""Reconstruct mesh.ply from fused.pcd using the selected algorithm plugin."""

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
            "reconstruction_config",
            default_value=os.path.join(share, "config", "reconstruct_surface.yaml"),
        ),
        Node(
            package="preentend_perception",
            executable="reconstruct_surface_service",
            output="screen",
            parameters=[LaunchConfiguration("reconstruction_config")],
        ),
    ])
