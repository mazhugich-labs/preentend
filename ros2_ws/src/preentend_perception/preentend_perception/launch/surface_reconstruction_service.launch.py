"""Run the complete point-cloud-to-mesh pipeline in one independent process."""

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
            "surface_reconstruction_config",
            default_value=os.path.join(share, "config", "surface_reconstruction.yaml"),
            description="Independent morphology, SDF, smoothing, meshing, and storage settings",
        ),
        Node(
            package="preentend_perception",
            executable="surface_reconstruction_service",
            output="screen",
            parameters=[LaunchConfiguration("surface_reconstruction_config")],
        ),
    ])
