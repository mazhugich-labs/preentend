"""Add/remove a scan's fused PCD as the MoveIt planning-scene OctoMap."""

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
            "pcd_octomap_config",
            default_value=os.path.join(share, "config", "pcd_to_moveit_octomap.yaml"),
            description="PCD jobs folder, frame fallback, OctoMap resolution and MoveIt endpoint",
        ),
        Node(
            package="preentend_perception",
            executable="pcd_to_moveit_octomap_service",
            output="screen",
            parameters=[LaunchConfiguration("pcd_octomap_config")],
        ),
    ])
