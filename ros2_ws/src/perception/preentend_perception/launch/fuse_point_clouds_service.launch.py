"""Fuse the captured PCD files of a scan and voxel-downsample them."""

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
            "fuse_config",
            default_value=os.path.join(share, "config", "fuse_point_clouds.yaml"),
        ),
        Node(
            package="preentend_perception",
            executable="fuse_point_clouds_service",
            output="screen",
            parameters=[LaunchConfiguration("fuse_config")],
        ),
    ])
