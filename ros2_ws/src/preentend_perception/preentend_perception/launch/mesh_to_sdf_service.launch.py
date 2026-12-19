"""Convert a scan's mesh.ply into an OpenVDB signed distance field."""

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
            "sdf_config",
            default_value=os.path.join(share, "config", "mesh_to_sdf.yaml"),
            description="Mesh-to-SDF storage folder, voxel size, and narrow-band widths",
        ),
        Node(
            package="preentend_perception",
            executable="mesh_to_sdf_service",
            output="screen",
            parameters=[LaunchConfiguration("sdf_config")],
        ),
    ])
