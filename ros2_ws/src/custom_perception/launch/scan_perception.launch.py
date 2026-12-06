"""Start the scan coordinator and processing server."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = LaunchConfiguration("params_file")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file", description="Path to scan node parameters YAML"
            ),
            Node(
                package="custom_perception",
                executable="scan_processing_server",
                name="scan_processing_server",
                parameters=[params],
                output="screen",
            ),
            Node(
                package="custom_perception",
                executable="scan_coordinator",
                name="scan_coordinator",
                parameters=[params],
                output="screen",
            ),
        ]
    )
