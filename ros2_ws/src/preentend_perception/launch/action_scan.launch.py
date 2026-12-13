import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("preentend_perception")
    sim_time = {
        "use_sim_time": ParameterValue(
            LaunchConfiguration("use_sim_time"), value_type=bool
        )
    }
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file", default_value=os.path.join(share, "config", "scan.yaml")
            ),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("processing_config", default_value=os.path.join(share, "config", "processing.yaml")),
            DeclareLaunchArgument("post_processing_enabled", default_value="true", choices=["true", "false"]),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(share, "launch", "action_process_scan.launch.py")),
                launch_arguments={
                    "pipeline_config": LaunchConfiguration("processing_config"),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                }.items(),
            ),
            Node(
                package="preentend_perception",
                executable="service_point_cloud_avg",
                output="screen",
                parameters=[sim_time],
            ),
            Node(
                package="preentend_perception",
                executable="service_point_cloud_fuse",
                output="screen",
                parameters=[sim_time, {"tf_cache_seconds": 600.0}],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    share, "launch", "self_filter.launch.py")),
                launch_arguments={
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "config_file": LaunchConfiguration("config_file"),
                }.items(),
            ),
            Node(
                package="preentend_perception",
                executable="service_bbox_approx",
                output="screen",
                parameters=[sim_time],
            ),
            Node(
                package="preentend_perception",
                executable="service_collision_voxels",
                output="screen",
                parameters=[sim_time],
            ),
            Node(
                package="preentend_perception",
                executable="action_scan",
                output="screen",
                parameters=[
                    sim_time,
                    {"config_file": LaunchConfiguration("config_file")},
                    {"post_processing_enabled": ParameterValue(
                        LaunchConfiguration("post_processing_enabled"), value_type=bool)},
                ],
            ),
        ]
    )
