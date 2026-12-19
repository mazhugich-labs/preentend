"""Expose apply/undo services for named collision configurations."""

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
            "collision_configs_file",
            default_value=os.path.join(share, "config", "collision_configs.yaml"),
            description="Named plane configurations for the MoveIt planning scene",
        ),
        DeclareLaunchArgument(
            "apply_planning_scene_service", default_value="/apply_planning_scene",
            description="MoveIt endpoint used by both apply and undo collision config services",
        ),
        DeclareLaunchArgument("service_timeout", default_value="5.0"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        Node(
            package="preentend_perception",
            executable="update_planning_scene_service",
            output="screen",
            parameters=[{
                "collision_configs_file": LaunchConfiguration("collision_configs_file"),
                "apply_planning_scene_service": LaunchConfiguration("apply_planning_scene_service"),
                "service_timeout": ParameterValue(
                    LaunchConfiguration("service_timeout"), value_type=float),
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool),
            }],
        ),
    ])
