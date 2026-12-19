"""Run box containment followed by robot self-filtering for both depth cameras."""

import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _expand_robot(value, robot):
    if isinstance(value, dict):
        return {key.replace("{robot}", robot): _expand_robot(item, robot)
                for key, item in value.items()}
    if isinstance(value, list):
        return [_expand_robot(item, robot) for item in value]
    if isinstance(value, str):
        return value.replace("{robot}", robot)
    return value


def _launch_filters(context):
    config_path = LaunchConfiguration("filter_config").perform(context)
    with open(config_path, encoding="utf-8") as config_file:
        config = yaml.safe_load(config_file)
    try:
        shared_parameters = config["/**"]["ros__parameters"]
    except (KeyError, TypeError) as error:
        raise RuntimeError(
            f"{config_path}: shared self-filter config must define '/**: ros__parameters:'"
        ) from error
    if not isinstance(shared_parameters, dict):
        raise RuntimeError(f"{config_path}: ros__parameters must be a mapping")

    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", LaunchConfiguration("description_file")]),
        value_type=str,
    )
    sim_time = {"use_sim_time": ParameterValue(
        LaunchConfiguration("use_sim_time"), value_type=bool)}

    filters = []
    for robot in ("robot_1", "robot_2"):
        filters.extend([
            Node(
                package="preentend_perception",
                executable="box_containment_filter",
                name=f"{robot}_box_containment_filter",
                output="screen",
                parameters=[
                    LaunchConfiguration("box_filter_config"),
                    sim_time,
                    {"publish_box_edges": robot == "robot_1"},
                ],
                remappings=[
                    ("cloud_in", f"/camera/{robot}/depth/points"),
                    ("cloud_out", f"/camera/{robot}/depth/points/box_filtered"),
                    ("box_edges", "/perception/box_edges"),
                ],
            ),
            Node(
                package="robot_self_filter",
                executable="self_filter",
                name=f"{robot}_self_filter",
                output="screen",
                parameters=[
                    _expand_robot(shared_parameters, robot),
                    {"robot_description": robot_description,
                     "sensor_frame": f"{robot}_camera_depth_frame"},
                    sim_time,
                ],
                remappings=[
                    ("/cloud_in", f"/camera/{robot}/depth/points/box_filtered"),
                    ("cloud_out", f"/camera/{robot}/depth/points/self_filtered"),
                    ("collision_shapes", f"/perception/{robot}/collision_shapes"),
                ],
            ),
        ])

    return filters


def generate_launch_description():
    perception_share = get_package_share_directory("preentend_perception")
    description_share = get_package_share_directory("preentend_description")
    return LaunchDescription([
        DeclareLaunchArgument(
            "filter_config",
            default_value=os.path.join(perception_share, "config", "robot_self_filter.yaml"),
            description="Shared robot self-filter parameter file",
        ),
        DeclareLaunchArgument(
            "box_filter_config",
            default_value=os.path.join(perception_share, "config", "box_containment_filter.yaml"),
            description="Shared box containment parameter file",
        ),
        DeclareLaunchArgument(
            "description_file",
            default_value=os.path.join(description_share, "urdf", "preentend.urdf.xacro"),
            description="Robot description xacro used to load collision geometry",
        ),
        DeclareLaunchArgument(
            "use_sim_time", default_value="true", description="Use the simulation clock"
        ),
        OpaqueFunction(function=_launch_filters),
    ])
