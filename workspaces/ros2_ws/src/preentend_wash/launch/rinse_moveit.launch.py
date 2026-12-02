"""Offline MoveIt instance for planning the two rinse arms together."""
from copy import deepcopy
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackagePrefix
from moveit_configs_utils import MoveItConfigsBuilder

from preentend_wash.rinse_kinematics import joint_limits


def reserve_joint_travel(config):
    robot = ET.fromstring(config.robot_description["robot_description"])
    limits = config.joint_limits["robot_description_planning"]["joint_limits"]
    for joint in robot.findall("joint"):
        kind = joint.attrib["type"]
        if kind in ("prismatic", "revolute"):
            name = joint.attrib["name"]
            lower, upper = joint_limits(joint)
            limits.setdefault(name, {}).update(
                has_position_limits=True,
                min_position=lower,
                max_position=upper,
            )


def generate_launch_description():
    config = (MoveItConfigsBuilder("preentend", package_name="preentend_moveit_config")
              .planning_pipelines(pipelines=["ompl"]).to_moveit_configs())
    reserve_joint_travel(config)
    key = "robot_description_semantic"
    robot = ET.fromstring(config.robot_description_semantic[key])
    group = ET.SubElement(robot, "group", name="rinse_arms")
    for side in ("left", "right"):
        ET.SubElement(group, "group", name=side + "_arm_tcp")
    config.robot_description_semantic[key] = ET.tostring(robot, encoding="unicode")
    ompl = config.planning_pipelines["ompl"]
    ompl["rinse_arms"] = deepcopy(ompl["left_arm_tcp"])
    ompl["rinse_arms"]["longest_valid_segment_fraction"] = .001
    return LaunchDescription([DeclareLaunchArgument("use_sim_time", default_value="false"), Node(package="moveit_ros_move_group", executable="move_group",
        # Keep the controller plugin mapped while Jazzy destroys its ROS callback groups.
        additional_env={"LD_PRELOAD": [
            PathJoinSubstitution([FindPackagePrefix("moveit_simple_controller_manager"), "lib",
                                  "libmoveit_simple_controller_manager.so"]),
            ":", EnvironmentVariable("LD_PRELOAD", default_value=""),
        ]},
        parameters=[config.to_dict(), {"allow_trajectory_execution": False,
                                        "use_sim_time": LaunchConfiguration("use_sim_time")}],
        output="log")])
