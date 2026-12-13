import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("preentend_bringup")
    moveit_share = get_package_share_directory("preentend_moveit_config")
    gazebo_share = get_package_share_directory("preentend_gazebo")
    description_share = get_package_share_directory("preentend_description")
    perception_share = get_package_share_directory("preentend_perception")
    planner_share = get_package_share_directory("preentend_planner")
    wash_share = get_package_share_directory("preentend_wash")
    controllers_file = os.path.join(moveit_share, "config", "ros2_controllers.yaml")
    moveit_config = (
        MoveItConfigsBuilder("preentend_urdf", package_name="preentend_moveit_config")
        .robot_description(
            file_path="config/preentend.urdf.xacro",
            mappings={
                "controllers_file": controllers_file,
                "initial_positions_file": os.path.join(
                    moveit_share, "config", "initial_positions.yaml"
                ),
            },
        )
        .robot_description_semantic(file_path="config/preentend.srdf")
        .joint_limits(file_path=str("config/joint_limits.yaml"))
        .planning_pipelines(pipelines=["ompl"])
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
     #    .sensors_3d(file_path="config/sensors_3d.yaml")
        .to_moveit_configs()
    )
    # Do not auto-load stale installed sensor configs when no sensor is configured.
    moveit_config.sensors_3d = {}
    headless = LaunchConfiguration("headless")
    gz_launch = PythonLaunchDescriptionSource(
        os.path.join(
            get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
        )
    )
    world = os.path.join(gazebo_share, "config", "world.sdf")
    sim_time = {"use_sim_time": True}

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "headless", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "scan_config",
                default_value=os.path.join(perception_share, "config", "scan.yaml"),
            ),
            DeclareLaunchArgument(
                "processing_config",
                default_value=os.path.join(perception_share, "config", "processing.yaml"),
            ),
            DeclareLaunchArgument("post_processing_enabled", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument("planning_config", default_value=os.path.join(planner_share, "config", "vehicle_programs.yaml")),
            DeclareLaunchArgument("planning_program", default_value=""),
            DeclareLaunchArgument("wash_config",default_value=os.path.join(wash_share,"config","wash.yaml")),
            Node(package="preentend_wash",executable="action_build_wash_trajectory",output="screen",
                 parameters=[moveit_config.to_dict(),LaunchConfiguration("wash_config"),sim_time]),
            Node(package="preentend_wash",executable="action_wash",output="screen",
                 parameters=[LaunchConfiguration("wash_config"),sim_time]),
            GroupAction(actions=[IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(planner_share, "launch", "surface_planner.launch.py")),
                launch_arguments={
                    "config_file": LaunchConfiguration("planning_config"),
                    "use_sim_time": "true",
                }.items(),
            )]),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(perception_share, "launch", "action_scan.launch.py")
                ),
                launch_arguments={
                    "config_file": LaunchConfiguration("scan_config"),
                    "processing_config": LaunchConfiguration("processing_config"),
                    "post_processing_enabled": LaunchConfiguration("post_processing_enabled"),
                    "use_sim_time": "true",
                }.items(),
            ),
            AppendEnvironmentVariable(
                "GZ_SIM_RESOURCE_PATH", os.path.dirname(description_share)
            ),
            IncludeLaunchDescription(
                gz_launch,
                launch_arguments={"gz_args": "-r -s " + world}.items(),
                condition=IfCondition(headless),
            ),
            IncludeLaunchDescription(
                gz_launch,
                launch_arguments={"gz_args": "-r " + world}.items(),
                condition=UnlessCondition(headless),
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                output="screen",
                parameters=[
                    {
                        "config_file": os.path.join(
                            gazebo_share, "config", "bridge.yaml"
                        )
                    },
                    sim_time,
                ],
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[moveit_config.robot_description, sim_time],
            ),
            Node(
                package="ros_gz_sim",
                executable="create",
                output="screen",
                arguments=["-name", "preentend", "-topic", "robot_description"],
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                output="screen",
                arguments=[
                    "joint_state_broadcaster",
                    "--controller-manager",
                    "/controller_manager",
                ],
            ),
            *[
                Node(
                    package="controller_manager",
                    executable="spawner",
                    output="screen",
                    arguments=[
                        name,
                        "--inactive",
                        "--controller-manager",
                        "/controller_manager",
                    ],
                )
                for name in (
                    "robot_1_controller",
                    "robot_2_controller",
                    "preentend_controller",
                )
            ],
            Node(
                package="moveit_ros_move_group",
                executable="move_group",
                output="screen",
                parameters=[moveit_config.to_dict(), sim_time],
            ),
            Node(
                package="preentend_bringup",
                executable="control_panel",
                output="screen",
                parameters=[sim_time, {
                    "scan_config_file": LaunchConfiguration("scan_config"),
                    "planning_program": ParameterValue(LaunchConfiguration("planning_program"), value_type=str),
                }],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                output="screen",
                arguments=["-d", f"{share}/config/config.rviz"],
                parameters=[moveit_config.to_dict(), sim_time],
            ),
        ]
    )
