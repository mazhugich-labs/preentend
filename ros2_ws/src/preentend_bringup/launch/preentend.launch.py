"""Bring up Preentend in Gazebo with ros2_control, MoveIt, and RViz."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from preentend_bringup.planning_pipelines import compose_planning_pipelines, validate_planner_plugins


def _start_after_success(*actions):
    """Stop bringup if spawning fails instead of starting dependent nodes."""
    def on_exit(event, context):
        if event.returncode != 0:
            reason = f"Bringup process failed with exit code {event.returncode}"
            return [LogInfo(msg=reason), EmitEvent(event=Shutdown(reason=reason))]
        return list(actions)

    return on_exit


def _launch_setup(context):
    bringup_share = get_package_share_directory("preentend_bringup")
    description_share = get_package_share_directory("preentend_description")
    gazebo_share = get_package_share_directory("preentend_gazebo")
    moveit_share = get_package_share_directory("preentend_moveit_config")
    perception_share = get_package_share_directory("preentend_perception")
    planning_share = get_package_share_directory("preentend_planning")
    ros_gz_share = get_package_share_directory("ros_gz_sim")
    orchestrator_share = get_package_share_directory("preentend_orchestrator")
    car_share = get_package_share_directory("car_descriptions")

    planning = compose_planning_pipelines(
        LaunchConfiguration("planning_pipelines").perform(context),
        LaunchConfiguration("planning_config_dir").perform(context),
        LaunchConfiguration("default_planning_pipeline").perform(context),
    )
    validate_planner_plugins(planning)

    # Use the simulation URDF, including the Gazebo controller-manager plugin.
    moveit_config = (
        MoveItConfigsBuilder("preentend", package_name="preentend_moveit_config")
        .robot_description(
            file_path="config/preentend.urdf.xacro",
            mappings={
                "initial_positions_file": os.path.join(
                    moveit_share, "config", "initial_positions.yaml"
                ),
                "controllers_file": os.path.join(
                    moveit_share, "config", "ros2_controllers.yaml"
                ),
            },
        )
        .robot_description_semantic(file_path="config/preentend.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .planning_scene_monitor(
            publish_robot_description=True,
            publish_robot_description_semantic=True,
        )
        .to_moveit_configs()
    )
    # Replace the builder's base pipeline parameters with the composed launch-time set.
    moveit_config.planning_pipelines = planning
    sim_time = {"use_sim_time": True}

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": [
                LaunchConfiguration("gz_args"), ' "', LaunchConfiguration("world"), '"'
            ],
            "on_exit_shutdown": "true",
        }.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[moveit_config.robot_description, sim_time],
    )
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        parameters=[
            {"config_file": os.path.join(gazebo_share, "config", "bridge.yaml")},
            sim_time,
        ],
    )
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=["-name", "preentend", "-topic", "robot_description"],
        parameters=[sim_time],
    )

    # Gazebo owns /controller_manager through gz_ros2_control; do not start a
    # second ros2_control_node. The spawners wait for its services to be ready.
    active_controllers = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=[
            "joint_state_broadcaster", "preentend_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "120",
        ],
    )
    # These controllers share joints with preentend_controller. MoveIt's
    # Ros2ControlManager switches them when planning for an individual robot.
    inactive_controllers = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=[
            "robot_1_controller", "robot_2_controller", "--inactive",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "120",
        ],
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(), sim_time],
    )
    point_cloud_filters = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(perception_share, "launch", "point_cloud_filter.launch.py")
        ),
        launch_arguments={"use_sim_time": "true"}.items(),
    )
    update_planning_scene = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(perception_share, "launch", "update_planning_scene_service.launch.py")
        ),
        launch_arguments={"use_sim_time": "true"}.items(),
    )
    capture_point_clouds = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(perception_share, "launch", "capture_point_clouds_service.launch.py")
        ),
        launch_arguments={
            "use_sim_time": "true",
            "capture_config": LaunchConfiguration("capture_config"),
        }.items(),
    )
    fuse_point_clouds = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(perception_share, "launch", "fuse_point_clouds_service.launch.py")
        ),
        launch_arguments={"fuse_config": LaunchConfiguration("fuse_config")}.items(),
    )
    surface_reconstruction = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(perception_share, "launch", "surface_reconstruction_service.launch.py")
        ),
        launch_arguments={"surface_reconstruction_config": LaunchConfiguration("surface_reconstruction_config")}.items(),
    )
    mesh_segmentation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(perception_share, "launch", "mesh_segmentation_service.launch.py")
        ),
        launch_arguments={"mesh_segmentation_config": LaunchConfiguration("mesh_segmentation_config")}.items(),
    )
    planning_preparation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(planning_share, "launch", "prepare_trajectory_planning_service.launch.py")
        ),
        launch_arguments={
            "planning_preparation_config": LaunchConfiguration("planning_preparation_config"),
        }.items(),
    )
    plane_slice_plan_wash = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(planning_share, "launch", "plane_slice_plan_wash_service.launch.py")
        ),
        launch_arguments={
            "plane_slice_plan_wash_config": LaunchConfiguration("plane_slice_plan_wash_config"),
        }.items(),
    )
    pcd_to_moveit_octomap = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(perception_share, "launch", "pcd_to_moveit_octomap_service.launch.py")
        ),
        launch_arguments={"pcd_octomap_config": LaunchConfiguration("pcd_octomap_config")}.items(),
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        condition=IfCondition(LaunchConfiguration("rviz")),
        arguments=["-d", os.path.join(bringup_share, "config", "preentend.rviz")],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            sim_time,
        ],
    )
    orchestrator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(orchestrator_share, "launch", "orchestrator.launch.py")
        ),
        condition=IfCondition(LaunchConfiguration("orchestrator")),
        launch_arguments={
            "gui": LaunchConfiguration("control_panel"),
            "orchestrator_config": LaunchConfiguration("orchestrator_config"),
            "cars_config": LaunchConfiguration("cars_config"),
            "planning_pipeline": planning["default_planning_pipeline"],
        }.items(),
    )

    return [
        LogInfo(msg="Planning pipelines: " + ", ".join(
            pipeline + "=" + " -> ".join(planning[pipeline]["planning_plugins"])
            for pipeline in planning["planning_pipelines"])),
        AppendEnvironmentVariable(
            "GZ_SIM_RESOURCE_PATH", os.path.dirname(description_share)
        ),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(car_share, "models")),
        RegisterEventHandler(OnProcessExit(
            target_action=spawn_robot,
            on_exit=_start_after_success(active_controllers),
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=active_controllers,
            on_exit=_start_after_success(inactive_controllers),
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=inactive_controllers,
            on_exit=_start_after_success(
                move_group, rviz, point_cloud_filters, update_planning_scene,
                capture_point_clouds, fuse_point_clouds, surface_reconstruction, mesh_segmentation,
                planning_preparation, plane_slice_plan_wash,
                pcd_to_moveit_octomap, orchestrator),
        )),
        gazebo,
        robot_state_publisher,
        bridge,
        spawn_robot,
    ]


def generate_launch_description():
    gazebo_share = get_package_share_directory("preentend_gazebo")
    moveit_share = get_package_share_directory("preentend_moveit_config")
    perception_share = get_package_share_directory("preentend_perception")
    planning_share = get_package_share_directory("preentend_planning")
    orchestrator_share = get_package_share_directory("preentend_orchestrator")
    return LaunchDescription([
        DeclareLaunchArgument(
            "world",
            default_value=os.path.join(gazebo_share, "config", "world.sdf"),
            description="Gazebo world file",
        ),
        DeclareLaunchArgument(
            "gz_args", default_value="-r -s --headless-rendering -v 3",
            description="Gazebo arguments; use '-r -v 3' to enable its GUI",
        ),
        DeclareLaunchArgument("rviz", default_value="true", description="Start RViz"),
        DeclareLaunchArgument("orchestrator", default_value="true", description="Start scan behavior tree and car manager"),
        DeclareLaunchArgument("control_panel", default_value="true", description="Start the Qt control panel"),
        DeclareLaunchArgument("orchestrator_config", default_value=os.path.join(orchestrator_share, "config", "orchestrator.yaml")),
        DeclareLaunchArgument("cars_config", default_value=os.path.join(orchestrator_share, "config", "cars.yaml")),
        DeclareLaunchArgument(
            "capture_config",
            default_value=os.path.join(perception_share, "config", "capture_point_clouds.yaml"),
            description="Cloud capture topics, target frame, storage folder, and timeouts",
        ),
        DeclareLaunchArgument(
            "fuse_config",
            default_value=os.path.join(perception_share, "config", "fuse_point_clouds.yaml"),
            description="Cloud fusion storage folder and voxel leaf size",
        ),
        DeclareLaunchArgument(
            "surface_reconstruction_config",
            default_value=os.path.join(perception_share, "config", "surface_reconstruction.yaml"),
            description="Independent complete point-cloud-to-mesh pipeline configuration",
        ),
        DeclareLaunchArgument(
            "mesh_segmentation_config",
            default_value=os.path.join(perception_share, "config", "mesh_segmentation.yaml"),
            description="Longitudinal mesh split, storage, and robot side assignment",
        ),
        DeclareLaunchArgument(
            "planning_preparation_config",
            default_value=os.path.join(planning_share, "config", "trajectory_planning_preparation.yaml"),
            description="Planning preparation jobs folder, mesh frame, and bounding-box axis settings",
        ),
        DeclareLaunchArgument(
            "plane_slice_plan_wash_config",
            default_value=os.path.join(planning_share, "config", "plane_slice_plan_wash.yaml"),
            description="Initial wash paths: offsets, sampling, preparation endpoint and marker settings",
        ),
        DeclareLaunchArgument(
            "pcd_octomap_config",
            default_value=os.path.join(perception_share, "config", "pcd_to_moveit_octomap.yaml"),
            description="PCD-to-MoveIt OctoMap jobs folder, frame, resolution and service settings",
        ),
        DeclareLaunchArgument(
            "planning_pipelines", default_value="ompl,stomp,ompl+stomp",
            description="Comma-separated [alias=]planner[+planner] pipelines, e.g. ompl,chomp+stomp",
        ),
        DeclareLaunchArgument(
            "default_planning_pipeline", default_value="ompl_stomp",
            description="Default pipeline ID for MoveGroup/RViz/orchestrator; auto-select OMPL or the first entry",
        ),
        DeclareLaunchArgument(
            "planning_config_dir", default_value=os.path.join(moveit_share, "config"),
            description="Directory containing per-planner <name>_planning.yaml presets",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
