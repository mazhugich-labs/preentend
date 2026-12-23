"""Execute a saved rinse route and publish both simulation views."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from preentend_wash.rinse_speed import DEFAULT_SIDE_MODE, SIDE_MODES


def generate_launch_description():
    share = FindPackageShare("preentend_wash")
    prepared = LaunchConfiguration("prepared_dir")
    gui = LaunchConfiguration("gui")
    gazebo = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        PathJoinSubstitution([share, "launch", "rinse_gazebo.launch.py"])),
        launch_arguments={"prepared_dir": prepared, "gui": gui,
                          "real_time_factor": LaunchConfiguration("real_time_factor")}.items())
    moveit = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        PathJoinSubstitution([share, "launch", "rinse_moveit.launch.py"])),
        launch_arguments={"use_sim_time": "true"}.items())
    rviz = Node(package="rviz2", executable="rviz2",
                arguments=["-d", PathJoinSubstitution([share, "rviz", "rinse.rviz"])],
                parameters=[{"use_sim_time": True}], condition=IfCondition(gui))
    session = Node(package="preentend_wash", executable="rinse_session", output="screen",
                   parameters=[{"prepared_dir": prepared, "use_sim_time": True, "gui": gui,
                                "side_mode": ParameterValue(LaunchConfiguration("side_mode"), value_type=str),
                                "mesh_file": ParameterValue(LaunchConfiguration("mesh_file"), value_type=str),
                                "plan_file": ParameterValue(LaunchConfiguration("plan_file"), value_type=str),
                                "motion_file": ParameterValue(LaunchConfiguration("motion_file"), value_type=str),
                                "speed_percent": ParameterValue(LaunchConfiguration("speed_percent"), value_type=int),
                                "motion_output": ParameterValue(LaunchConfiguration("motion_output"), value_type=str)}])
    return LaunchDescription([
        DeclareLaunchArgument("prepared_dir", description="Scan directory or legacy prepared scan directory"),
        DeclareLaunchArgument("mesh_file", default_value="", description="Override the generated vehicle mesh path"),
        DeclareLaunchArgument("plan_file", default_value="", description="Saved Cartesian rinse route"),
        DeclareLaunchArgument("motion_file", default_value="", description="Saved joint route instead of plan_file"),
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("real_time_factor", default_value="1.0",
                              description="Gazebo clock rate, independent of joint speed"),
        DeclareLaunchArgument("speed_percent", default_value="100",
                              description="Initial drive speed as a percentage of the nominal motion"),
        DeclareLaunchArgument("motion_output", default_value=""),
        DeclareLaunchArgument("side_mode", default_value=DEFAULT_SIDE_MODE, choices=list(SIDE_MODES)),
        RegisterEventHandler(OnProcessExit(target_action=session,
                                           on_exit=[EmitEvent(event=Shutdown(reason="Rinse session closed"))])),
        gazebo, moveit, rviz, session,
    ])
