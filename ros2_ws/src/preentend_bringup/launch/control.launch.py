"""Start the robot simulation, scan services and control GUI."""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    headless = LaunchConfiguration("headless")
    scan_params = LaunchConfiguration("scan_params_file")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "headless",
                default_value="true",
                description="Run Gazebo without its GUI",
            ),
            DeclareLaunchArgument(
                "scan_params_file",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("custom_perception"),
                        "config",
                        "scan_coordinator.yaml",
                    ]
                ),
                description="Scan coordinator and processing server parameters",
            ),
            SetEnvironmentVariable(
                "GZ_SIM_RESOURCE_PATH",
                [
                    EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value=""),
                    ":",
                    PathJoinSubstitution(
                        [FindPackageShare("car_descriptions"), "models"]
                    ),
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("preentend_bringup"),
                            "launch",
                            "moveit_gazebo.launch.py",
                        ]
                    )
                ),
                launch_arguments={"headless": headless}.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("custom_perception"),
                            "launch",
                            "scan_perception.launch.py",
                        ]
                    )
                ),
                launch_arguments={"params_file": scan_params}.items(),
            ),
            Node(
                package="preentend_bringup",
                executable="control_gui",
                name="preentend_control",
                parameters=[{"scan_params_file": scan_params}],
                output="screen",
            ),
        ]
    )
