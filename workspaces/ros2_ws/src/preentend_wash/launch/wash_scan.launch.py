"""Start scanning and washing infrastructure in a single empty Gazebo scene."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    wash = FindPackageShare("preentend_wash")
    scan = FindPackageShare("preentend_scan")
    gui = LaunchConfiguration("gui")
    gazebo = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        PathJoinSubstitution([wash, "launch", "rinse_gazebo.launch.py"])),
        launch_arguments={"gui": gui, "real_time_factor": LaunchConfiguration("real_time_factor")}.items())
    scanner = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        PathJoinSubstitution([scan, "launch", "preentend_scan.launch.py"])),
        launch_arguments={"gui": gui, "external_scene": "true", "scan_panel": "false",
                          "rviz_config": PathJoinSubstitution([wash, "rviz", "rinse.rviz"])}.items())
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("real_time_factor", default_value="1.0"),
        gazebo, scanner,
    ])
