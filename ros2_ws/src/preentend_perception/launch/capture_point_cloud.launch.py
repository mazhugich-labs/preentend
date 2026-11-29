from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    names = [
        "capture_point_cloud",
        "snapshot_preprocessor",
        "snapshot_postprocessor",
        "estimate_normals",
    ]
    args = [DeclareLaunchArgument("use_sim_time", default_value="false")]
    args += [
        DeclareLaunchArgument(
            name + "_config",
            default_value=PathJoinSubstitution(
                [FindPackageShare("preentend_perception"), "config", name + ".yaml"]
            ),
        )
        for name in names
    ]
    nodes = [
        Node(
            package="preentend_perception",
            executable=name,
            name=name,
            output="screen",
            parameters=[
                LaunchConfiguration(name + "_config"),
                {
                    "use_sim_time": ParameterValue(
                        LaunchConfiguration("use_sim_time"), value_type=bool
                    )
                },
            ],
        )
        for name in names
    ]
    return LaunchDescription(args + nodes)
