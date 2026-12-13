import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    models_dir = os.path.join(get_package_share_directory("car_descriptions"), "models")
    cars = sorted(
        name
        for name in os.listdir(models_dir)
        if os.path.isfile(os.path.join(models_dir, name, "model.sdf"))
    )
    car = LaunchConfiguration("car")

    # Resolve the requested base_link pose into the Gazebo world frame.
    spawn_car = Node(
        package="car_descriptions",
        executable="spawn_car",
        output="screen",
        parameters=[{
            "model_file": PathJoinSubstitution([models_dir, car, "model.sdf"]),
            **{name: ParameterValue(LaunchConfiguration(name), value_type=float)
               for name in ("x", "y", "z", "yaw")},
        }],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("car", default_value="car_golf", choices=cars),
            DeclareLaunchArgument("x", default_value="0.0"),
            DeclareLaunchArgument("y", default_value="0.0"),
            DeclareLaunchArgument("z", default_value="0.0"),
            DeclareLaunchArgument("yaw", default_value="0.0", description="Rotation about base_link Z, rad"),
            spawn_car,
        ]
    )
