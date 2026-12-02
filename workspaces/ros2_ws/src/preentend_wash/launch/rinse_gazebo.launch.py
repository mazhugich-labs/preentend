"""Launch the Prius rinse playback scene with scan-based collision geometry."""
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import xacro
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from preentend_wash.rinse_world import prepare_scan_world, prepare_world


CONTACT_TOPIC = "/world/empty/model/wash_safety_volume/link/surface/sensor/safety_contact/contact"


WALL_CONTACTS = tuple(f"/world/empty/model/wash_wall_{i}/link/panel/sensor/contact/contact"
                      for i in range(2))


def position_control(directory):
    controller = Path(get_package_share_directory("preentend_controller"))
    config = yaml.safe_load((controller / "config/ros2_controllers.yaml").read_text())
    for side in ("left", "right"):
        config[f"{side}_arm_controller"]["ros__parameters"]["command_interfaces"] = ["position"]
    parameters = directory / "rinse_controllers.yaml"
    parameters.write_text(yaml.safe_dump(config))

    model = Path(get_package_share_directory("preentend_description")) / "robot/preentend.urdf.xacro"
    root = ET.fromstring(xacro.process_file(str(model), mappings={
        "use_gazebo": "true", "use_ros2_control": "true",
        "hardware_plugin": "gz_ros2_control/GazeboSimSystem",
    }).toxml())
    plugin = root.find("./gazebo/plugin[@filename='libgz_ros2_control-system.so']")
    plugin.find("parameters").text = str(parameters)
    ET.SubElement(plugin, "position_proportional_gain").text = ".4"
    return ET.tostring(root, encoding="unicode"), parameters


def controllers(parameters):
    return Node(package="controller_manager", executable="spawner", output="screen",
                arguments=["joint_state_broadcaster", "left_arm_controller", "right_arm_controller",
                           "--activate-as-group", "--controller-manager-timeout", "120",
                           "--switch-timeout", "60", "--service-call-timeout", "75",
                           "--param-file", str(parameters)])


def safety_bridge():
    topics = (CONTACT_TOPIC, *WALL_CONTACTS)
    return Node(package="ros_gz_bridge", executable="parameter_bridge",
                arguments=[f"{topic}@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts" for topic in topics],
                remappings=[(topic, "/wash/safety_contacts") for topic in topics])


def simulation(world, gui, fresh):
    if fresh:
        return [IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("preentend_gazebo"), "launch", "_gazebo.launch.py"])),
            launch_arguments={"world": str(world), "gui": gui, "on_exit_shutdown": "true"}.items())]
    gazebo = Path(get_package_share_directory("ros_gz_sim")) / "launch/gz_sim.launch.py"
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo)),
                                 launch_arguments={"gz_args": f"-r {' ' if gui == 'true' else '-s'} {world}",
                                                   "on_exit_shutdown": "true"}.items()),
        Node(package="ros_gz_sim", executable="create",
             arguments=["-topic", "robot_description", "-name", "preentend"]),
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]),
    ]


def setup(context):
    directory = TemporaryDirectory(prefix="rinse_gazebo_")
    path = Path(directory.name)
    scan = Path(get_package_share_directory("preentend_scan"))
    source = scan / "worlds" / "scan_world.sdf"
    prepared = LaunchConfiguration("prepared_dir").perform(context)
    rate = float(LaunchConfiguration("real_time_factor").perform(context))
    models = Path(get_package_share_directory("gazebo_cars")) / "models"
    world = (prepare_world(source, Path(prepared), path, rate, models) if prepared
             else prepare_scan_world(source, path, rate))
    robot_description, parameters = position_control(path)
    gui = LaunchConfiguration("gui").perform(context)
    return [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", [str(scan.parent), ":", str(models), ":",
                                EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value="")]),
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: directory.cleanup())),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": robot_description, "use_sim_time": True}]),
        controllers(parameters),
        *simulation(world, gui, fresh=not prepared),
        safety_bridge(),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("prepared_dir", default_value=""),
        DeclareLaunchArgument("gui", default_value="false", choices=["false", "true"]),
        DeclareLaunchArgument("real_time_factor", default_value="1.0"),
        OpaqueFunction(function=setup),
    ])
