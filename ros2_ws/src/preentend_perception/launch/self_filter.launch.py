"""One robot_self_filter streaming node per camera configured in scan.yaml."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from preentend_perception.scan_config import load_config


def _nodes(context):
    share = get_package_share_directory('preentend_perception')
    description = get_package_share_directory('preentend_description')
    config = load_config(LaunchConfiguration('config_file').perform(context))
    robot = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ',
        os.path.join(description, 'urdf', 'preentend.urdf.xacro'),
    ]), value_type=str)
    return [Node(
        package='robot_self_filter', executable='self_filter', name=f'self_filter_{index + 1}',
        output='screen',
        parameters=[os.path.join(share, 'config', 'self_filter.yaml'), {
            'robot_description': robot,
            'sensor_frame': camera['sensor_frame'],
            'keep_organized': True,
            'zero_for_removed_points': False,
            'max_queue_size': 1,
            'publish_collision_shapes': False,
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        }],
        remappings=[('/cloud_in', camera['input_topic']), ('cloud_out', camera['output_topic'])],
    ) for index, camera in enumerate(config.get('self_filters', []))]


def generate_launch_description():
    share = get_package_share_directory('preentend_perception')
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=os.path.join(share, 'config', 'scan.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=_nodes),
    ])
