"""Start the scan action and its service facade."""
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    config = PathJoinSubstitution([
        get_package_share_directory('preentend_control'), 'config', 'scan.yaml'])
    config_path = Path(get_package_share_directory('preentend_control')) / 'config' / 'scan.yaml'
    with config_path.open() as stream:
        viewpoints = yaml.safe_load(stream)['scan_action']['ros__parameters']['pose_names']
    sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('tree_file', default_value=PathJoinSubstitution([
            get_package_share_directory('preentend_perception'), 'behavior_trees',
            'scan_and_reconstruct.xml'])),
        Node(package='preentend_perception', executable='perception_pipeline',
             parameters=[config, {'use_sim_time': sim_time}], output='screen'),
        Node(package='preentend_perception', executable='perception_tree',
             parameters=[{'use_sim_time': sim_time, 'viewpoints': viewpoints,
                          'tree_file': LaunchConfiguration('tree_file')}], output='screen'),
        Node(package='preentend_control', executable='scan_service',
             parameters=[config, {'use_sim_time': sim_time}], output='screen'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                get_package_share_directory('preentend_perception'), 'launch',
                'surface_reconstruction.launch.py'])),
            launch_arguments={'use_sim_time': sim_time}.items()),
    ])
