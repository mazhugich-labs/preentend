"""Run MLS reconstruction of the latest fused scan."""
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def _default_output_directory():
    # Support both isolated and merged colcon installs without hard-coding a
    # host/container workspace path. Installed-only deployments can override it.
    prefix = Path(get_package_prefix('preentend_perception'))
    for root in (prefix, *prefix.parents):
        if (root / 'src' / 'preentend_perception' / 'package.xml').is_file():
            return str(root / 'src' / 'pcd')
    return str(Path.cwd() / 'src' / 'pcd')


def generate_launch_description():
    config = PathJoinSubstitution([
        get_package_share_directory('preentend_perception'), 'config',
        'surface_reconstruction.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('output_directory', default_value=_default_output_directory()),
        Node(package='preentend_perception', executable='surface_reconstruction',
             parameters=[config, {'use_sim_time': LaunchConfiguration('use_sim_time'),
                                  'output_directory': LaunchConfiguration('output_directory')}],
             output='screen'),
    ])
