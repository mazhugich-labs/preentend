import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('preentend_planner')
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=os.path.join(share, 'config', 'vehicle_programs.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='preentend_planner', executable='action_plan_surface', output='screen',
             parameters=[{'config_file': LaunchConfiguration('config_file'),
                          'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}]),
    ])
