import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('preentend_orchestrator')
    car_share = get_package_share_directory('car_descriptions')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('orchestrator_config', default_value=os.path.join(share, 'config', 'orchestrator.yaml')),
        DeclareLaunchArgument('cars_config', default_value=os.path.join(share, 'config', 'cars.yaml')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(car_share, 'models')),
        Node(package='preentend_orchestrator', executable='orchestrator', output='screen',
             parameters=[LaunchConfiguration('orchestrator_config'), {'use_sim_time': False}]),
        Node(package='preentend_orchestrator', executable='car_manager', output='screen',
             parameters=[LaunchConfiguration('cars_config'), {'use_sim_time': False}]),
        Node(package='preentend_orchestrator', executable='control_panel', output='screen',
             condition=IfCondition(LaunchConfiguration('gui'))),
    ])
