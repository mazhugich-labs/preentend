import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _orchestrator(context):
    overrides = {'use_sim_time': False}
    pipeline = LaunchConfiguration('planning_pipeline').perform(context).strip()
    if pipeline:
        overrides['planning_pipeline'] = pipeline
    return [Node(package='preentend_orchestrator', executable='orchestrator', output='screen',
                 parameters=[LaunchConfiguration('orchestrator_config'), overrides])]


def generate_launch_description():
    share = get_package_share_directory('preentend_orchestrator')
    car_share = get_package_share_directory('car_descriptions')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('orchestrator_config', default_value=os.path.join(share, 'config', 'orchestrator.yaml')),
        DeclareLaunchArgument('cars_config', default_value=os.path.join(share, 'config', 'cars.yaml')),
        DeclareLaunchArgument('planning_pipeline', default_value='',
                              description='Override the pipeline in orchestrator_config; empty preserves the file setting'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(car_share, 'models')),
        OpaqueFunction(function=_orchestrator),
        Node(package='preentend_orchestrator', executable='car_manager', output='screen',
             parameters=[LaunchConfiguration('cars_config'), {'use_sim_time': False}]),
        Node(package='preentend_orchestrator', executable='control_panel', output='screen',
             condition=IfCondition(LaunchConfiguration('gui'))),
    ])
