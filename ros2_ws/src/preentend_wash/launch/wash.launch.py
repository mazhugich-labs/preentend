import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    share=get_package_share_directory('preentend_wash')
    moveit_share=get_package_share_directory('preentend_moveit_config')
    model=(MoveItConfigsBuilder('preentend_urdf',package_name='preentend_moveit_config')
        .robot_description(file_path='config/preentend.urdf.xacro',mappings={
            'controllers_file':os.path.join(moveit_share,'config','ros2_controllers.yaml'),
            'initial_positions_file':os.path.join(moveit_share,'config','initial_positions.yaml')})
        .robot_description_semantic(file_path='config/preentend.srdf')
        .joint_limits(file_path='config/joint_limits.yaml').to_moveit_configs())
    config=LaunchConfiguration('config_file')
    sim={'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('config_file',default_value=os.path.join(share,'config','wash.yaml')),
        DeclareLaunchArgument('use_sim_time',default_value='true'),
        Node(package='preentend_wash',executable='action_build_wash_trajectory',output='screen',
            parameters=[model.to_dict(),config,sim]),
        Node(package='preentend_wash',executable='action_wash',output='screen',parameters=[config,sim]),
    ])
