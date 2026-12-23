import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('guide_dog_bringup')
    params_file = os.path.join(share, 'config', 'params.yaml')
    urdf_file = os.path.join(share, 'urdf', 'guide_dog.urdf.xacro')
    rviz_file = os.path.join(share, 'rviz', 'guide_dog.rviz')

    use_rviz = LaunchConfiguration('use_rviz')
    robot_description = ParameterValue(
        Command(['xacro ', urdf_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='Open RViz with the project layout'),
        Node(
            package='guide_dog_sim', executable='base_node', name='base_node',
            output='screen', parameters=[params_file]),
        Node(
            package='guide_dog_sim', executable='radar_node', name='radar_node',
            output='screen', parameters=[params_file]),
        Node(
            package='guide_dog_core', executable='guide_node', name='guide_node',
            output='screen', parameters=[params_file]),
        Node(
            package='guide_dog_core', executable='mode_node', name='mode_node',
            output='screen', parameters=[params_file]),
        Node(
            package='guide_dog_core', executable='decision_node', name='decision_node',
            output='screen', parameters=[params_file]),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', output='screen',
            parameters=[params_file, {'robot_description': robot_description}]),
        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            output='screen', arguments=['-d', rviz_file],
            parameters=[{'use_sim_time': False}],
            condition=IfCondition(use_rviz)),
    ])
