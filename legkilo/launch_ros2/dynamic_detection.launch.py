from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('legkilo')
    config = LaunchConfiguration('config_file')
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=PathJoinSubstitution([share, 'config', 'mid360_20261030.yaml'])),
        DeclareLaunchArgument('enable', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='legkilo', executable='legkilo_node', name='legkilo_node', output='screen',
             arguments=['--config_file', config],
             parameters=[{'dynamic_detection_enable': ParameterValue(LaunchConfiguration('enable'), value_type=bool)}]),
        Node(package='rviz2', executable='rviz2', output='screen', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', PathJoinSubstitution([share, 'rviz', 'dynamic_detection.rviz'])]),
    ])
