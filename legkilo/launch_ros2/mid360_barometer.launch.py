from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration('config_file')
    height_config = LaunchConfiguration('height_config')
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=PathJoinSubstitution([
            FindPackageShare('legkilo'), 'config', 'mid360_barometer.yaml'])),
        DeclareLaunchArgument('height_config', default_value=PathJoinSubstitution([
            FindPackageShare('height_sensor_driver'), 'config', 'height_sensor.yaml'])),
        DeclareLaunchArgument('start_height_sensor', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='height_sensor_driver', executable='height_sensor_node', name='height_sensor',
             output='screen', parameters=[height_config, {'use_sim_time': sim_time}],
             condition=IfCondition(LaunchConfiguration('start_height_sensor'))),
        Node(package='legkilo', executable='legkilo_node', name='legkilo_node', output='screen',
             arguments=['--config_file', config], parameters=[{'use_sim_time': sim_time}]),
    ])
