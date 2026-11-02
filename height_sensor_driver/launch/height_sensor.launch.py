from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'config',
            default_value=PathJoinSubstitution([
                get_package_share_directory('height_sensor_driver'),
                'config', 'height_sensor.yaml',
            ]),
            description='Absolute path to the sensor parameters YAML',
        ),
        Node(
            package='height_sensor_driver',
            executable='height_sensor_node',
            name='height_sensor',
            output='screen',
            parameters=[LaunchConfiguration('config')],
        ),
    ])
