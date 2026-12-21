from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='stella_safety',
            executable='lidar_watchdog',
            name='stella_lidar_watchdog',
            output='screen',
        ),
    ])
