from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='stella_safety',
            executable='scan_relay',
            name='stella_scan_relay',
            output='screen',
        ),
    ])
