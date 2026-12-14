import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('stella_safety'), 'config', 'safety.yaml')
    return LaunchDescription([
        Node(
            package='stella_safety',
            executable='safety_node',
            name='stella_safety',
            output='screen',
            parameters=[params],
        ),
    ])
