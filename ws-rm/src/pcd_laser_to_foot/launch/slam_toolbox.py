import os

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='slam_toolbox',
            executable='sync_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[os.path.join(os.path.dirname(__file__), '..', 'config', 'slam_toolbox.yaml')],
            remappings=[
                ('/map', 'map'),
                ('/map_metadata', 'map_metadata'),
                ('/map_updates', 'map_updates'),
            ]
        ),
    ])
