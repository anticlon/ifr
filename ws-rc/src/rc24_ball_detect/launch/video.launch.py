import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import yaml


def generate_launch_description():
    node = Node(
        package="rc24_ball_detect",
        executable="rc24_ball_detect_video",
        parameters=[{
            "input": "/home/ifr/ifr-ros2/ws-rc24/src/assets/77b6acd794db0ad0ffba13ac3505583f_raw.mp4",
            "output": "/home/ifr/ifr-ros2/ws-rc24/src/assets/out/2.mp4",
            "inference": {"thread_num": 1},
        }],
        output="screen"
    )
    return LaunchDescription([
        node,
    ])
