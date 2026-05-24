import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import yaml


def generate_launch_description():
    node = Node(
        package="rc24_ball_detect",
        executable="rc24_ball_detect_img",
        parameters=[{
            "input_dir": "/home/ifr/ifr-ros2/ws-rc24/src/assets/in",
            "output_dir": "/home/ifr/ifr-ros2/ws-rc24/src/assets/out",
            "inference": {"thread_num": 1},
        }],
        output="screen"
    )
    return LaunchDescription([
        node,
    ])
