import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import yaml

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
print('ROOT_DIR', ROOT_DIR)


def generate_launch_description():
    node = Node(
        package="rc24_dog_aruco",
        executable="rc24_dog_aruco_export",
        parameters=[{
            "markers": os.path.join("config", "markers"),
            "params": os.path.join("config", "default_param.yml"),
        }],
        output="screen"
    )
    return LaunchDescription([
        node,
    ])
