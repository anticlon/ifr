from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cpu_watcher_node = Node(
        package="ifr_watcher",
        executable="ifr_watcher_cpu",
        output="screen"
    )
    test_node = Node(
        package="ifr_watcher",
        executable="ifr_watcher_test_node",
        output="screen"
    )
    return LaunchDescription([
        cpu_watcher_node,
        test_node,
    ])
