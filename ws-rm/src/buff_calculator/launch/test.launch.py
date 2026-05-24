from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch.actions import Shutdown

def generate_launch_description():
    """Generate launch description with multiple components."""
    container = ComposableNodeContainer(
            name='buff_calculator',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='buff_calculator',
                    plugin='buff_calculator::BuffCalculator',
                    name='BuffCalculator',
                )
            ],
            output='screen',
            on_exit=Shutdown()
    )

    return LaunchDescription([
        container,
    ])
