"""
RM Buff Launch File

This launch file starts the RM Buff (Rune Detection) node with configurable parameters.

Usage:
    ros2 launch rm_buff rm_buff.launch.py
    ros2 launch rm_buff rm_buff.launch.py debug_show:=true target_color:=1
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode
from launch_ros.actions import ComposableNodeContainer


def launch_setup(context, *args, **kwargs):
    """Setup launch configuration."""
    
    # Launch configurations
    debug_show = LaunchConfiguration('debug_show')
    target_color = LaunchConfiguration('target_color')
    color_thresh = LaunchConfiguration('color_thresh')
    image_topic = LaunchConfiguration('image_topic')
    camera_info_topic = LaunchConfiguration('camera_info_topic')
    imu_topic = LaunchConfiguration('imu_topic')
    target_topic = LaunchConfiguration('target_topic')
    use_composition = LaunchConfiguration('use_composition')
    
    # Node parameters
    parameters = [{
        'debug_show': debug_show,
        'target_color': target_color,
        'color_thresh': color_thresh,
    }]
    
    # Topic remappings
    remappings = [
        ('/camera/image_raw', image_topic),
        ('/camera/camera_info', camera_info_topic),
        ('/imu/data', imu_topic),
        ('/rm/buff/predictData', target_topic),
    ]
    
    if use_composition.perform(context) == 'true':
        # Use component container for better performance
        container = ComposableNodeContainer(
            name='rm_buff_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='rm_buff',
                    plugin='rm_buff::RuneBuffNode',
                    name='rm_buff_node',
                    parameters=parameters,
                    remappings=remappings,
                    extra_arguments=[{'use_intra_process_comms': True}],
                )
            ],
            output='screen',
        )
        return [container]
    else:
        # Use standalone node
        node = Node(
            package='rm_buff',
            executable='rm_buff_component_node',
            name='rm_buff_node',
            parameters=parameters,
            remappings=remappings,
            output='screen',
            emulate_tty=True,
        )
        return [node]


def generate_launch_description():
    """Generate launch description."""
    
    return LaunchDescription([
        # Launch arguments
        DeclareLaunchArgument(
            'debug_show',
            default_value='false',
            description='Enable debug image publishing',
            choices=['true', 'false'],
        ),
        
        DeclareLaunchArgument(
            'target_color',
            default_value='0',
            description='Target color: 0=RED, 1=BLUE',
            choices=['0', '1'],
        ),
        
        DeclareLaunchArgument(
            'color_thresh',
            default_value='160',
            description='Color threshold for binary segmentation (0-255)',
        ),
        
        DeclareLaunchArgument(
            'image_topic',
            default_value='/camera/image_raw',
            description='Input image topic',
        ),
        
        DeclareLaunchArgument(
            'camera_info_topic',
            default_value='/camera/camera_info',
            description='Camera info topic',
        ),
        
        DeclareLaunchArgument(
            'imu_topic',
            default_value='/imu/data',
            description='IMU data topic',
        ),
        
        DeclareLaunchArgument(
            'target_topic',
            default_value='/rm/tracker/target',
            description='Output target topic',
        ),
        
        DeclareLaunchArgument(
            'use_composition',
            default_value='true',
            description='Use component composition for better performance',
            choices=['true', 'false'],
        ),
        
        OpaqueFunction(function=launch_setup),
    ])
