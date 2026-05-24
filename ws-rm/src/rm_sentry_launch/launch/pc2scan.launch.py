from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from math import pi


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ifr_pointcloud_to_laserscan', executable='ifr_pointcloud_to_laserscan_node',
            remappings=[('cloud_in', '/terrain_map_ext'),
                        ('scan', '/scan')],
            parameters=[{
                'target_frame': 'robot_center',
                'transform_tolerance': 0.5,
                'min_height': -0.0,
                'max_height': 6.0,
                'min_intensity': 0.1,
                'max_intensity': 2.0,
                'angle_min': -1.5707963,
                'angle_max': 1.55469,
                'angle_increment': 0.0174533,
                'scan_time': 0.05,
                'range_min': 0.3,
                'range_max': 10.0,
                'use_inf': True,
                'inf_epsilon': 1.0
            }],
            name='pointcloud_to_laserscan'
        )
    ])
