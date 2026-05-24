from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.substitutions import ThisLaunchFileDir
import os

def generate_launch_description():
    config_file_path = os.path.join(get_package_share_directory('daheng_camera'), 'config', 'example.multi_camera.yaml')
    config = DeclareLaunchArgument(
        'config_file',
        default_value=config_file_path,
        description='Path to the config file.')

    camera_node = Node(
        package='daheng_camera',
        executable='daheng_camera_multi',
        name='camera',
        namespace='',
        parameters=[LaunchConfiguration('config_file')],
        output='screen'
    )

    # 返回launch描述
    return LaunchDescription([
        config,
        camera_node
    ])
