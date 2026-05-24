import os

from ament_index_python.packages import get_package_share_directory
import xacro  # 一定要使用 sudo apt install ros-foxy-xacro安装 不要使用pip
from launch import LaunchDescription
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch.actions import Shutdown, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
import yaml


def generate_launch_description():
    params_file_1 = os.path.join(get_package_share_directory('img_saver'), 'config', 'default.yaml')

    assert os.path.exists(params_file_1), f"Not Found: {params_file_1}"

    with open(params_file_1, 'r') as file:
        params_1 = yaml.safe_load(file)

    def get_param(x, **kwargs) -> dict:
        data = {}
        if x in params_1:
            data.update(params_1[x]['ros__parameters'])
        data.update(kwargs)
        return data

    container = ComposableNodeContainer(
        name='rm_aim',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
                ComposableNode(
                    package='daheng_camera',
                    plugin='daheng_camera::CameraNode',
                    name='camera',
                    parameters=[get_param('camera')],
                    # extra_arguments=[{'use_intra_process_comms': True}],
                ),
            ComposableNode(
                    package='img_saver',
                    plugin='img_saver::ImageSaver',
                    name='img_saver',
                    parameters=[get_param('img_saver')],
                    # extra_arguments=[{'use_intra_process_comms': True}],
            ),
        ],
        # parameters=[params_file],
        output='screen',
        on_exit=Shutdown(),
    )
    return LaunchDescription([
        container,
    ])
