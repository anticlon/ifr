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
    serial_port = os.popen('/home/ifr/ifr-ros2/ws-rc24/src/rc24_ball_detect/check_serial_port.sh').read().strip()
    # serial_port = "/dev/ttyACM0"
    params_file_1 = os.path.join(get_package_share_directory('rc24_ball_detect'), 'config', 'default.yaml')
    params_file_2 = os.path.join(get_package_share_directory('rc24_ball_detect'), 'config', 'local.yaml')

    assert os.path.exists(params_file_1), f"Not Found: {params_file_1}"
    assert os.path.exists(params_file_2), f"Not Found: {params_file_2}, 你必须手动创建此文件, 即使文件是空的"

    with open(params_file_1, 'r') as file:
        params_1 = yaml.safe_load(file)
    with open(params_file_2, 'r') as file:
        params_2 = yaml.safe_load(file) or {}

    def get_param(x, **kwargs) -> dict:
        data = {}
        if x in params_1 and 'ros__parameters' in params_1[x]:
            data.update(params_1[x]['ros__parameters'])
        if x in params_2 and 'ros__parameters' in params_2[x]:
            data.update(params_2[x]['ros__parameters'])
        data.update(kwargs)
        return data

    container = ComposableNodeContainer(
        name='rc24_ball_detect',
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
                    package='rc24_ball_detect',
                    plugin='rc24_ball_detect::NodeCamera',
                    name='ball_detect',
                    parameters=[get_param('ball_detect', port=serial_port)],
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
