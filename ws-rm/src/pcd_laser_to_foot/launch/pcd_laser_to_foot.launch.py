import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import Shutdown
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
import yaml


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory("pcd_laser_to_foot"), "config", "default.yaml")

    with open(params_file, "r") as f:
        params = yaml.safe_load(f)

    def get_param(name):
        data = {}
        if name in params:
            data.update(params[name]["ros__parameters"])
        return data

    container = ComposableNodeContainer(
        name="pcd_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container",
        composable_node_descriptions=[
            ComposableNode(
                package="pcd_laser_to_foot",
                plugin="pcd_laser_to_foot::PointCloudTransformer",
                name="pointcloud_transformer",
                parameters=[get_param("pointcloud_transformer")],
            ),
        ],
        output="screen",
        on_exit=Shutdown(),
    )

    return LaunchDescription([container])
