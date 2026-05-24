
from launch import LaunchDescription
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch.actions import Shutdown


def generate_launch_description():

    container = ComposableNodeContainer(
        name='fake_camera',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='fake_camera',
                plugin='fake_camera::FakeCameraNode',
                name='camera',
                parameters=[{
                    "loop": 1,  # "循环次数, -1表示无限循环"
                    "delay": 3.0,  # "初始延迟(s)"
                    "period": 2.0,  # "循环间的间隔(s)"
                    "frame_id": "camera_optical_frame",  # "视频帧的ID"
                    "device_name": "MER-230-168U3C",  # "设备名称(对应相机配置文件)"
                    "video": "video.mp4",  # "视频文件名"
                    "topic_video": "/video",  # "话题: 视频"
                    "topic_raw": "/camera/image_raw",  # "话题: 原始图像"
                    "topic_cam_info": "/image_bayer/camera_info",  # "话题: 相机信息"
                    "camera_name": "dxi_camera",  # "相机名称"
                }],
            ),
        ],
        output='screen',
        on_exit=Shutdown(),
    )
    return LaunchDescription([
        container,
    ])
