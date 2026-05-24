
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    node = Node(
        package="fake_lidar",
        executable="fake_lidar_node",
        output="screen",
        parameters=[{
            "frame_init": "lidar_init",  # 父框架
            "frame_now": "lidar_now",   # 子框架
            "cmd_vel": "/cmd_vel",      # 控制输入
            "period": 10,               # 坐标系发布间隔(ms) 如10 = 1000/10 = 100Hz, 负数代表收到控制再发送
            "factor": 0.01,             # 控制移动倍率
        }],
    )
    return LaunchDescription([
        node,
    ])
