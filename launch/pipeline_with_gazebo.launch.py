"""
启动 sensor_pipeline 节点，对接仿真环境（robot_bringup / robot_gazebo）
实际发布的传感器话题。

前置条件：仿真环境需已单独启动（ros2 launch robot_bringup robot.launch.py），
本 launch 文件只负责拉起 sensor_pipeline 节点本身，不重复启动 Gazebo，
避免两次 launch 之间产生资源冲突或重复的 /clock 发布者。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('sensor_pipeline')
    params_file = os.path.join(pkg_share, 'config', 'pipeline_params.yaml')

    pipeline_node = Node(
        package='sensor_pipeline',
        executable='pipeline_main',
        name='pipeline_node',
        output='screen',
        parameters=[params_file],
        remappings=[
            # /scan 是 LaserScan 类型，已通过 lidar_converter 适配，直接对接。
            ('/lidar/points', '/scan'),
            # 仿真里 IMU 话题叫 /imu，与 yaml 默认值 /imu/data 不同，用 remap 对齐。
            ('/imu/data', '/imu'),
            # /camera/image_raw 与默认值一致，此行为显式声明，非必需但便于阅读。
            ('/camera/image_raw', '/camera/image_raw'),
        ],
    )

    return LaunchDescription([pipeline_node])
