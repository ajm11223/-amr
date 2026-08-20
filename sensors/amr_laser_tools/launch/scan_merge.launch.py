#!/usr/bin/env python3
"""두 라이다 스캔 병합 launch.

/scan_front + /scan_rear -> 단일 /scan (base_link 기준 360°).
slam_toolbox / sensor_fusion 가 이 /scan 을 소비한다.

전제: robot_state_publisher가 URDF에서 base_link<-laser_front/rear TF를 발행 중이어야 함.

실행:
  ros2 launch amr_laser_tools scan_merge.launch.py
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('amr_laser_tools'), 'config', 'scan_merge.yaml')

    return LaunchDescription([
        Node(
            package='amr_laser_tools',
            executable='scan_merger',
            name='dual_scan_merger',
            output='screen',
            parameters=[config],
        ),
    ])
