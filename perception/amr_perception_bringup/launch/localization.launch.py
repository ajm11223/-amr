#!/usr/bin/env python3
"""측위(Localization) launch — 이슈 C 보강.

robot_localization의 ekf_node를 config/ekf.yaml 설정으로 실행한다.
IMU(/imu) + 휠 오도메트리(/odom)를 융합 -> /odometry/filtered 발행 +
odom -> base_link TF 발행(부트스트랩 pose).

실행:
  ros2 launch amr_perception_bringup localization.launch.py
확인:
  ros2 topic echo /odometry/filtered
  ros2 run tf2_ros tf2_echo odom base_link
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ekf_config = os.path.join(
        get_package_share_directory('amr_perception_bringup'), 'config', 'ekf.yaml')

    return LaunchDescription([
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config],
        ),
    ])
