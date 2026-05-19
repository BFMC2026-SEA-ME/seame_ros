#!/usr/bin/env python3
"""total_system_path_sign_cpp: total_system_path_sign.launch.py의 C++ obstacle_roi_filter 변종.

obstacle_roi_filter의 표지판 detection / stop sign action gate는 기존
total_system_path_sign.launch.py와 동일하게 path 진행거리 s(Frenet) 기준으로 동작한다.
그 외 노드 / 순서 / 의존성은 total_system_path_sign.launch.py와 동일하고,
obstacle_roi_filter executable만 C++ 노드로 교체한다.

Usage:
  ros2 launch seame_ros total_system_path_sign_cpp.launch.py
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description() -> LaunchDescription:
    perception2_share = get_package_share_directory("perception_2")
    path_sign_params = os.path.join(
        perception2_share, "params", "obstacle_roi_filter_path_sign.yaml"
    )

    base_launch_file = os.path.join(
        os.path.dirname(__file__), "total_system.launch.py"
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(base_launch_file),
            launch_arguments=[
                ("roi_filter_params_file", path_sign_params),
                ("obstacle_roi_filter_executable", "obstacle_roi_filter_cpp_node"),
            ],
        ),
    ])
