#!/usr/bin/env python3
"""sim_cpp: sim.launch.py 의 C++ obstacle_roi_filter 변종.

sim.launch.py 와 동일한 시뮬레이션 구성에서 obstacle_roi_filter executable 만
total_system_path_sign_cpp.launch.py 가 사용하는 C++ 노드(obstacle_roi_filter_cpp_node)
로 교체. use_gps 는 명시적으로 false.

Usage:
  ros2 launch seame_ros sim_cpp.launch.py
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os


def generate_launch_description() -> LaunchDescription:
    base_launch_file = os.path.join(
        os.path.dirname(__file__), "sim.launch.py"
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(base_launch_file),
            launch_arguments=[
                ("obstacle_roi_filter_executable", "obstacle_roi_filter_cpp_node"),
                ("use_gps", "false"),
                ("publish_car_blocking_window_markers", "true"),
            ],
        ),
    ])
