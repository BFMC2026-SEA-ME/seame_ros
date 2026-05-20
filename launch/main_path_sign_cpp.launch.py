#!/usr/bin/env python3
"""main_path_sign_cpp: total_system_path_sign_cpp.launch.py + use_gps=true.

C++ obstacle_roi_filter + path-sign yaml 사용, GPS 기반 초기 포즈.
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
                ("use_gps", "true"),
            ],
        ),
    ])
