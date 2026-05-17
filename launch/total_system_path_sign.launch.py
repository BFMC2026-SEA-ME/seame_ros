#!/usr/bin/env python3
"""total_system_path_sign: total_system.launch.py 의 path-sign 변종.

obstacle_roi_filter 의 표지판 detection / stop sign action gate 를 path 진행거리
s (Frenet) 기준으로 동작시킨다. 그 외 노드 / 순서 / 의존성은 total_system.launch.py
와 100% 동일하다 (IncludeLaunchDescription 으로 재사용).

차이점은 단 하나 — obstacle_roi_filter 가 사용하는 yaml 파일을
``obstacle_roi_filter_path_sign.yaml`` 로 교체. 해당 yaml 에서 ``use_path_sign_roi:
true`` + class별 ``*_detection_s_max_m`` + path-mode stop action gate 값을 설정.

Usage:
  ros2 launch seame_ros total_system_path_sign.launch.py

이 launch 는 path-sign 활성화 외에는 base launch 와 동일하다. engine_path /
use_rviz / planning_mode 등의 CLI 인자가 필요하면 base launch 를 직접 호출하면서
path-sign yaml 만 override 하는 방식이 더 자연스럽다:

  ros2 launch seame_ros total_system.launch.py \
    roi_filter_params_file:=$(ros2 pkg prefix perception_2)/share/perception_2/params/obstacle_roi_filter_path_sign.yaml \
    use_rviz:=true engine_path:=/path/to/bisenet.trt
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
            ],
        ),
    ])
