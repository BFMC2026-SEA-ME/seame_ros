#!/usr/bin/env python3
"""main_path_sign: main.launch.py 의 path-sign 변종.

obstacle_roi_filter 의 표지판 detection / stop sign action gate 를 path 진행거리
s (Frenet) 기준으로 동작시킨다. 그 외 노드 (BiSeNet, PF, planning, control,
obj_detect, EKF, parking) 는 main.launch.py 와 동일하다.

차이점은 단 하나 — obstacle_roi_filter 가 사용하는 yaml 파일을
``obstacle_roi_filter_path_sign.yaml`` 로 교체. 해당 yaml 에서
``use_path_sign_roi: true`` + class별 ``*_detection_s_max_m`` + path-mode stop
action gate 값을 설정.

Traffic light 색 분류는 total_system_path_sign.launch.py 와 동일하게
``traffic_light_selector`` 를 끄고 obstacle_roi_filter 가 YOLO class id
RED_LIGHT/YELLOW_LIGHT/GREEN_LIGHT 를 직접 처리한다.

Usage:
  ros2 launch seame_ros main_path_sign.launch.py

CLI 인자 전체를 노출해야 한다면 base launch 를 직접 호출하면서 yaml 만 override:
  ros2 launch seame_ros main.launch.py \\
    roi_filter_params_file:=$(ros2 pkg prefix perception_2)/share/perception_2/params/obstacle_roi_filter_path_sign.yaml \\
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
        os.path.dirname(__file__), "main.launch.py"
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(base_launch_file),
            launch_arguments=[
                ("roi_filter_params_file", path_sign_params),
                ("use_traffic_light_selector", "false"),
            ],
        ),
    ])
