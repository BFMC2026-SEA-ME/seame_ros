#!/usr/bin/env python3
"""sim_cpp: sim.launch.py 의 C++ obstacle_roi_filter 변종.

sim.launch.py 와 동일한 시뮬레이션 구성에서 obstacle_roi_filter executable 만
total_system_path_sign_cpp.launch.py 가 사용하는 C++ 노드(obstacle_roi_filter_cpp_node)
로 교체. use_gps 는 명시적으로 false.

obstacle_roi_filter 의 params yaml 은 수정하지 않고, publish_car_blocking_window_markers
와 publish_parking_slot_markers 만 true 로 바꾼 사본을 launch 시점에 생성해
roi_filter_params_file 로 넘긴다 (/car_blocking_window_markers 및
/parking/slot_markers 발행 활성화).

Usage:
  ros2 launch seame_ros sim_cpp.launch.py
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os
import tempfile


def generate_launch_description() -> LaunchDescription:
    base_launch_file = os.path.join(
        os.path.dirname(__file__), "sim.launch.py"
    )

    # 원본 yaml 은 건드리지 않고, publish_car_blocking_window_markers 와
    # publish_parking_slot_markers 만 true 로 바꾼 사본을 만들어
    # obstacle_roi_filter 노드에 넘긴다.
    src_params = os.path.join(
        os.path.dirname(__file__),
        "..", "src", "perception_2", "params",
        "obstacle_roi_filter_path_sign.yaml",
    )
    with open(src_params) as f:
        content = f.read()
    content = content.replace(
        "publish_car_blocking_window_markers: false",
        "publish_car_blocking_window_markers: true",
    )
    content = content.replace(
        "publish_parking_slot_markers: false",
        "publish_parking_slot_markers: true",
    )
    patched_params = os.path.join(
        tempfile.gettempdir(),
        "obstacle_roi_filter_path_sign.car_blocking.yaml",
    )
    with open(patched_params, "w") as f:
        f.write(content)

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(base_launch_file),
            launch_arguments=[
                ("obstacle_roi_filter_executable", "obstacle_roi_filter_cpp_node"),
                ("use_gps", "false"),
                ("roi_filter_params_file", patched_params),
            ],
        ),
    ])
