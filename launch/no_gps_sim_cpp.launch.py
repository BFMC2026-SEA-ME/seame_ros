#!/usr/bin/env python3
"""no_gps_sim_cpp: no_gps_sim.launch.py의 C++ obstacle_roi_filter 변종.

no_gps_sim.launch.py 와 동일한 시뮬레이션/디버그 설정에서
obstacle_roi_filter executable 만 C++ 노드(obstacle_roi_filter_cpp_node)로
교체하여 total_system_path_sign_cpp.launch.py 의 동작을 시뮬레이션에서
검증할 수 있게 한다.

Usage:
  ros2 launch seame_ros no_gps_sim_cpp.launch.py
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory


def _write_params_override(source_path: str, overrides: dict, prefix: str) -> str:
    with open(source_path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}

    params = data.setdefault("/**", {}).setdefault("ros__parameters", {})
    params.update(overrides)

    fd, output_path = tempfile.mkstemp(prefix=prefix, suffix=".yaml")
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
    return output_path


def _enable_rviz_topic_displays(source_path: str) -> str:
    with open(source_path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}

    def enable(node) -> None:
        if isinstance(node, dict):
            topic = node.get("Topic")
            topic_value = topic.get("Value") if isinstance(topic, dict) else None
            if topic_value in ("/yolo/roi_debug", "/car_blocking_window_markers"):
                node["Enabled"] = True
                node["Value"] = True
                if topic_value == "/car_blocking_window_markers":
                    node["Namespaces"] = {"car_blocking_window": True}
            for value in node.values():
                enable(value)
        elif isinstance(node, list):
            for value in node:
                enable(value)

    enable(data)

    fd, output_path = tempfile.mkstemp(prefix="no_gps_sim_cpp_rviz_", suffix=".rviz")
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
    return output_path


def generate_launch_description() -> LaunchDescription:
    perception2_share = get_package_share_directory("perception_2")
    source_yolo_params = os.path.join(perception2_share, "params", "yolo_fusion.yaml")
    path_sign_params = os.path.join(
        perception2_share, "params", "obstacle_roi_filter_path_sign.yaml"
    )
    rviz_config = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "rviz", "global_follow.rviz")
    )

    yolo_debug_params = _write_params_override(
        source_yolo_params,
        {
            "publish_debug_image": True,
            "debug_image_topic": "/yolo/roi_debug",
        },
        "no_gps_sim_cpp_yolo_",
    )
    roi_debug_params = _write_params_override(
        path_sign_params,
        {
            "publish_car_blocking_window_markers": True,
            "car_blocking_window_show_rejected": True,
        },
        "no_gps_sim_cpp_roi_",
    )
    rviz_debug_config = _enable_rviz_topic_displays(rviz_config)

    base_launch_file = os.path.join(
        os.path.dirname(__file__), "total_system.launch.py"
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(base_launch_file),
            launch_arguments=[
                ("yolo_params_file", yolo_debug_params),
                ("roi_filter_params_file", roi_debug_params),
                ("obstacle_roi_filter_executable", "obstacle_roi_filter_cpp_node"),
                ("rviz_config", rviz_debug_config),
                ("engine_path", "/home/dongmin/seame/seame_ros/bisenet.trt"),
                ("use_gps", "false"),
                ("use_sim_time", "true"),
                ("use_rviz", "true"),
            ],
        ),
    ])
