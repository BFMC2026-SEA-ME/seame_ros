#!/usr/bin/env python3

from pathlib import Path

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = Path(__file__).resolve().parent.parent
    simple_config = str(pkg_share / "config" / "simple_parking_bfmc.yaml")

    orchestrator = Node(
        package="bfmc_parking_system",
        executable="bfmc_parking_orchestrator.py",
        name="bfmc_parking_orchestrator",
        output="screen",
        output_format="{line}",
        parameters=[simple_config, {"config_file": simple_config}],
    )
    # v6: depth ROI 기반 옛 detector 는 obstacle_roi_filter 가 대체. 실행 제외.
    # fallback 복귀 시 아래 블록과 LaunchDescription 의 detector 항목을 부활시키면 됨.
    # detector = Node(
    #     package="bfmc_parking_system",
    #     executable="bfmc_vehicle_detector.py",
    #     name="bfmc_vehicle_detector",
    #     output="log",
    #     parameters=[simple_config],
    # )
    adapter = Node(
        package="bfmc_parking_system",
        executable="bfmc_legacy2ackermann.py",
        name="bfmc_legacy2ackermann",
        output="log",
        parameters=[simple_config],
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable("RCUTILS_CONSOLE_OUTPUT_FORMAT", "{message}"),
            orchestrator,
            adapter,
        ]
    )
