#!/usr/bin/env python3

from pathlib import Path

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = Path(__file__).resolve().parent.parent
    simple_config = str(pkg_share / "config" / "simple_parking_real.yaml")

    orchestrator = Node(
        package="parking_system",
        executable="simple_parking_orchestrator.py",
        name="simple_parking_orchestrator",
        output="screen",
        output_format="{line}",
        parameters=[simple_config, {"config_file": simple_config}],
    )
    detector = Node(
        package="parking_system",
        executable="vehicle_detector.py",
        name="vehicle_detector",
        output="log",
        parameters=[simple_config],
    )
    adapter = Node(
        package="parking_system",
        executable="legacy_command_to_ackermann.py",
        name="legacy_command_to_ackermann",
        output="log",
        parameters=[simple_config],
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable("RCUTILS_CONSOLE_OUTPUT_FORMAT", "{message}"),
            orchestrator,
            detector,
            adapter,
        ]
    )
