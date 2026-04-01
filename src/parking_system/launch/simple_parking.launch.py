#!/usr/bin/env python3

from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = Path(__file__).resolve().parent.parent
    simple_config = str(pkg_share / "config" / "simple_parking_real.yaml")
    topics_config = str(pkg_share / "config" / "topics_real.yaml")

    orchestrator = Node(
        package="parking_system",
        executable="simple_parking_orchestrator.py",
        name="simple_parking_orchestrator",
        output="screen",
        parameters=[simple_config, {"config_file": simple_config}],
    )
    detector = Node(
        package="parking_system",
        executable="vehicle_detector.py",
        name="vehicle_detector",
        output="screen",
        parameters=[topics_config],
    )
    adapter = Node(
        package="parking_system",
        executable="legacy_command_to_ackermann.py",
        name="legacy_command_to_ackermann",
        output="screen",
        parameters=[topics_config, simple_config],
    )

    return LaunchDescription(
        [
            orchestrator,
            detector,
            adapter,
        ]
    )
