#!/usr/bin/env python3

from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = Path(__file__).resolve().parent.parent
    real_config = str(pkg_share / "config" / "topics_real.yaml")

    orchestrator = Node(
        package="parking_system",
        executable="parking_orchestrator.py",
        name="parking_orchestrator",
        output="screen",
        parameters=[real_config],
    )
    detector = Node(
        package="parking_system",
        executable="vehicle_detector.py",
        name="vehicle_detector",
        output="screen",
        parameters=[real_config],
    )
    sign_trigger = Node(
        package="parking_system",
        executable="parking_sign_trigger.py",
        name="parking_sign_trigger",
        output="screen",
        parameters=[real_config],
    )
    adapter = Node(
        package="parking_system",
        executable="legacy_command_to_ackermann.py",
        name="legacy_command_to_ackermann",
        output="screen",
        parameters=[real_config],
    )

    return LaunchDescription([
        orchestrator,
        detector,
        sign_trigger,
        adapter,
    ])
