#!/usr/bin/env python3

from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = Path(__file__).resolve().parent.parent
    real_config = str(pkg_share / "config" / "simple_parking_real.yaml")

    node = Node(
        package="parking_system",
        executable="simple_parking_orchestrator.py",
        name="simple_parking_orchestrator",
        output="screen",
        parameters=[real_config, {"config_file": real_config}],
    )

    return LaunchDescription(
        [
            node,
        ]
    )
