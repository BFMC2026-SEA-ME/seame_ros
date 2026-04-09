#!/usr/bin/env python3

from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = Path(__file__).resolve().parent.parent
    real_config = str(pkg_share / "config" / "checkpoint_probe_real.yaml")

    probe = Node(
        package="parking_system",
        executable="parking_checkpoint_probe.py",
        name="parking_checkpoint_probe",
        output="screen",
        parameters=[real_config],
    )

    return LaunchDescription(
        [
            probe,
        ]
    )
