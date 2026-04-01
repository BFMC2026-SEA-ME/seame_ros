#!/usr/bin/env python3

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = Path(__file__).resolve().parent.parent
    sim_config = str(pkg_share / "config" / "checkpoint_probe_sim.yaml")
    real_config = str(pkg_share / "config" / "checkpoint_probe_real.yaml")

    use_sim_topics_arg = DeclareLaunchArgument(
        "use_sim_topics",
        default_value="false",
        description="If true, run simulation topic profile. If false, run real-car profile.",
    )

    probe_sim = Node(
        package="parking_system",
        executable="parking_checkpoint_probe.py",
        name="parking_checkpoint_probe",
        output="screen",
        parameters=[sim_config],
        condition=IfCondition(LaunchConfiguration("use_sim_topics")),
    )

    probe_real = Node(
        package="parking_system",
        executable="parking_checkpoint_probe.py",
        name="parking_checkpoint_probe",
        output="screen",
        parameters=[real_config],
        condition=UnlessCondition(LaunchConfiguration("use_sim_topics")),
    )

    return LaunchDescription(
        [
            use_sim_topics_arg,
            probe_sim,
            probe_real,
        ]
    )

