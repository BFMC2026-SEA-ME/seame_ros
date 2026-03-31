#!/usr/bin/env python3

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = Path(__file__).resolve().parent.parent
    sim_config = str(pkg_share / "config" / "topics_sim.yaml")
    real_config = str(pkg_share / "config" / "topics_real.yaml")

    use_sim_topics_arg = DeclareLaunchArgument(
        "use_sim_topics",
        default_value="false",
        description="If true, run simulation topic profile. If false, run real-car profile.",
    )

    orchestrator_sim = Node(
        package="parking_system",
        executable="parking_orchestrator.py",
        name="parking_orchestrator",
        output="screen",
        parameters=[sim_config],
        condition=IfCondition(LaunchConfiguration("use_sim_topics")),
    )
    detector_sim = Node(
        package="parking_system",
        executable="vehicle_detector.py",
        name="vehicle_detector",
        output="screen",
        parameters=[sim_config],
        condition=IfCondition(LaunchConfiguration("use_sim_topics")),
    )

    orchestrator_real = Node(
        package="parking_system",
        executable="parking_orchestrator.py",
        name="parking_orchestrator",
        output="screen",
        parameters=[real_config],
        condition=UnlessCondition(LaunchConfiguration("use_sim_topics")),
    )
    detector_real = Node(
        package="parking_system",
        executable="vehicle_detector.py",
        name="vehicle_detector",
        output="screen",
        parameters=[real_config],
        condition=UnlessCondition(LaunchConfiguration("use_sim_topics")),
    )
    sign_trigger_sim = Node(
        package="parking_system",
        executable="parking_sign_trigger.py",
        name="parking_sign_trigger",
        output="screen",
        parameters=[sim_config],
        condition=IfCondition(LaunchConfiguration("use_sim_topics")),
    )
    sign_trigger_real = Node(
        package="parking_system",
        executable="parking_sign_trigger.py",
        name="parking_sign_trigger",
        output="screen",
        parameters=[real_config],
        condition=UnlessCondition(LaunchConfiguration("use_sim_topics")),
    )
    adapter_real = Node(
        package="parking_system",
        executable="legacy_command_to_ackermann.py",
        name="legacy_command_to_ackermann",
        output="screen",
        parameters=[real_config],
        condition=UnlessCondition(LaunchConfiguration("use_sim_topics")),
    )

    return LaunchDescription([
        use_sim_topics_arg,
        orchestrator_sim,
        detector_sim,
        orchestrator_real,
        detector_real,
        sign_trigger_sim,
        sign_trigger_real,
        adapter_real,
    ])
