#!/usr/bin/env python3
"""
Launch lane detection and control nodes together.
Usage: ros2 launch <package> lane_follow.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    # CameraNode = Node(
    #     package="perception",
    #     executable="CameraProcessing",
    #     name="CameraProcessing_node",
    #     output="screen",
    # )

    PlanningNode = Node(
        package="planning",
        executable="global_planning",
        name="global_planning_node",
        output="screen",
    )

    controlNode = Node(
        package="control",
        executable="global_control_node",
        name="global_control_node",
        output="screen",
    )

    return LaunchDescription([PlanningNode, controlNode])
