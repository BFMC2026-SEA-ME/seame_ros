#!/usr/bin/env python3

import random

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Same parking obstacle set used in sim_pkg.
PARKING_OBSTACLES = [
    {"name": "parking_ob_01", "x": 9.44, "y": 1.2933, "z": 0.032939, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
    {"name": "parking_ob_02", "x": 9.44, "y": 0.5655, "z": 0.032939, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
    {"name": "parking_ob_03", "x": 10.229, "y": 1.2933, "z": 0.032939, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
    {"name": "parking_ob_04", "x": 10.229, "y": 0.5655, "z": 0.032939, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
    {"name": "parking_ob_05", "x": 11.018, "y": 1.2933, "z": 0.032939, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
    {"name": "parking_ob_06", "x": 11.018, "y": 0.5655, "z": 0.032939, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
    {"name": "parking_ob_07", "x": 11.807, "y": 1.2933, "z": 0.032939, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
    {"name": "parking_ob_08", "x": 11.807, "y": 0.5655, "z": 0.032939, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
    {"name": "parking_ob_09", "x": 12.596, "y": 1.2933, "z": 0.032939, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
    {"name": "parking_ob_10", "x": 12.596, "y": 0.5655, "z": 0.032939, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
]


def _build_launch(context):
    empty_slot_idx = int(LaunchConfiguration("empty_slot_idx").perform(context))
    direction = str(LaunchConfiguration("dir").perform(context)).strip().lower()

    parking_slot_x = [9.44, 10.229, 11.018, 11.807, 12.596]
    left_y = 1.2933
    right_y = 0.5655

    if direction not in ("none", "left", "right"):
        raise RuntimeError("dir must be one of: none, left, right")

    if empty_slot_idx >= 0:
        if empty_slot_idx >= len(parking_slot_x):
            raise RuntimeError(
                f"empty_slot_idx out of range: {empty_slot_idx}. "
                f"Valid range is 0..{len(parking_slot_x) - 1}."
            )
        empty_x = parking_slot_x[empty_slot_idx]
        selected_obstacles = []
        for ob in PARKING_OBSTACLES:
            x = float(ob["x"])
            y = float(ob["y"])
            same_slot = abs(x - float(empty_x)) <= 1e-6
            if not same_slot:
                selected_obstacles.append(ob)
                continue

            # dir=none: empty both, dir=left: empty left, dir=right: empty right
            if direction == "none":
                continue
            if direction == "left":
                if abs(y - right_y) <= 1e-6:
                    selected_obstacles.append(ob)
                continue
            if direction == "right":
                if abs(y - left_y) <= 1e-6:
                    selected_obstacles.append(ob)
                continue
    else:
        selected_obstacles = random.sample(PARKING_OBSTACLES, min(5, len(PARKING_OBSTACLES)))

    models_pkg = get_package_share_directory("models_pkg")
    model_file = f"{models_pkg}/rcCar_assembly_obstacle/model.sdf"

    actions = []
    delay = 1.0
    for ob in selected_obstacles:
        node = Node(
            package="gazebo_ros",
            executable="spawn_entity.py",
            name=ob["name"],
            output="screen",
            arguments=[
                "-file",
                model_file,
                "-entity",
                ob["name"],
                "-x",
                f"{ob['x']}",
                "-y",
                f"{ob['y']}",
                "-z",
                f"{ob['z']}",
                "-R",
                f"{ob['roll']}",
                "-P",
                f"{ob['pitch']}",
                "-Y",
                f"{ob['yaw']}",
            ],
        )
        actions.append(TimerAction(period=delay, actions=[node]))
        delay += 0.4

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "empty_slot_idx",
                default_value="-1",
                description="0-based slot index to customize (0..4). -1 means random-5 mode.",
            ),
            DeclareLaunchArgument(
                "dir",
                default_value="none",
                description="For selected slot: none=empty both, left=empty left keep right, right=empty right keep left",
            ),
            OpaqueFunction(function=_build_launch),
        ]
    )

