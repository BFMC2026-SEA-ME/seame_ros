#!/usr/bin/env python3
"""
Launch global planning and control nodes together.
Usage: ros2 launch <package> global_follow.launch.py [use_rviz:=true] [use_map_odom:=true]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description() -> LaunchDescription:
    # CameraNode = Node(
    #     package="perception",
    #     executable="CameraProcessing",
    #     name="CameraProcessing_node",
    #     output="screen",
    # )

    use_map_odom_arg = DeclareLaunchArgument(
        "use_map_odom",
        default_value="true",
        description="Publish static map->odom transform from path start",
    )
    map_odom_x_arg = DeclareLaunchArgument(
        "map_odom_x",
        default_value="0.0",
        description="map->odom x offset (added to path start)",
    )
    map_odom_y_arg = DeclareLaunchArgument(
        "map_odom_y",
        default_value="0.0",
        description="map->odom y offset (added to path start)",
    )
    map_odom_yaw_arg = DeclareLaunchArgument(
        "map_odom_yaw",
        default_value="0.0",
        description="map->odom yaw offset (rad, added to path start yaw)",
    )
    map_odom_use_path_yaw_arg = DeclareLaunchArgument(
        "map_odom_use_path_yaw",
        default_value="true",
        description="Use path start yaw when publishing map->odom",
    )

    PlanningNode = Node(
        package="planning",
        executable="global_planning",
        name="global_planning_node",
        output="screen",
        parameters=[{
            "publish_map_odom_tf": LaunchConfiguration("use_map_odom"),
            "map_odom_x_offset": LaunchConfiguration("map_odom_x"),
            "map_odom_y_offset": LaunchConfiguration("map_odom_y"),
            "map_odom_yaw_offset": LaunchConfiguration("map_odom_yaw"),
            "map_odom_use_path_yaw": LaunchConfiguration("map_odom_use_path_yaw"),
        }],
    )

    config_path = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src", "Params", "config.yaml"))
    rviz_config_path = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "rviz", "global_follow.rviz"))

    controlNode = Node(
        package="control",
        executable="global_control_node",
        name="global_control_node",
        output="screen",
        parameters=[{"config_file": config_path}],
    )

    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="false",
        description="Launch RViz for visualization",
    )
    rviz_config_arg = DeclareLaunchArgument(
        "rviz_config",
        default_value=rviz_config_path,
        description="RViz config file",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    return LaunchDescription([
        use_rviz_arg,
        rviz_config_arg,
        use_map_odom_arg,
        map_odom_x_arg,
        map_odom_y_arg,
        map_odom_yaw_arg,
        map_odom_use_path_yaw_arg,
        PlanningNode,
        controlNode,
        rviz_node,
    ])
