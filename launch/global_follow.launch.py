#!/usr/bin/env python3
"""
Launch global planning and control nodes together.
Usage: ros2 launch <package> global_follow.launch.py [use_rviz:=true] [use_map_odom:=true]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory


def _parse_bool(value: str) -> bool:
    return value.strip().lower() in ("1", "true", "yes", "on")


def _prompt_float(prompt: str) -> float:
    while True:
        raw = input(prompt).strip()
        try:
            return float(raw)
        except ValueError:
            print(f"Invalid number: '{raw}'. Please enter a float value.")


def _build_runtime_nodes(
    context,
    *,
    lane_filtering_param: str,
    map_image_name: str,
    config_path: str,
    rviz_config_path: str,
):
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_rviz = LaunchConfiguration("use_rviz")

    planning_mode = LaunchConfiguration("planning_mode").perform(context).strip().lower()
    use_gps = _parse_bool(LaunchConfiguration("use_gps").perform(context))
    manual_start_x_raw = LaunchConfiguration("planning_manual_start_x").perform(context).strip()
    manual_start_y_raw = LaunchConfiguration("planning_manual_start_y").perform(context).strip()

    manual_start_enabled = False
    manual_start_x = 0.0
    manual_start_y = 0.0

    if planning_mode == "default" and not use_gps:
        if bool(manual_start_x_raw) != bool(manual_start_y_raw):
            raise RuntimeError(
                "Both planning_manual_start_x and planning_manual_start_y must be provided together."
            )

        if manual_start_x_raw and manual_start_y_raw:
            try:
                manual_start_x = float(manual_start_x_raw)
                manual_start_y = float(manual_start_y_raw)
            except ValueError as exc:
                raise RuntimeError(
                    "planning_manual_start_x/y must be valid float values."
                ) from exc
        else:
            print(
                "\n[global_planning default mode] GPS is disabled. "
                "Enter an approximate current start position in map coordinates."
            )
            try:
                manual_start_x = _prompt_float("  start x [m]: ")
                manual_start_y = _prompt_float("  start y [m]: ")
            except EOFError as exc:
                raise RuntimeError(
                    "Manual start input is not available in this terminal. "
                    "Pass planning_manual_start_x:=... planning_manual_start_y:=... instead."
                ) from exc

        manual_start_enabled = True

    lane_detection_params = [{
        "use_sim_time": use_sim_time,
        "config_file": lane_filtering_param,
    }]
    lane_detection_ipm = Node(
        package="perception",
        executable="ipm_lane_detection_cpp",
        name="lane_detection",
        parameters=lane_detection_params,
    )

    pf_localizer = Node(
        package="perception",
        executable="lane_pf_localizer",
        name="LanePFLocalizer",
        parameters=[{
            "use_sim_time": use_sim_time,
            "use_gps": LaunchConfiguration("use_gps"),
            "publish_visual_debug_topics": use_rviz,
        }],
        remappings=[('/global_path', '/control_path')],
    )

    map_making = Node(
        package="perception",
        executable="lab_map_making.py",
        name="map_making",
        output="screen",
        parameters=[{
            "image_path": map_image_name,
            "publish_map_to_odom_tf": False,
            "use_sim_time": use_sim_time,
        }],
    )

    # patch 파라미터 yaml — global_planning이 in-process patch를 수행한다.
    # src/Params 통합 (planning_2 폐기 후).
    repo_root = Path(__file__).resolve().parent.parent
    params_dir = repo_root / "src" / "Params"
    patcher_yaml_path = str(params_dir / "obstacle_path_patcher.yaml")

    # PathProgressTracker (edge_tracker 흡수) 파라미터 yaml.
    # 빠지면 lane_change_node_ranges 가 빈 상태가 되어 in_lane_change_zone 이
    # 항상 False 로 발행된다. 실차 default = lab_lane_change.yaml.
    lane_change_yaml_path = LaunchConfiguration(
        "lane_change_params_file"
    ).perform(context)

    planning_node = Node(
        package="planning",
        executable="global_planning",
        name="global_planning_node",
        output="screen",
        parameters=[
            patcher_yaml_path,
            lane_change_yaml_path,
            {
                "use_sim_time": use_sim_time,
                "config_file": config_path,
                "use_gps": LaunchConfiguration("use_gps"),
                "planning_manual_start_enabled": manual_start_enabled,
                "planning_manual_start_x": manual_start_x,
                "planning_manual_start_y": manual_start_y,
                "publish_map_odom_tf": LaunchConfiguration("use_map_odom"),
                "map_odom_x_offset": LaunchConfiguration("map_odom_x"),
                "map_odom_y_offset": LaunchConfiguration("map_odom_y"),
                "map_odom_yaw_offset": LaunchConfiguration("map_odom_yaw"),
                "map_odom_use_path_yaw": LaunchConfiguration("map_odom_use_path_yaw"),
                "planning_mode": LaunchConfiguration("planning_mode"),
                # parking parameters
                # ===========================
                "planning_parking_path_file": LaunchConfiguration("planning_parking_path_file"),
                "planning_parking_mode_enter_topic": LaunchConfiguration("planning_parking_mode_enter_topic"),
                "planning_parking_mode_exit_topic": LaunchConfiguration("planning_parking_mode_exit_topic"),
                # ===========================
                "publish_start_goal_markers": use_rviz,
            },
        ],
    )

    control_node = Node(
        package="control",
        executable="global_control_node",
        name="global_control_node",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "config_file": config_path,
            "pose_topic": "/global_pose",
            "path_topic": "/control_path",
            "planning_mode": LaunchConfiguration("planning_mode"),
            "parking_mode_enter_topic": LaunchConfiguration("planning_parking_mode_enter_topic"),
            "parking_mode_exit_topic": LaunchConfiguration("planning_parking_mode_exit_topic"),
            "publish_markers": use_rviz,
            "control_debug_logs": LaunchConfiguration("control_debug_logs"),
        }],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        condition=IfCondition(use_rviz),
    )

    lane_detection_start_delay = float(
        LaunchConfiguration("lane_detection_start_delay").perform(context)
    )
    pf_localizer_start_delay = float(
        LaunchConfiguration("pf_localizer_start_delay").perform(context)
    )
    planning_start_delay = float(
        LaunchConfiguration("planning_start_delay").perform(context)
    )
    control_start_delay = float(
        LaunchConfiguration("control_start_delay").perform(context)
    )
    rviz_start_delay = float(
        LaunchConfiguration("rviz_start_delay").perform(context)
    )

    launch_remaining_nodes = RegisterEventHandler(
        OnProcessStart(
            target_action=map_making,
            on_start=[
                TimerAction(
                    period=lane_detection_start_delay,
                    actions=[lane_detection_ipm],
                ),
                TimerAction(
                    period=pf_localizer_start_delay,
                    actions=[pf_localizer],
                ),
                TimerAction(
                    period=planning_start_delay,
                    actions=[planning_node],
                ),
                TimerAction(
                    period=control_start_delay,
                    actions=[control_node],
                ),
                TimerAction(
                    period=rviz_start_delay,
                    actions=[rviz_node],
                ),
            ],
        )
    )

    return [map_making, launch_remaining_nodes]


def generate_launch_description() -> LaunchDescription:

    use_map_odom_arg = DeclareLaunchArgument(
        "use_map_odom",
        default_value="false",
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
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation time (true for rosbag --clock)",
    )
    control_debug_logs_arg = DeclareLaunchArgument(
        "control_debug_logs",
        default_value="false",
        description="Enable non-steer debug/info logs for global_control_node",
    )
    lane_detection_start_delay_arg = DeclareLaunchArgument(
        "lane_detection_start_delay",
        default_value="0.4",
        description="Delay before starting lane_detection after map_making starts [s]",
    )
    pf_localizer_start_delay_arg = DeclareLaunchArgument(
        "pf_localizer_start_delay",
        default_value="0.8",
        description="Delay before starting lane_pf_localizer after map_making starts [s]",
    )
    planning_start_delay_arg = DeclareLaunchArgument(
        "planning_start_delay",
        default_value="1.2",
        description="Delay before starting global_planning after map_making starts [s]",
    )
    control_start_delay_arg = DeclareLaunchArgument(
        "control_start_delay",
        default_value="1.6",
        description="Delay before starting global_control_node after map_making starts [s]",
    )
    rviz_start_delay_arg = DeclareLaunchArgument(
        "rviz_start_delay",
        default_value="2.0",
        description="Delay before starting RViz after map_making starts [s]",
    )
    use_gps_arg = DeclareLaunchArgument(
        "use_gps",
        default_value="false",
        description="Enable GPS-assisted localization in lane_pf_localizer",
    )
    planning_mode_arg = DeclareLaunchArgument(
        "planning_mode",
        default_value="default",
        description="Planning mode: default | click_node | local | parking",
    )
    # parking parameters
    # ===========================
    planning_parking_path_file_arg = DeclareLaunchArgument(
        "planning_parking_path_file",
        default_value="src/lab_parking_system/config/parking_path_391_536.csv",
        description="Parking mode precomputed path file.",
    )
    planning_parking_mode_enter_topic_arg = DeclareLaunchArgument(
        "planning_parking_mode_enter_topic",
        default_value="/parking/mode_enter",
        description="Runtime parking mode enter topic (std_msgs/Bool).",
    )
    planning_parking_mode_exit_topic_arg = DeclareLaunchArgument(
        "planning_parking_mode_exit_topic",
        default_value="/parking/mode_exit",
        description="Runtime parking mode exit topic (std_msgs/Bool).",
    )
    # ===========================
    planning_manual_start_x_arg = DeclareLaunchArgument(
        "planning_manual_start_x",
        default_value="",
        description="Optional manual start x for default mode when use_gps=false",
    )
    planning_manual_start_y_arg = DeclareLaunchArgument(
        "planning_manual_start_y",
        default_value="",
        description="Optional manual start y for default mode when use_gps=false",
    )

    repo_root_outer = Path(__file__).resolve().parent.parent
    default_lane_change_yaml = str(
        repo_root_outer / "src" / "Params" / "lab_lane_change.yaml"
    )
    lane_change_params_file_arg = DeclareLaunchArgument(
        "lane_change_params_file",
        default_value=default_lane_change_yaml,
        description=(
            "lane_change yaml — global_planning(zone params) 가 사용. "
            "default = lab_lane_change.yaml. sim 환경: sim_lane_change.yaml 로 override."
        ),
    )

    perception_share = get_package_share_directory("perception")
    repo_root = Path(__file__).resolve().parent.parent
    params_dir = repo_root / "src" / "Params"
    lane_filtering_param = str(params_dir / "lane_filtering.yaml")
    if not os.path.exists(lane_filtering_param):
        lane_filtering_param = os.path.join(perception_share, "config", "lane_filtering.yaml")

    map_image_name = "lab_track.pgm"
    config_path = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "src", "Params", "config.yaml")
    )
    rviz_config_path = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "rviz", "global_follow.rviz")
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

    runtime_nodes = OpaqueFunction(
        function=_build_runtime_nodes,
        kwargs={
            "lane_filtering_param": lane_filtering_param,
            "map_image_name": map_image_name,
            "config_path": config_path,
            "rviz_config_path": rviz_config_path,
        },
    )

    return LaunchDescription([
        use_rviz_arg,
        rviz_config_arg,
        use_map_odom_arg,
        map_odom_x_arg,
        map_odom_y_arg,
        map_odom_yaw_arg,
        map_odom_use_path_yaw_arg,
        use_sim_time_arg,
        control_debug_logs_arg,
        lane_detection_start_delay_arg,
        pf_localizer_start_delay_arg,
        planning_start_delay_arg,
        control_start_delay_arg,
        rviz_start_delay_arg,
        use_gps_arg,
        planning_mode_arg,
        # parking parameters
        # ===========================
        planning_parking_path_file_arg,
        planning_parking_mode_enter_topic_arg,
        planning_parking_mode_exit_topic_arg,
        # ===========================
        planning_manual_start_x_arg,
        planning_manual_start_y_arg,
        lane_change_params_file_arg,
        runtime_nodes,
    ])
