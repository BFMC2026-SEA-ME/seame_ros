#!/usr/bin/env python3
"""
기존 global_follow.launch.py (img --> hsv --> ipm --> pf )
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


def _prompt_node_id(prompt: str) -> str:
    while True:
        raw = input(prompt).strip()
        if raw:
            return raw
        print("Node ID cannot be empty. Please enter a valid node number.")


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
    manual_start_node_id = LaunchConfiguration("planning_manual_start_node_id").perform(context).strip()
    serial_port = LaunchConfiguration("serial_port").perform(context)
    baud_rate = int(LaunchConfiguration("baud_rate").perform(context))
    quality_threshold = int(LaunchConfiguration("quality_threshold").perform(context))

    if planning_mode == "default" and not use_gps:
        if not manual_start_node_id:
            print(
                "\n[global_planning default mode] GPS is disabled. "
                "Enter the start node ID (from track3.graphml)."
            )
            try:
                manual_start_node_id = _prompt_node_id("  start node ID: ")
            except EOFError as exc:
                raise RuntimeError(
                    "Manual start input is not available in this terminal. "
                    "Pass planning_manual_start_node_id:=<node_id> instead."
                ) from exc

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
                "planning_manual_start_node_id": manual_start_node_id,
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

    delayed_nodes = [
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
    ]

    if use_gps:
        serial_node = Node(
            package="perception",
            executable="localization_serial_node.py",
            name="localization_serial_node",
            output="screen",
            parameters=[{
                "serial_port": serial_port,
                "baud_rate": baud_rate,
                "quality_threshold": quality_threshold,
                "gps_topic": "/gps",
                "frame_id": "map",
            }],
        )
        delayed_nodes.insert(0, TimerAction(period=0.0, actions=[serial_node]))

    launch_remaining_nodes = RegisterEventHandler(
        OnProcessStart(
            target_action=map_making,
            on_start=delayed_nodes,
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
    serial_port_arg = DeclareLaunchArgument(
        "serial_port",
        default_value="/dev/ttyUSB0",
        description="USB serial port for localization device",
    )
    baud_rate_arg = DeclareLaunchArgument(
        "baud_rate",
        default_value="115200",
        description="Baud rate for localization serial device",
    )
    quality_threshold_arg = DeclareLaunchArgument(
        "quality_threshold",
        default_value="30",
        description="Minimum quality (0-100) to publish GPS pose",
    )
    planning_mode_arg = DeclareLaunchArgument(
        "planning_mode",
        default_value="default",
        description="Planning mode: default | click_node | parking",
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
    planning_manual_start_node_id_arg = DeclareLaunchArgument(
        "planning_manual_start_node_id",
        default_value="",
        description="track3.graphml 노드 번호로 초기 위치 지정 (use_gps=false, planning_mode=default 시 사용)",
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
        serial_port_arg,
        baud_rate_arg,
        quality_threshold_arg,
        planning_mode_arg,
        # parking parameters
        # ===========================
        planning_parking_path_file_arg,
        planning_parking_mode_enter_topic_arg,
        planning_parking_mode_exit_topic_arg,
        # ===========================
        planning_manual_start_node_id_arg,
        lane_change_params_file_arg,
        runtime_nodes,
    ])
