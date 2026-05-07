#!/usr/bin/env python3
"""
total_system: dl_global_follow + perception_2/sim.launch.py 통합본.

DL 차선 (BiSeNet → IPM → PF) + planning + control + EKF 에 더해
perception_2 의 obj_detect (TRT YOLO) / obstacle_roi_filter / traffic_light_selector
까지 한 launch 로 띄운다. perception_2/sim.launch.py 는 별도 실행할 필요 없음.

GPU 메모리 충돌 회피를 위해 obj_detect 는 BiSeNet 로드 완료 이후(default 10s) 시작.

Usage:
  ros2 launch seame_ros total_system.launch.py [device:=cuda] [use_rviz:=true]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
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


def _create_obj_detect_node(context, yolo_params):
    engine_path = LaunchConfiguration('engine_path').perform(context).strip()
    yolo_params_file = yolo_params.perform(context)

    parameters = [
        yolo_params_file,
        {'use_sim_time': LaunchConfiguration('use_sim_time')},
    ]

    if engine_path:
        parameters.append({'engine_path': engine_path})

    return [
        Node(
            package='perception_2',
            executable='new_obj_detect_lane_node',
            name='obj_detect',
            output='screen',
            emulate_tty=True,
            parameters=parameters,
        )
    ]


def _build_runtime_nodes(
    context,
    *,
    lane_filtering_param: str,
    model_pth_path: str,
    map_image_name: str,
    config_path: str,
    rviz_config_path: str,
):
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_rviz = LaunchConfiguration("use_rviz")
    device = LaunchConfiguration("device").perform(context).strip()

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

    # BiSeNet 추론 노드 (Python): perspective 이진 마스크를 /lane_mask_perspective 로 발행
    bisenet_node = Node(
        package="perception",
        executable="bisenet_lane_node.py",
        name="bisenet_lane_node",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "model_path": model_pth_path,
            "device": device,
            "n_classes": 3,
            "model_width": 640,
            "model_height": 352,
        }],
    )

    # C++ IPM 노드: DL 마스크를 BEV 변환해 /lane_points_base 발행 (use_dl_mask=true)
    lane_detection_ipm = Node(
        package="perception",
        executable="ipm_lane_detection_model",
        name="lane_detection",
        parameters=[{
            "use_sim_time": use_sim_time,
            "config_file": lane_filtering_param,
            "use_dl_mask": True,
        }],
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
        executable="bfmc_map_making.py",
        name="map_making",
        output="screen",
        parameters=[{
            "image_path": map_image_name,
            "publish_map_to_odom_tf": False,  # map->odom TF는 global_planning에서 publish한다 (map->odom=path start pose)
            "use_sim_time": use_sim_time,
        }],
    )

    repo_root = Path(__file__).resolve().parent.parent
    params_dir = repo_root / "src" / "Params"
    patcher_yaml_path = str(params_dir / "obstacle_path_patcher.yaml")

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
                "planning_parking_path_file": LaunchConfiguration("planning_parking_path_file"),
                "planning_parking_mode_enter_topic": LaunchConfiguration("planning_parking_mode_enter_topic"),
                "planning_parking_mode_exit_topic": LaunchConfiguration("planning_parking_mode_exit_topic"),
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

    # ── perception_2 노드 (sim.launch.py 에서 이식) ────────────────────────────
    yolo_params = LaunchConfiguration("yolo_params_file")
    roi_filter_params = LaunchConfiguration("roi_filter_params_file")

    obj_detect = OpaqueFunction(
        function=lambda ctx: _create_obj_detect_node(ctx, yolo_params)
    )

    obstacle_roi_filter = Node(
        package="perception_2",
        executable="obstacle_roi_filter.py",
        name="obstacle_roi_filter",
        parameters=[
            roi_filter_params,
            {"use_sim_time": use_sim_time},
        ],
        output="screen",
        emulate_tty=True,
    )

    traffic_light_selector = Node(
        package="perception_2",
        executable="traffic_light_selector.py",
        name="traffic_light_selector",
        parameters=[{
            "raw_traffic_topic": "/traffic_color",
            "nearest_color_topic": "/traffic_color_nearest",
            "pf_pose_topic": "/global_pose",
            "use_sim_time": use_sim_time,
        }],
        output="screen",
        emulate_tty=True,
    )

    # tracking_node 는 sim.launch.py 와 동일하게 미실행 (use_tracked_objects=false 운용).
    # 활성화 시: tracking_sim.yaml 정의 후 Node 생성 + on_start 리스트에 TimerAction 추가.
    # ──────────────────────────────────────────────────────────────────────────

    bisenet_start_delay = float(
        LaunchConfiguration("bisenet_start_delay").perform(context)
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
    obstacle_roi_filter_start_delay = float(
        LaunchConfiguration("obstacle_roi_filter_start_delay").perform(context)
    )
    traffic_light_selector_start_delay = float(
        LaunchConfiguration("traffic_light_selector_start_delay").perform(context)
    )
    obj_detect_start_delay = float(
        LaunchConfiguration("obj_detect_start_delay").perform(context)
    )

    launch_remaining_nodes = RegisterEventHandler(
        OnProcessStart(
            target_action=map_making,
            on_start=[
                # bisenet을 먼저 시작해 모델 로드 시간을 확보한다.
                TimerAction(
                    period=bisenet_start_delay,
                    actions=[bisenet_node],
                ),
                # C++ IPM 노드는 bisenet이 /lane_mask_perspective 발행을 시작한 뒤 구독한다.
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
                # perception_2: /global_pose 의존 노드는 PF·planning 직후 시작.
                TimerAction(
                    period=obstacle_roi_filter_start_delay,
                    actions=[obstacle_roi_filter],
                ),
                TimerAction(
                    period=traffic_light_selector_start_delay,
                    actions=[traffic_light_selector],
                ),
                # obj_detect (TRT YOLO) 는 BiSeNet 로드 완료 후 시작 — GPU 메모리 충돌 회피.
                TimerAction(
                    period=obj_detect_start_delay,
                    actions=[obj_detect],
                ),
            ],
        )
    )

    return [map_making, launch_remaining_nodes]


def generate_launch_description() -> LaunchDescription:

    perception_share = get_package_share_directory("perception")
    perception2_share = get_package_share_directory("perception_2")
    repo_root = Path(__file__).resolve().parent.parent
    params_dir = repo_root / "src" / "Params"

    lane_filtering_param = str(params_dir / "lane_filtering.yaml")
    if not os.path.exists(lane_filtering_param):
        lane_filtering_param = os.path.join(perception_share, "config", "lane_filtering.yaml")

    # 설치된 모델 경로 우선, 없으면 소스 경로 fallback
    model_pth_installed = os.path.join(perception_share, "models", "finetuned.pth")
    model_pth_source = str(repo_root / "src" / "perception" / "models" / "finetuned.pth")
    model_pth_path = model_pth_installed if os.path.exists(model_pth_installed) else model_pth_source

    map_image_name = "bfmc_track.pgm"
    config_path = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "src", "Params", "config.yaml")
    )
    rviz_config_path = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "rviz", "global_follow.rviz")
    )

    default_lane_change_yaml = str(params_dir / "sim_lane_change.yaml")

    # perception_2 sim.launch.py 와 동일한 default 경로
    default_yolo_params = os.path.join(perception2_share, "params", "yolo_fusion.yaml")
    default_roi_filter_params = os.path.join(perception2_share, "params", "obstacle_roi_filter_sim.yaml")

    ekf_launch_file = os.path.join(
        get_package_share_directory("robot_localization"),
        "launch",
        "ekf.launch.py",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "device",
            default_value="cuda",
            description="BiSeNet 추론 장치: cpu 또는 cuda",
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="false",
            description="Launch RViz for visualization",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=rviz_config_path,
            description="RViz config file",
        ),
        DeclareLaunchArgument(
            "use_map_odom",
            default_value="false",
            description="Publish static map->odom transform from path start",
        ),
        DeclareLaunchArgument("map_odom_x", default_value="0.0"),
        DeclareLaunchArgument("map_odom_y", default_value="0.0"),
        DeclareLaunchArgument("map_odom_yaw", default_value="0.0"),
        DeclareLaunchArgument("map_odom_use_path_yaw", default_value="true"),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation time (true for rosbag --clock)",
        ),
        DeclareLaunchArgument(
            "control_debug_logs",
            default_value="false",
            description="Enable non-steer debug/info logs for global_control_node",
        ),
        DeclareLaunchArgument(
            "bisenet_start_delay",
            default_value="0.0",
            description="BiSeNet 노드 시작 딜레이 [s] — 모델 로드 시간 선점용",
        ),
        DeclareLaunchArgument(
            "lane_detection_start_delay",
            default_value="5.0",
            description="ipm_lane_detection_model 시작 딜레이 [s] — bisenet 모델 로드 대기",
        ),
        DeclareLaunchArgument(
            "pf_localizer_start_delay",
            default_value="5.5",
            description="lane_pf_localizer 시작 딜레이 [s]",
        ),
        DeclareLaunchArgument(
            "planning_start_delay",
            default_value="6.0",
            description="global_planning 시작 딜레이 [s]",
        ),
        DeclareLaunchArgument(
            "control_start_delay",
            default_value="6.5",
            description="global_control_node 시작 딜레이 [s]",
        ),
        DeclareLaunchArgument(
            "rviz_start_delay",
            default_value="7.0",
            description="RViz 시작 딜레이 [s]",
        ),
        DeclareLaunchArgument(
            "obstacle_roi_filter_start_delay",
            default_value="6.0",
            description="obstacle_roi_filter 시작 딜레이 [s] — PF·planning 직후",
        ),
        DeclareLaunchArgument(
            "traffic_light_selector_start_delay",
            default_value="6.0",
            description="traffic_light_selector 시작 딜레이 [s] — /global_pose 의존",
        ),
        DeclareLaunchArgument(
            "obj_detect_start_delay",
            default_value="10.0",
            description="obj_detect (TRT YOLO) 시작 딜레이 [s] — BiSeNet 로드 완료 후 GPU 메모리 충돌 회피",
        ),
        DeclareLaunchArgument(
            "yolo_params_file",
            default_value=default_yolo_params,
            description="Parameter file for new_obj_detect_lane_node (perception_2)",
        ),
        DeclareLaunchArgument(
            "roi_filter_params_file",
            default_value=default_roi_filter_params,
            description="Parameter file for obstacle_roi_filter.py (perception_2)",
        ),
        DeclareLaunchArgument(
            "engine_path",
            default_value="",
            description="Optional TensorRT engine path override for obj_detect",
        ),
        DeclareLaunchArgument(
            "use_gps",
            default_value="false",
            description="Enable GPS-assisted localization in lane_pf_localizer",
        ),
        DeclareLaunchArgument(
            "planning_mode",
            default_value="default",
            description="Planning mode: default | click_node | parking",
        ),
        DeclareLaunchArgument(
            "planning_parking_path_file",
            default_value="src/bfmc_parking_system/config/bfmc_parking_path.csv",
        ),
        DeclareLaunchArgument(
            "planning_parking_mode_enter_topic",
            default_value="/parking/mode_enter",
        ),
        DeclareLaunchArgument(
            "planning_parking_mode_exit_topic",
            default_value="/parking/mode_exit",
        ),
        DeclareLaunchArgument("planning_manual_start_x", default_value=""),
        DeclareLaunchArgument("planning_manual_start_y", default_value=""),
        DeclareLaunchArgument(
            "lane_change_params_file",
            default_value=default_lane_change_yaml,
        ),
        OpaqueFunction(
            function=_build_runtime_nodes,
            kwargs={
                "lane_filtering_param": lane_filtering_param,
                "model_pth_path": model_pth_path,
                "map_image_name": map_image_name,
                "config_path": config_path,
                "rviz_config_path": rviz_config_path,
            },
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ekf_launch_file),
        ),
    ])
