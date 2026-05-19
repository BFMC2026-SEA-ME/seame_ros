#!/usr/bin/env python3
"""
total_system: dl3_global_follow + perception_2/sim.launch.py 통합본.

DL 차선 (C++ TensorRT BiSeNet 직접 투영 → PF) + planning + control + EKF 에 더해
perception_2 의 obj_detect (TRT YOLO) / obstacle_roi_filter / traffic_light_selector
까지 한 launch 로 띄운다. perception_2/sim.launch.py 는 별도 실행할 필요 없음.

GPU 메모리 충돌 회피를 위해 obj_detect 는 BiSeNet TRT 로드 완료 이후(default 10s) 시작.

Usage:
  ros2 launch seame_ros total_system.launch.py [engine_path:=/path/to/bisenet.trt] [use_rviz:=true]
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
from launch_ros.parameter_descriptions import ParameterValue


def _parse_bool(value: str) -> bool:
    return value.strip().lower() in ("1", "true", "yes", "on")


def _read_crosswalk_zone_boxes(params_file: str) -> str:
    try:
        with open(params_file, "r", encoding="utf-8") as f:
            for line in f:
                stripped = line.strip()
                if not stripped.startswith("crosswalk_zone_boxes:"):
                    continue
                value = stripped.split(":", 1)[1].strip()
                if len(value) >= 2 and value[0] in ("'", '"') and value[-1] == value[0]:
                    value = value[1:-1]
                return value
    except OSError:
        return ""
    return ""


def _prompt_node_id(prompt: str) -> str:
    while True:
        raw = input(prompt).strip()
        if raw:
            return raw
        print("Node ID cannot be empty. Please enter a valid node number.")


def _create_obj_detect_node(context, yolo_params):
    engine_path = LaunchConfiguration('yolo_engine_path').perform(context).strip()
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
    map_image_name: str,
    config_path: str,
    rviz_config_path: str,
):
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_rviz = LaunchConfiguration("use_rviz")

    planning_mode = LaunchConfiguration("planning_mode").perform(context).strip().lower()
    use_gps = _parse_bool(LaunchConfiguration("use_gps").perform(context))
    manual_start_node_id = LaunchConfiguration("planning_manual_start_node_id").perform(context).strip()

    if planning_mode == "default" and not use_gps:
        if not manual_start_node_id:
            print(
                "\n[global_planning default mode] GPS is disabled. "
                "Enter the start node ID (from track5.graphml)."
            )
            try:
                manual_start_node_id = _prompt_node_id("  start node ID: ")
            except EOFError as exc:
                raise RuntimeError(
                    "Manual start input is not available in this terminal. "
                    "Pass planning_manual_start_node_id:=<node_id> instead."
                ) from exc

    cpp_trt_projector = Node(
        package="perception",
        executable="bisenet_trt_projector",
        name="bisenet_trt_projector",
        output="screen",
        arguments=[
            "--ros-args",
            "--log-level",
            LaunchConfiguration("perception_log_level"),
        ],
        parameters=[{
            "use_sim_time": use_sim_time,
            "engine_path": LaunchConfiguration("engine_path"),
            "n_classes": 3,
            "model_width": 640,
            "model_height": 352,
            "process_every_n": ParameterValue(
                LaunchConfiguration("process_every_n"), value_type=int),
            "profile_every_n": ParameterValue(
                LaunchConfiguration("profile_every_n"), value_type=int),
            "publish_class_map": ParameterValue(
                LaunchConfiguration("publish_class_map"), value_type=bool),
            "cam_height": 0.27,
            "cam_pitch": 0.361,
            "cam_x": -0.042,
            "cam_y": 0.0,
            "x_min": 0.0,
            "x_max": 1.5,
            "y_min": -0.35,
            "y_max": 0.35,
            "polar_bins": 120,
            "target_points": 150,
        }],
    )

    pf_localizer = Node(
        package="perception",
        executable="lane_pf_localizer",
        name="LanePFLocalizer",
        output="screen",
        arguments=[
            "--ros-args",
            "--log-level",
            LaunchConfiguration("pf_log_level"),
        ],
        parameters=[{
            "use_sim_time": use_sim_time,
            "use_gps": LaunchConfiguration("pf_use_gps"),
            "publish_visual_debug_topics": use_rviz,
        }],
        remappings=[('/global_path', '/control_path')],
    )

    map_making = Node(
        package="perception",
        executable="bfmc_map_making.py",
        name="map_making",
        output="screen",
        arguments=[
            "--ros-args",
            "--log-level",
            LaunchConfiguration("map_log_level"),
        ],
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
    crosswalk_zone_boxes = _read_crosswalk_zone_boxes(lane_change_yaml_path)
    roi_filter_overrides = {"use_sim_time": use_sim_time}
    if crosswalk_zone_boxes:
        roi_filter_overrides["crosswalk_zone_boxes"] = crosswalk_zone_boxes

    planning_node = Node(
        package="planning",
        executable="global_planning",
        name="global_planning_node",
        output="screen",
        arguments=[
            "--ros-args",
            "--log-level",
            LaunchConfiguration("planning_log_level"),
        ],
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
        arguments=[
            "--ros-args",
            "--log-level",
            LaunchConfiguration("control_log_level"),
        ],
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

    status_monitor = Node(
        package="perception",
        executable="dl3_status_monitor.py",
        name="dl3_status_monitor",
        output="screen",
        condition=IfCondition(LaunchConfiguration("status_monitor")),
        arguments=[
            "--ros-args",
            "--log-level",
            LaunchConfiguration("status_log_level"),
        ],
        parameters=[{
            "use_sim_time": use_sim_time,
            "status_period": ParameterValue(
                LaunchConfiguration("status_period"), value_type=float),
            "verbose": ParameterValue(
                LaunchConfiguration("status_verbose"), value_type=bool),
            "monitor_sensor_topics": ParameterValue(
                LaunchConfiguration("status_monitor_sensor_topics"), value_type=bool),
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
            roi_filter_overrides,
        ],
        output="screen",
        emulate_tty=True,
    )

    traffic_light_selector = Node(
        package="perception_2",
        executable="traffic_light_selector.py",
        name="traffic_light_selector",
        condition=IfCondition(LaunchConfiguration("use_traffic_light_selector")),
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
    pf_localizer_start_delay = float(
        LaunchConfiguration("pf_localizer_start_delay").perform(context)
    )
    planning_start_delay = float(
        LaunchConfiguration("planning_start_delay").perform(context)
    )
    control_start_delay = float(
        LaunchConfiguration("control_start_delay").perform(context)
    )
    status_monitor_start_delay = float(
        LaunchConfiguration("status_monitor_start_delay").perform(context)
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
                # C++ TensorRT 통합 노드를 먼저 시작해 엔진 로드 시간을 확보한다.
                TimerAction(
                    period=bisenet_start_delay,
                    actions=[cpp_trt_projector],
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
                    period=status_monitor_start_delay,
                    actions=[status_monitor],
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

    perception2_share = get_package_share_directory("perception_2")
    repo_root = Path(__file__).resolve().parent.parent
    params_dir = repo_root / "src" / "Params"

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
    default_roi_filter_params = os.path.join(perception2_share, "params", "obstacle_roi_filter.yaml")

    ekf_launch_file = os.path.join(
        get_package_share_directory("robot_localization"),
        "launch",
        "ekf.launch.py",
    )

    parking_launch_file = os.path.join(
        get_package_share_directory("bfmc_parking_system"),
        "launch",
        "bfmc_parking.launch.py",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "engine_path",
            default_value="/home/team1/cmh/seame_ros/bisenet.trt",
            description="BiSeNet TRT .engine 파일 절대 경로",
        ),
        DeclareLaunchArgument(
            "process_every_n",
            default_value="1",
            description="N 프레임마다 1회 추론 (2=30fps→15fps)",
        ),
        DeclareLaunchArgument(
            "profile_every_n",
            default_value="0",
            description="N 처리 프레임마다 perception timing 로그 출력 (0=비활성)",
        ),
        DeclareLaunchArgument(
            "publish_class_map",
            default_value="false",
            description="cpp_trt backend에서 /lane_segmentation_perspective 디버그 발행",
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
            "perception_log_level",
            default_value="warn",
            description="bisenet_trt_projector 로그 레벨",
        ),
        DeclareLaunchArgument(
            "pf_log_level",
            default_value="warn",
            description="LanePFLocalizer 로그 레벨",
        ),
        DeclareLaunchArgument(
            "planning_log_level",
            default_value="warn",
            description="global_planning_node 로그 레벨",
        ),
        DeclareLaunchArgument(
            "control_log_level",
            default_value="warn",
            description="global_control_node 로그 레벨",
        ),
        DeclareLaunchArgument(
            "map_log_level",
            default_value="warn",
            description="map_making 로그 레벨",
        ),
        DeclareLaunchArgument(
            "status_monitor",
            default_value="true",
            description="dl3_status_monitor 상태 요약 로그 활성화",
        ),
        DeclareLaunchArgument(
            "status_period",
            default_value="1.0",
            description="상태 요약 로그 출력 주기 [s]",
        ),
        DeclareLaunchArgument(
            "status_log_level",
            default_value="info",
            description="dl3_status_monitor 로그 레벨",
        ),
        DeclareLaunchArgument(
            "status_verbose",
            default_value="false",
            description="dl3_status_monitor 상세 로그 활성화",
        ),
        DeclareLaunchArgument(
            "status_monitor_sensor_topics",
            default_value="false",
            description="dl3_status_monitor 원본 camera/depth 토픽 구독 활성화",
        ),
        DeclareLaunchArgument(
            "bisenet_start_delay",
            default_value="0.0",
            description="BiSeNet 노드 시작 딜레이 [s] — 모델 로드 시간 선점용",
        ),
        DeclareLaunchArgument(
            "pf_localizer_start_delay",
            default_value="5.5",
            description="lane_pf_localizer 시작 딜레이 [s]",
        ),
        DeclareLaunchArgument(
            "planning_start_delay",
            default_value="7.0",
            description="global_planning 시작 딜레이 [s]",
        ),
        DeclareLaunchArgument(
            "control_start_delay",
            default_value="8.0",
            description="global_control_node 시작 딜레이 [s]",
        ),
        DeclareLaunchArgument(
            "status_monitor_start_delay",
            default_value="8.5",
            description="dl3_status_monitor 시작 딜레이 [s]",
        ),
        DeclareLaunchArgument(
            "rviz_start_delay",
            default_value="7.0",
            description="RViz 시작 딜레이 [s]",
        ),
        DeclareLaunchArgument(
            "obstacle_roi_filter_start_delay",
            default_value="7.0",
            description="obstacle_roi_filter 시작 딜레이 [s] — PF·planning 직후",
        ),
        DeclareLaunchArgument(
            "traffic_light_selector_start_delay",
            default_value="7.0",
            description="traffic_light_selector 시작 딜레이 [s] — /global_pose 의존",
        ),
        DeclareLaunchArgument(
            "use_traffic_light_selector",
            default_value="true",
            description="traffic_light_selector.py 실행 여부",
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
            "yolo_engine_path",
            default_value="",
            description="Optional TensorRT engine path override for obj_detect",
        ),
        DeclareLaunchArgument(
            "use_gps",
            default_value="true",
            description="Use GPS to resolve the initial planning start node",
        ),
        DeclareLaunchArgument(
            "pf_use_gps",
            default_value="false",
            description="Enable continuous GPS priors in lane_pf_localizer",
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
        DeclareLaunchArgument(
            "planning_manual_start_node_id",
            default_value="",
            description="track5.graphml 노드 번호로 초기 위치 지정 (use_gps=false, planning_mode=default 시 사용)",
        ),
        DeclareLaunchArgument(
            "lane_change_params_file",
            default_value=default_lane_change_yaml,
        ),
        OpaqueFunction(
            function=_build_runtime_nodes,
            kwargs={
                "map_image_name": map_image_name,
                "config_path": config_path,
                "rviz_config_path": rviz_config_path,
            },
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ekf_launch_file),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(parking_launch_file),
        ),
    ])
