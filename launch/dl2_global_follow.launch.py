#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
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
    model_pth_path: str,
    map_image_name: str,
    config_path: str,
    rviz_config_path: str,
):
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_rviz = LaunchConfiguration("use_rviz")
    device = LaunchConfiguration("device").perform(context).strip()
    repo_root = Path(__file__).resolve().parent.parent
    install_prefix = str(repo_root / "install")
    clean_ld_library_path = ":".join(
        path for path in os.environ.get("LD_LIBRARY_PATH", "").split(":")
        if path and not path.startswith(install_prefix)
    )

    planning_mode = LaunchConfiguration("planning_mode").perform(context).strip().lower()
    use_gps = _parse_bool(LaunchConfiguration("use_gps").perform(context))
    manual_start_node_id = LaunchConfiguration("planning_manual_start_node_id").perform(context).strip()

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

    # BiSeNet/TRT 추론 노드: perspective mask만 발행하고 후처리는 C++ direct projector에 맡긴다.
    bisenet_node = Node(
        package="perception3",
        executable="bisenet_trt_lane_node",
        name="bisenet_trt_lane_node",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "engine_path": LaunchConfiguration("engine_path"),
            "model_path": model_pth_path,
            "device": device,
            "n_classes": 3,
            "model_width": 640,
            "model_height": 352,
            "process_every_n": ParameterValue(
                LaunchConfiguration("process_every_n"), value_type=int),
            "profile_every_n": ParameterValue(
                LaunchConfiguration("profile_every_n"), value_type=int),
            "publish_perspective_masks": False,
            "publish_class_map": True,
        }],
        additional_env={
            "LD_LIBRARY_PATH": clean_ld_library_path,
            "PERCEPTION3_TRT_MODULE": "standard",
        },
    )

    direct_projector = Node(
        package="perception3_cpp",
        executable="direct_mask_projector",
        name="direct_mask_projector",
        parameters=[{
            "use_sim_time": use_sim_time,
            "cam_height": 0.27,
            "cam_pitch": 0.31,
            "cam_x": -0.042,
            "cam_y": 0.0,
            "x_min": 0.0,
            "x_max": 1.5,
            "y_min": -0.35,
            "y_max": 0.35,
            "polar_bins": 120,
            "target_points": 150,
            "mask_width": 640,
            "mask_height": 352,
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

    bisenet_start_delay = float(
        LaunchConfiguration("bisenet_start_delay").perform(context)
    )
    direct_projector_start_delay = float(
        LaunchConfiguration("direct_projector_start_delay").perform(context)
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
                # bisenet을 먼저 시작해 모델 로드 시간을 확보한다.
                TimerAction(
                    period=bisenet_start_delay,
                    actions=[bisenet_node],
                ),
                TimerAction(
                    period=direct_projector_start_delay,
                    actions=[direct_projector],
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

    perception_share = get_package_share_directory("perception")
    repo_root = Path(__file__).resolve().parent.parent
    params_dir = repo_root / "src" / "Params"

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
            "engine_path",
            default_value="/home/team1/cmh/seame_ros/bisenet.trt",
            description="TRT .engine 파일 절대 경로. 비어있으면 PyTorch 사용",
        ),
        DeclareLaunchArgument(
            "process_every_n",
            default_value="1",
            description="N 프레임마다 1회 추론 (2=30fps→15fps)",
        ),
        DeclareLaunchArgument(
            "profile_every_n",
            default_value="0",
            description="N 처리 프레임마다 perception3 timing 로그 출력 (0=비활성)",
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
            "direct_projector_start_delay",
            default_value="0.0",
            description="direct_mask_projector 시작 딜레이 [s]",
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
            "rviz_start_delay",
            default_value="7.0",
            description="RViz 시작 딜레이 [s]",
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
        DeclareLaunchArgument(
            "planning_manual_start_node_id",
            default_value="",
            description="track3.graphml 노드 번호로 초기 위치 지정 (use_gps=false, planning_mode=default 시 사용)",
        ),
        DeclareLaunchArgument(
            "lane_change_params_file",
            default_value=default_lane_change_yaml,
        ),
        OpaqueFunction(
            function=_build_runtime_nodes,
            kwargs={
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
