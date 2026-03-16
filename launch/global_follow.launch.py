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
from pathlib import Path
from ament_index_python.packages import get_package_share_directory


def generate_launch_description() -> LaunchDescription:
    # CameraNode = Node(
    #     package="perception",
    #     executable="CameraProcessing",
    #     name="CameraProcessing_node",
    #     output="screen",
    # )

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
        "use_sim_time", # 시뮬레이션, rosbag 재생시 true
        default_value="false",
        description="Use simulation time (true for rosbag --clock)",
    )
    planning_mode_arg = DeclareLaunchArgument(
        "planning_mode", # planning 모드 선택 
        default_value="default",
        description="Planning mode: default | click_node | local",
        # default : follow global path with lane keep
        # click_node : replan to clicked node
        # local : local A* without global path
    )
    use_sim_time = LaunchConfiguration("use_sim_time")

    # perception 파라미터 경로 (perception -> src/Params fallback)
    perception_share = get_package_share_directory("perception")
    repo_root = Path(__file__).resolve().parent.parent
    params_dir = repo_root / "src" / "Params"
    lane_filtering_param = os.path.join(perception_share, "config", "lane_filtering.yaml")
    if not os.path.exists(lane_filtering_param):
        lane_filtering_param = str(params_dir / "lane_filtering.yaml")

    # map image 경로 (repo map 우선, 없으면 perception share)
    map_image_path = None
    for candidate in (
        repo_root / "src" / "map" / "lab" / "lab_track.pgm",
        repo_root / "src" / "map" / "lab" / "lab_track.png",
        Path(perception_share) / "maps" / "lab_track.pgm",
        Path(perception_share) / "maps" / "lab_track.png",
    ):
        if candidate.exists():
            map_image_path = candidate
            break

    # graphml 경로 (repo 우선, 없으면 perception share)
    graphml_path = None
    for candidate in (
        repo_root / "src" / "map" / "lab" / "lab_track_v1.graphml",
        Path(perception_share) / "maps" / "lab_track_v1.graphml",
    ):
        if candidate.exists():
            graphml_path = candidate
            break

    # path 파일 경로 
    # precomputed csv 경로 (repo 우선, 없으면 빈 값)
    default_path_file = ""
    for candidate in (
        repo_root / "src" / "map" / "lab" / "precomputed_path.csv",
    ):
        if candidate.exists():
            default_path_file = str(candidate)
            break

    # 미리 계산한 global path 파일 : 시작점 고정
    default_path_file_arg = DeclareLaunchArgument(
        "default_path_file",
        default_value=default_path_file,  # 경로 예시 : /path/to/path.csv
        description="Precomputed path file for default/local mode (csv/txt with x,y[,yaw,node_id,edge_id])",
    )
    # 기본 frame_id : map
    default_path_frame_arg = DeclareLaunchArgument(
        "default_path_frame",
        default_value="map",
        description="Frame id for precomputed path (default/local mode)",
    )

    lane_detection_params = []
    if lane_filtering_param and os.path.exists(lane_filtering_param):
        lane_detection_params.append(lane_filtering_param)
    lane_detection_params.append({"use_sim_time": use_sim_time})
    lane_detection_ipm = Node(
        package="perception",
        executable="ipm_lane_detection_cpp",
        name="lane_detection",
        parameters=lane_detection_params,
    )

    pf_localizer = Node(
        package="perception",
        executable="new_lane_pf_localizer_nomod",
        name="pf_localizer",
        parameters=[{
            "use_sim_time": use_sim_time,
            "odom_topic": "/odometry/filtered",
            "lane_center_topic": "/lane_points_base",
            "global_pose_stamped_topic": "/global_pose",
            "motion_xy_noise": 0.01,
            "motion_yaw_noise_deg": 2.0,
            "init_sigma_xy": 0.05,
            "init_sigma_yaw_deg": 180.0,
            "max_lane_points": 60,
            "occ_high": 70,
            "occ_mid": 30,
            "max_worker_threads": 4,
            "reset_on_weight_collapse": False,
            "init_mode": "odom",
            "init_allow_unknown": True,
            "tf_parent_frame": "map",
            "tf_child_frame": "odom",
            "publish_map_odom_tf": True,
            "map_odom_smoothing_gain": 0.30,
            "max_map_odom_yaw_step_deg": 6.0,
            "jump_dist_thresh_m": 1.20,
            "jump_yaw_thresh_deg": 90.0,
            "max_pose_speed_mps": 2.00,
            "max_pose_yaw_rate_deg_s": 240.0,
            "ema_alpha_min": 0.20,
            "ema_alpha_max": 0.85,
            "use_path_proximity_filter": True,
            "global_path_topic": "/global_path",
            "path_soft_gate_dist_m": 0.10,
            "path_hard_gate_dist_m": 0.20,
            "path_pull_gain": 0.65,
            "use_odom_yaw_prior": True,
            "odom_yaw_prior_sigma_deg": 10.0,
            "odom_yaw_prior_mix": 0.6,
            "use_path_start_init_map_odom": True,
            "path_start_init_x_offset": 0.0,
            "path_start_init_y_offset": 0.0,
            "path_start_init_yaw_offset": 0.0,
            "use_path_prior": True,
            "path_prior_sigma_m": 0.12,
            "path_prior_mix_base": 0.30,
            "path_prior_uncertainty_gain": 0.60,
            "path_downsample_stride": 3,
            "path_local_search_window": 220,
            "path_local_failover_dist_m": 1.00,
        }],
    )

    map_making_params = {
        "publish_map_to_odom_tf": False,
        "use_sim_time": use_sim_time,
    }
    if map_image_path is not None:
        map_making_params["image_path"] = str(map_image_path)

    # map_making = Node(
    #     package="perception",
    #     executable="lab_map_making.py",
    #     name="map_making",
    #     output="screen",
    #     parameters=[map_making_params],
    # )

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
            # global_planning이 내보내는 pose는 raw로 분리 (PF 보정 pose와 충돌 방지)
            "global_pose_topic": "/global_pose_raw",
            "start_pose_topic": "/global_pose",
            "goal_topic": "/global_planning/goal_node_id",
            "replan_rate_hz": 0.0,
            "smoothing_method": "bspline",
            "spline_sample_ds": 0.01,
            "spline_alpha": 0.5,
            "graphml_path": str(graphml_path) if graphml_path is not None else "",
            "planning_mode": LaunchConfiguration("planning_mode"),
            "enable_lane_change_switch": False,
            "default_path_file": LaunchConfiguration("default_path_file"),
            "default_path_frame": LaunchConfiguration("default_path_frame"),
            "publish_start_goal_markers": LaunchConfiguration("use_rviz"),
        }],
    )

    config_path = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src", "Params", "config.yaml"))
    rviz_config_path = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "rviz", "global_follow.rviz"))

    controlNode = Node(
        package="control",
        executable="global_control_node",
        name="global_control_node",
        output="screen",
        parameters=[{
            "config_file": config_path,
            # 보정된 pose와 global_planning path 사용
            "pose_topic": "/global_pose",
            "path_topic": "/global_path",
            "publish_markers": LaunchConfiguration("use_rviz"),
        }],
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
        use_sim_time_arg,
        planning_mode_arg,
        default_path_file_arg,
        default_path_frame_arg,
        # map_making,
        lane_detection_ipm,
        pf_localizer,
        PlanningNode,
        controlNode,
        rviz_node,
    ])
