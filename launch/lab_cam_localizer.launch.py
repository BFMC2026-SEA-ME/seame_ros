import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, RegisterEventHandler, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch.event_handlers import OnProcessStart
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError

def generate_launch_description():

    def _optional_package_share(name: str):
        try:
            return get_package_share_directory(name)
        except PackageNotFoundError:
            return None

    def _optional_path(base: str, *parts: str):
        if not base:
            return None
        path = os.path.join(base, *parts)
        return path if os.path.exists(path) else None

    def _repo_root():
        # launch/ -> repo root
        return Path(__file__).resolve().parent.parent

    lab_test_share = _optional_package_share("lab_test")
    perception_share = _optional_package_share("perception")
    repo_root = _repo_root()
    params_dir = repo_root / "src" / "Params"

    # planning_share = get_package_share_directory("planning")
    camera_param = (
        _optional_path(lab_test_share, "config", "camera.yaml")
        or _optional_path(perception_share, "config", "camera.yaml")
        or str(params_dir / "camera.yaml")
    )
    lane_filtering_param = (
        _optional_path(lab_test_share, "config", "lane_filtering.yaml")
        or _optional_path(perception_share, "config", "lane_filtering.yaml")
        or str(params_dir / "lane_filtering.yaml")
    )
    obstacle_roi_filter_param = (
        _optional_path(lab_test_share, "params", "obstacle_roi_filter.yaml")
        or _optional_path(perception_share, "params", "obstacle_roi_filter.yaml")
        or str(params_dir / "obstacle_roi_filter.yaml")
    )
    lab_no_gps_odom_launch = _optional_path(
        lab_test_share, "launch", "lab_no_gps_odom.launch.py"
    )
    detections_msg_topic = "/yolo/detections"
    detections_map_topic = "/yolo/detections_map"
    detections_map_xy_topic = "/yolo/detections_map_xy"


    path_publish_rate_arg = DeclareLaunchArgument(
        'path_publish_rate_hz',
        default_value='10.0',
        description='Publish rate for track/local path topics'
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time (true for rosbag --clock)'
    )
    use_sim_time = LaunchConfiguration('use_sim_time')

    lane_detection_params = []
    if lane_filtering_param and os.path.exists(lane_filtering_param):
        lane_detection_params.append(lane_filtering_param)
    lane_detection_params.append({'use_sim_time': use_sim_time})
    lane_detection_ipm = Node(
        package='perception',
        executable='ipm_lane_detection.py',
        name='lane_detection',
        parameters=lane_detection_params,
    )


    # lane_centerline = Node(
        # package='perception',
        # executable='lane_centerline_estimator',
        # name='lane_centerline',
        # parameters=[lane_filtering_param],
    # )

    obj_detect_params = []
    if camera_param and os.path.exists(camera_param):
        obj_detect_params.append(camera_param)
    obj_detect_params.append({
        'detections_msg_topic': detections_msg_topic,
        'detections_map_topic': detections_map_topic,
        'detections_map_xy_topic': detections_map_xy_topic,
        'publish_detections_msg': True,
        'publish_detections_json': False,
        'publish_detections_map': False,
        'publish_detections_map_xy': True,
        'map_frame': 'map',
        'use_tf_latest': True,
    })
    obj_detect = Node(
        package='perception',
        executable='new_obj_detect_lane_node',
        name='obj_detect',
        output='screen',
        parameters=obj_detect_params,
    )

    global_path = Node(
        package='perception',
        executable='global_path_debugging.py',
        name='global_path',
        parameters=[{'publish_rate_hz': LaunchConfiguration('path_publish_rate_hz')}],
    )

    edge_tracker = Node(
        package='planning',
        executable='edge_tracker.py',
        name='edge_tracker',
        parameters=[{
            'use_node_ranges_only': True,
            'lane_change_node_ranges': [
                152, 163,
                166, 176,
                305, 316,
                319, 330,
                349, 365,
                370, 389,
                444, 462,
                502, 520,
            ],
        }],
    )

    local_path = Node(
        package='planning',
        executable='local_path_separated.py',
        name='local_path',
        parameters=[{
            'publish_rate_hz': LaunchConfiguration('path_publish_rate_hz'),
            'stop_on_obstacle': False,
        }],
    )

    obstacle_roi_filter_params = []
    if obstacle_roi_filter_param and os.path.exists(obstacle_roi_filter_param):
        obstacle_roi_filter_params.append(obstacle_roi_filter_param)
    obstacle_roi_filter_params.append({
        'publish_rate_hz': LaunchConfiguration('path_publish_rate_hz'),
        'detections_topic': detections_msg_topic,
    })
    obstacle_roi_filter = Node(
        package='perception',
        executable='obstacle_roi_filter.py',
        name='obstacle_roi_filter',
        parameters=obstacle_roi_filter_params,
    )

    map_making = None
    if lab_test_share:
        map_making = Node(
            package='lab_test',
            executable='lab_map_making.py',
            name='map_making',
            parameters=[{'publish_map_to_odom_tf': False}, {'use_sim_time': use_sim_time}],
        )

    pf_localizer_params = {
        'use_sim_time': use_sim_time,
        'odom_topic': '/odometry/global',
        'lane_center_topic': '/lane_points_base',
        'pf_pose_topic': '/lane_pf_pose',
        'motion_xy_noise': 0.06,
        'motion_yaw_noise_deg': 3.0,
        'alpha_yaw_noise': 0.55,
        'likelihood_sigma': 0.28,
        'min_measurement_likelihood': 0.07,
        'miss_likelihood': 0.12,
        'measurement_gain': 0.7,
        'random_injection_ratio': 0.01,
        'amcl_alpha_slow': 0.002,
        'amcl_alpha_fast': 0.05,
        'adaptive_injection_max': 0.35,
        'resample_jitter_xy': 0.04,
        'resample_jitter_yaw_deg': 3.5,
        'map_odom_smoothing_gain': 0.25,
        'max_map_odom_yaw_step_deg': 8.0,
        'estimate_top_weight_mass': 0.70,
        'reset_on_weight_collapse': True,
        'recovery_random_ratio': 0.40,
        'recovery_spread_xy': 2.0,
        'recovery_spread_yaw_deg': 80.0,
        'lane_seed_min_score': 0.30,
    }

    pf_localizer = Node(
        package='perception',
        executable='lane_pf_localizer',
        name='pf_localizer',
        parameters=[pf_localizer_params],
    )

    pf_localizer2 = Node(
        package='perception',
        executable='new_lane_pf_localizer_nomod',
        name='pf_localizer',
        parameters=[{
            'use_sim_time': use_sim_time,
            'odom_topic': '/odometry/filtered',
            'lane_center_topic': '/lane_points_base',
            'pf_pose_topic': '/lane_pf_pose',
            'global_pose_topic': '/global_pose_odom',
            'global_pose_stamped_topic': '/global_pose',
            'motion_xy_noise': 0.01,
            'motion_yaw_noise_deg': 2.0,
            'init_sigma_xy': 0.05,
            'init_sigma_yaw_deg': 180.0,
            'max_lane_points': 60,
            'occ_high': 70,
            'occ_mid': 30,
            'max_worker_threads': 4,
            'reset_on_weight_collapse': False,
            'init_mode': 'odom',
            'init_allow_unknown': True,
            'tf_parent_frame': 'map',
            'tf_child_frame': 'odom',
            'map_odom_smoothing_gain': 0.30,
            'max_map_odom_yaw_step_deg': 6.0,
            'jump_dist_thresh_m': 1.20,
            'jump_yaw_thresh_deg': 90.0,
            'max_pose_speed_mps': 2.00,
            'max_pose_yaw_rate_deg_s': 240.0,
            'ema_alpha_min': 0.20,
            'ema_alpha_max': 0.85,
            'use_path_proximity_filter': True,
            'global_path_topic': '/track_path',
            'path_soft_gate_dist_m': 0.10,
            'path_hard_gate_dist_m': 0.20,
            'path_pull_gain': 0.65,
            'use_path_prior': True,
            'path_prior_sigma_m': 0.12,
            'path_prior_mix_base': 0.30,
            'path_prior_uncertainty_gain': 0.60,
            'path_downsample_stride': 3,
            'path_local_search_window': 220,
            'path_local_failover_dist_m': 1.00,
        }],
    )

    pure_pursuit = Node(
        package='control',
        executable='pf_control_odom_cpp',
        name='pure_pursuit',
        parameters=[{'local_path_topic': '/local_path'}]
    )

    control = Node(
        package='control',
        executable='module_control_cpp',
        name='control',
        parameters=[{
            'path_topic': '/local_path',
            'lane_center_path_topic': '/lane_center_path',
            'lane_center_steer_gain': 0.0,
            'lane_center_steer_max_deg': 0.0,
        }]
    )

    # ✅ pf_localizer 프로세스가 시작된 후 5초 뒤 pure_pursuit 실행
    pure_pursuit_delayed = RegisterEventHandler(
        OnProcessStart(
            target_action=pf_localizer,
            on_start=[TimerAction(period=5.0, actions=[control])]
        )
    )

    actions = [
        path_publish_rate_arg,
        use_sim_time_arg,
        lane_detection_ipm,  # perception/ipm_lane_detection.py
        # lane_centerline,
        global_path,
        pf_localizer2,
        # local_path,
        # obj_detect,
        # obstacle_roi_filter,
        # edge_tracker,
        # pure_pursuit_delayed,  # ✅ pure_pursuit 대신 이걸 넣습니다
    ]
    if lab_no_gps_odom_launch:
        actions.insert(
            2,
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(lab_no_gps_odom_launch)
            )
        )
    if map_making:
        actions.insert(4, map_making)
    return LaunchDescription(actions)
