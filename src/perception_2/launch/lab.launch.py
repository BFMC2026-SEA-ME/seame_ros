"""
perception_2 lab launch (real-car, BFMC track / lab-tuned yolo).

Companion launch (반드시 먼저 실행, lab_lane_change.yaml override 필수):
    ros2 launch seame_ros/launch/bfmc_global_follow.launch.py \
      lane_change_params_file:=$(ros2 pkg prefix planning_2)/share/planning_2/config/lab_lane_change.yaml
    → lane_pf_localizer, global_planning(zone publisher), global_control, bfmc_map_making, rviz2

이 launch에서 구동되는 node:
    obj_detect              — TensorRT YOLO detection       → /yolo/detections
    tracking_node           — CAR-only Kalman tracker       → /perception/tracked_objects
                              (use_tracked_objects=true 전환 시 주석 해제)
    obstacle_roi_filter     — ROI decision                   → /planning/locked_obstacle_state,
                                                              /planning/longitudinal_cmd
    traffic_light_selector  — nearest traffic color         → /traffic_color_nearest

Companion에서 consume되는 토픽 (대응 관계):
    /planning/locked_obstacle_state  → global_planning (in-process patch 생성)
    /global_pose                     ← obstacle_roi_filter 구독 (pose 동기화)
    /control_path                    ← obstacle_roi_filter 구독
    /in_lane_change_zone             ← obstacle_roi_filter 구독 (zone gate)
                                       global_planning이 발행 (PathProgressTracker)

edge_tracker.py 는 global_planning.cpp 의 PathProgressTracker 로 흡수됨.
obstacle_path_patcher Python 노드는 global_planning.cpp로 이전됨 (in-process patch).
patch + zone 관련 파라미터는 bfmc_global_follow.launch.py의 global_planning Node에 주입됨.

sim.launch.py와의 차이:
  - yolo params: yolo_fusion.yaml → lab_yolo_fusion.yaml
  - use_sim_time default: true → false (실차 주행)
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def _create_obj_detect_node(context, yolo_params):
    engine_path = LaunchConfiguration('engine_path').perform(context).strip()
    yolo_params_file = yolo_params.perform(context)

    parameters = [
        yolo_params_file,
        {
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        },
    ]

    # Only override engine_path when the launch argument is explicitly set.
    # This keeps the YAML value effective by default.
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


def generate_launch_description():

    perception_share = get_package_share_directory("perception_2")

    default_yolo_params = os.path.join(
        perception_share, "params", "lab_yolo_fusion.yaml"
    )
    default_roi_filter_params = os.path.join(
        perception_share, "params", "obstacle_roi_filter.yaml"
    )
    default_tracking_params = os.path.join(
        perception_share, "params", "tracking_sim.yaml"
    )

    yolo_params_arg = DeclareLaunchArgument(
        'yolo_params_file',
        default_value=default_yolo_params,
        description='Parameter file for new_obj_detect_lane_node',
    )
    roi_filter_params_arg = DeclareLaunchArgument(
        'roi_filter_params_file',
        default_value=default_roi_filter_params,
        description='Parameter file for obstacle_roi_filter.py',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time (true for rosbag --clock)'
    )

    engine_path_arg = DeclareLaunchArgument(
        'engine_path',
        default_value='',
        description='Optional TensorRT engine path override for object detection',
    )
    yolo_params = LaunchConfiguration('yolo_params_file')
    roi_filter_params = LaunchConfiguration('roi_filter_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    obj_detect = OpaqueFunction(
        function=lambda context: _create_obj_detect_node(context, yolo_params)
    )

    # Phase 1 tracking node (CAR only, world-space Kalman).
    # obstacle_roi_filter의 use_tracked_objects=true 일 때 blocking 판정에 사용.
    # 현재 legacy (use_tracked_objects=false) 운용이라 LaunchDescription에 등록 안 함.
    # 전환 시 return 리스트의 주석 해제만 하면 됨.
    tracking_node = Node(
        package='perception_2',
        executable='tracking_node',
        name='tracking_node',
        parameters=[
            default_tracking_params,
            {
                'use_sim_time': use_sim_time,
            },
        ],
        output='screen',
        emulate_tty=True,
    )

    # Decision
    obstacle_roi_filter = Node(
        package='perception_2',
        executable='obstacle_roi_filter.py',
        name='obstacle_roi_filter',
        parameters=[
            roi_filter_params,
            {
                'use_sim_time': use_sim_time,
            },
        ],
        output='screen',
        emulate_tty=True,
    )

    traffic_light_selector = Node(
        package='perception_2',
        executable='traffic_light_selector.py',
        name='traffic_light_selector',
        parameters=[
            {
                'raw_traffic_topic': '/traffic_color',
                'nearest_color_topic': '/traffic_color_nearest',
                'pf_pose_topic': '/global_pose',
                'use_sim_time': use_sim_time,
            },
        ],
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([
        yolo_params_arg,
        roi_filter_params_arg,
        use_sim_time_arg,
        engine_path_arg,
        obj_detect,
        # tracking_node,  # use_tracked_objects=true 전환 시 주석 해제
        traffic_light_selector,
        obstacle_roi_filter,
    ])
