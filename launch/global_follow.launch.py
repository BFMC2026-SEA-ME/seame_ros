#!/usr/bin/env python3
"""
Launch global planning and control nodes together.
Usage: ros2 launch <package> global_follow.launch.py [use_rviz:=true] [use_map_odom:=true]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory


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
        "use_sim_time", # 시뮬레이션, rosbag 재생시 true
        default_value="false",
        description="Use simulation time (true for rosbag --clock)",
    )
    planning_mode_arg = DeclareLaunchArgument(
        "planning_mode", # planning 모드 선택 
        default_value="click_node",
        description="Planning mode: default | click_node | local",
        # default : follow global path with lane keep
        # click_node : replan to clicked node
        # local : local A* without global path
    )
    use_sim_time = LaunchConfiguration("use_sim_time")

    # perception lane filtering config 경로
    # ipm_lane_detection_cpp는 이 파일을 ROS2 표준 params 파일이 아니라
    # 자체 YAML config로 읽으므로, parameters 리스트에 직접 넣지 않는다.
    perception_share = get_package_share_directory("perception")
    repo_root = Path(__file__).resolve().parent.parent
    params_dir = repo_root / "src" / "Params"
    lane_filtering_param = str(params_dir / "lane_filtering.yaml")
    if not os.path.exists(lane_filtering_param):
        lane_filtering_param = os.path.join(perception_share, "config", "lane_filtering.yaml")


    # 사용할 맵 이미지 파일명.
    map_image_name = "lab_track.pgm"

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
    
    # Localizer 설정은 src/Params/LanePF.yaml에서 직접 읽는다.
    pf_localizer = Node(
        package="perception",
        executable="new_lane_pf_localizer_nomod",
        name="LanePFLocalizer",
        parameters=[{
            "use_sim_time": use_sim_time,
        }],
    )

    map_making_params = {
        "image_path": map_image_name,
        "publish_map_to_odom_tf": False,
        "use_sim_time": use_sim_time,
    }

    map_making = Node(
        package="perception",
        executable="lab_map_making.py",
        name="map_making",
        output="screen",
        parameters=[map_making_params],
    )

    # Planning 노드 파라미터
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

    # Control 노드 파라미터 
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
        # global_follow.rviz 안에 /map display가 포함되어 있어서
        # use_rviz:=true 이면 RViz가 map 토픽도 함께 표시한다.
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    launch_remaining_nodes = RegisterEventHandler(
        OnProcessStart( # map publisher를 먼저 띄운 뒤 나머지 노드와 RViz를 시작한다.
            target_action=map_making,
            on_start=[
                lane_detection_ipm,
                pf_localizer,
                PlanningNode,
                controlNode,
                rviz_node,
            ],
        )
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
        map_making,
        launch_remaining_nodes,
    ])
