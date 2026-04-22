import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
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
            parameters=parameters,
        )
    ]


def generate_launch_description():

    perception_share = get_package_share_directory("perception_2")
    planning_share = get_package_share_directory("planning_2")

    default_yolo_params = os.path.join(
        perception_share, "params", "yolo_fusion.yaml"
    )
    default_roi_filter_params = os.path.join(
        perception_share, "params", "obstacle_roi_filter.yaml"
    )
    default_trigger_supervisor_params = os.path.join(
        perception_share, "params", "local_path_trigger_supervisor.yaml"
    )
    default_lane_change_params = os.path.join(
        planning_share, "config", "lab_lane_change.yaml"
    )
    default_graph_file = os.path.join(
        planning_share, "maps", "lab_track_v1.graphml"
    )

    detections_msg_topic = "/yolo/detections"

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
    trigger_supervisor_params_arg = DeclareLaunchArgument(
        'trigger_supervisor_params_file',
        default_value=default_trigger_supervisor_params,
        description='Parameter file for local_path_trigger_supervisor.py',
    )
    lane_change_params_arg = DeclareLaunchArgument(
        'lane_change_params_file',
        default_value=default_lane_change_params,
        description='Parameter file shared by edge_tracker.py and local_path_separated.py',
    )
    graph_file_arg = DeclareLaunchArgument(
        'graph_file',
        default_value=default_graph_file,
        description='GraphML file used by planning nodes',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time (true for rosbag --clock)'
    )
    run_trigger_supervisor_arg = DeclareLaunchArgument(
        'run_trigger_supervisor',
        default_value='false',
        description='Run local_path_trigger_supervisor.py in the same launch',
    )
    planner_publish_lane_change_triggers_arg = DeclareLaunchArgument(
        'planner_publish_lane_change_triggers',
        default_value='true',
        description='Whether local_path planner publishes lane_change_started/lane_return_completed',
    )

    engine_path_arg = DeclareLaunchArgument(
        'engine_path',
        default_value=EnvironmentVariable('MODEL_ENGINE_PATH', default_value=''),
        description='TensorRT engine path for object detection',
    )
    yolo_params = LaunchConfiguration('yolo_params_file')
    roi_filter_params = LaunchConfiguration('roi_filter_params_file')
    trigger_supervisor_params = LaunchConfiguration('trigger_supervisor_params_file')
    lane_change_params = LaunchConfiguration('lane_change_params_file')
    graph_file = LaunchConfiguration('graph_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    planner_publish_lane_change_triggers = LaunchConfiguration(
        'planner_publish_lane_change_triggers'
    )

    obj_detect = OpaqueFunction(
        function=lambda context: _create_obj_detect_node(context, yolo_params)
    )


    edge_tracker = Node(
        package='planning_2',
        executable='edge_tracker.py',
        name='edge_tracker',
        parameters=[
            lane_change_params,
            {
                'graph_file': graph_file,
                'use_sim_time': use_sim_time,
            },
        ],
    )

    planning_node = Node(
        package='planning_2',
        executable='local_path_separated.py',
        name='local_path',
        parameters=[
            lane_change_params,
            {
                'stop_on_obstacle': False,
                'graph_file': graph_file,
                'publish_lane_change_triggers': planner_publish_lane_change_triggers,
                'use_sim_time': use_sim_time,
            },
        ],
    )

    # Decision
    obstacle_roi_filter = Node(
        package='perception_2',
        executable='obstacle_roi_filter.py',
        name='obstacle_roi_filter',
        parameters=[
            roi_filter_params,
            {
                'detections_topic': detections_msg_topic,
                'use_sim_time': use_sim_time,
            },
        ],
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
    )

    local_path_trigger_supervisor = Node(
        package='perception_2',
        executable='local_path_trigger_supervisor.py',
        name='local_path_trigger_supervisor',
        condition=IfCondition(LaunchConfiguration('run_trigger_supervisor')),
        output='screen',
        parameters=[
            trigger_supervisor_params,
            {
                'use_sim_time': use_sim_time,
            },
        ],
    )


    return LaunchDescription([
        yolo_params_arg,
        roi_filter_params_arg,
        trigger_supervisor_params_arg,
        lane_change_params_arg,
        graph_file_arg,
        use_sim_time_arg,
        run_trigger_supervisor_arg,
        planner_publish_lane_change_triggers_arg,
        engine_path_arg,
        obj_detect,
        edge_tracker,
        planning_node,
        traffic_light_selector,
        obstacle_roi_filter,
        local_path_trigger_supervisor,
    ])
