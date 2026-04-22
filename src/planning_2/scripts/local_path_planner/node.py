#!/usr/bin/env python3
# coding: utf-8

import copy
from bisect import bisect_left
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, Int32MultiArray, String
from visualization_msgs.msg import MarkerArray
from planning_2.msg import LateralCommand, PathTrackingState, PlannerState
from seame_msgs.msg import ObstacleState, LaneRejoinAnchor

from local_path_planner.config import declare_params, load_config
from local_path_planner.graph_loader import (
    load_graph,
    build_adjacency,
    build_section_index,
    build_dst_nodes_cache,
)
from local_path_planner.geometry_utils import (
    build_arc_length,
    compute_path_yaws,
    nearest_index,
    interpolate_points,
    resample_catmull_rom,
    resample_polyline_linear,
    sample_polyline_at_s,
    tangent_at_s,
    build_dense_path,
)
from local_path_planner.roi_visualizer import PathRoiCache


class LocalPathPlanner(Node):
    def __init__(self):
        super().__init__("local_path_planner")

        declare_params(self)
        self.cfg = load_config(self)

        self.graph_file = self.cfg.graph_file
        self.track_path_topic = self.cfg.track_path_topic
        self.track_path_node_ids_topic = self.cfg.track_path_node_ids_topic
        self.lane_change_needed_topic = self.cfg.lane_change_needed_topic
        self.lateral_cmd_topic = self.cfg.lateral_cmd_topic
        self.manual_lane_change_topic = self.cfg.manual_lane_change_topic
        self.path_tracking_state_topic = self.cfg.path_tracking_state_topic
        self.pf_pose_topic = self.cfg.pf_pose_topic
        self.local_path_topic = self.cfg.local_path_topic
        self.locked_obstacle_topic = self.cfg.locked_obstacle_topic
        self.planner_state_topic = self.cfg.planner_state_topic
        self.publish_global_on_local_path = bool(self.cfg.publish_global_on_local_path)
        self.local_path_hold_sec = max(0.0, float(self.cfg.local_path_hold_sec))
        self.debug_topic = self.cfg.debug_topic
        self.local_path_source_topic = self.cfg.local_path_source_topic
        self.lane_change_path_active_topic = self.cfg.lane_change_path_active_topic
        self.lane_change_started_topic = self.cfg.lane_change_started_topic
        self.lane_return_completed_topic = self.cfg.lane_return_completed_topic
        self.publish_lane_change_triggers = bool(
            self.cfg.publish_lane_change_triggers
        )
        self.lane_rejoin_anchor_topic = self.cfg.lane_rejoin_anchor_topic
        self.publish_lane_rejoin_anchor = bool(self.cfg.publish_lane_rejoin_anchor)
        self.lane_rejoin_anchor_republish_hz = max(
            0.1, float(self.cfg.lane_rejoin_anchor_republish_hz)
        )
        self.lane_change_nodes_topic = self.cfg.lane_change_nodes_topic
        self.lane_change_nodes_debug_max = self.cfg.lane_change_nodes_debug_max
        self.lane_width_m = self.cfg.lane_width_m
        self.roi_margin_m = self.cfg.roi_margin_m
        self.publish_path_roi_markers = self.cfg.publish_path_roi_markers
        self.path_roi_marker_topic = self.cfg.path_roi_marker_topic
        self.path_roi_vis_ahead_pts = self.cfg.path_roi_vis_ahead_pts
        self.path_roi_vis_behind_pts = self.cfg.path_roi_vis_behind_pts
        self.use_fixed_maneuver_planner = self.cfg.use_fixed_maneuver_planner
        self.maneuver_profile_mode = (
            str(self.cfg.maneuver_profile_mode).strip().lower()
            or "ad_fixed_window"
        )
        self.maneuver_entry_ramp_m = max(0.05, float(self.cfg.maneuver_entry_ramp_m))
        self.maneuver_return_ramp_m = max(
            0.05, float(self.cfg.maneuver_return_ramp_m)
        )
        self.maneuver_front_clear_m = max(
            0.0, float(self.cfg.maneuver_front_clear_m)
        )
        self.maneuver_rear_clear_m = max(0.0, float(self.cfg.maneuver_rear_clear_m))
        self.maneuver_obstacle_length_m = max(
            0.05, float(self.cfg.maneuver_obstacle_length_m)
        )
        self.maneuver_publish_horizon_m = max(
            0.3, float(self.cfg.maneuver_publish_horizon_m)
        )
        self.maneuver_min_publish_horizon_m = max(
            0.2, float(self.cfg.maneuver_min_publish_horizon_m)
        )
        self.maneuver_min_publish_points = max(
            4, int(self.cfg.maneuver_min_publish_points)
        )
        self.maneuver_reference_resample_ds = max(
            0.005, float(self.cfg.maneuver_reference_resample_ds)
        )
        self.maneuver_reference_min_points = max(
            4, int(self.cfg.maneuver_reference_min_points)
        )
        self.maneuver_reference_pad_points = max(
            0, int(self.cfg.maneuver_reference_pad_points)
        )
        self.maneuver_output_ds = max(0.005, float(self.cfg.maneuver_output_ds))
        self.maneuver_output_min_points = max(
            4, int(self.cfg.maneuver_output_min_points)
        )
        self.maneuver_head_anchor_always = bool(self.cfg.maneuver_head_anchor_always)
        self.maneuver_head_blend_points = max(
            0, int(self.cfg.maneuver_head_blend_points)
        )
        self.maneuver_head_blend_max_yaw_rad = math.radians(
            max(0.0, float(self.cfg.maneuver_head_blend_max_yaw_deg))
        )
        self.maneuver_publish_orientations = bool(
            self.cfg.maneuver_publish_orientations
        )
        self.vehicle_wheelbase_m = max(0.05, float(self.cfg.vehicle_wheelbase_m))
        self.vehicle_max_steer_deg = max(0.1, float(self.cfg.vehicle_max_steer_deg))
        self.vehicle_length_m = max(0.05, float(self.cfg.vehicle_length_m))
        self.vehicle_width_m = max(0.05, float(self.cfg.vehicle_width_m))
        self.track_clear_lane_width_m = max(
            0.05, float(self.cfg.track_clear_lane_width_m)
        )
        self.track_lane_line_thickness_m = max(
            0.0, float(self.cfg.track_lane_line_thickness_m)
        )
        self.maneuver_body_clearance_margin_m = max(
            0.0, float(self.cfg.maneuver_body_clearance_margin_m)
        )
        self.maneuver_curvature_margin = min(
            1.0, max(1e-3, float(self.cfg.maneuver_curvature_margin))
        )
        self.maneuver_curvature_check_enabled = bool(
            self.cfg.maneuver_curvature_check_enabled
        )
        self.maneuver_curvature_rebuild_max_iter = max(
            1, int(self.cfg.maneuver_curvature_rebuild_max_iter)
        )
        self.maneuver_ramp_scale_limit = max(
            1.0, float(self.cfg.maneuver_ramp_scale_limit)
        )
        self.maneuver_curvature_epsilon = max(
            1e-6, float(self.cfg.maneuver_curvature_epsilon)
        )
        self.maneuver_target_offset_m = float(self.cfg.maneuver_target_offset_m)
        self.maneuver_target_offset_primary_m = float(
            self.cfg.maneuver_target_offset_primary_m
        )
        self.maneuver_target_offset_fallback_m = float(
            self.cfg.maneuver_target_offset_fallback_m
        )
        self.maneuver_offset_fallback_enabled = bool(
            self.cfg.maneuver_offset_fallback_enabled
        )
        self.maneuver_use_scale_car_offset_policy = bool(
            self.cfg.maneuver_use_scale_car_offset_policy
        )
        self.maneuver_strict_lane_center_shift = bool(
            self.cfg.maneuver_strict_lane_center_shift
        )
        self.maneuver_use_estimated_lane_offset = bool(
            self.cfg.maneuver_use_estimated_lane_offset
        )
        self.maneuver_freeze_after_build = bool(self.cfg.maneuver_freeze_after_build)
        self.maneuver_stop_on_new_obstacle = bool(
            self.cfg.maneuver_stop_on_new_obstacle
        )
        self.maneuver_frenet_allow_linear_fallback = bool(
            self.cfg.maneuver_frenet_allow_linear_fallback
        )
        self.maneuver_min_obstacle_forward_m = max(
            0.0, float(self.cfg.maneuver_min_obstacle_forward_m)
        )
        self.maneuver_completion_remaining_m = max(
            0.02, float(self.cfg.maneuver_completion_remaining_m)
        )
        self.maneuver_post_return_block_sec = max(
            0.0, float(self.cfg.maneuver_post_return_block_sec)
        )
        self.maneuver_rearm_after_s_margin_m = max(
            0.0, float(self.cfg.maneuver_rearm_after_s_margin_m)
        )
        self.ignore_same_track_after_return = bool(
            self.cfg.ignore_same_track_after_return
        )
        self.ad_vehicle_length_m = max(0.05, float(self.cfg.ad_vehicle_length_m))
        self.ad_min_front_back_clear_m = max(
            0.0, float(self.cfg.ad_min_front_back_clear_m)
        )
        self.ad_min_consider_center_dist_m = max(
            self.maneuver_min_obstacle_forward_m,
            float(self.cfg.ad_min_consider_center_dist_m),
        )
        self.ad_nominal_ego_speed_mps = max(
            self.maneuver_curvature_epsilon,
            float(self.cfg.ad_nominal_ego_speed_mps),
        )
        self.ad_assumed_obstacle_speed_mps = max(
            0.0, float(self.cfg.ad_assumed_obstacle_speed_mps)
        )
        self.ad_rel_speed_floor_mps = max(
            self.maneuver_curvature_epsilon,
            float(self.cfg.ad_rel_speed_floor_mps),
        )
        self.ad_ramp_m = max(0.01, float(self.cfg.ad_ramp_m))
        self.ad_publish_tail_m = max(0.1, float(self.cfg.ad_publish_tail_m))
        self.ad_use_fixed_vehicle_length = bool(
            self.cfg.ad_use_fixed_vehicle_length
        )
        self.stop_outside_zone_enabled = bool(self.cfg.stop_outside_zone_enabled)
        self.stop_outside_zone_distance_m = max(
            0.05, float(self.cfg.stop_outside_zone_distance_m)
        )
        self.stop_outside_zone_use_obstacle_length = bool(
            self.cfg.stop_outside_zone_use_obstacle_length
        )
        self.planner_reference_idx_consistency_max = max(
            1, int(self.cfg.planner_reference_idx_consistency_max)
        )
        self.planner_reference_s_consistency_max_m = max(
            0.05, float(self.cfg.planner_reference_s_consistency_max_m)
        )
        self.planner_reference_state_max_distance_m = max(
            0.0, float(self.cfg.planner_reference_state_max_distance_m)
        )

        self.lane_change_lookahead_m = self.cfg.lane_change_lookahead_m
        self.lane_change_resolution = self.cfg.lane_change_resolution
        self.transition_steps = self.cfg.transition_steps
        self.lane_change_use_spline = self.cfg.lane_change_use_spline
        self.use_ramp_transition = self.cfg.use_ramp_transition
        self.transition_anchor_forward_m = self.cfg.transition_anchor_forward_m
        self.lane_change_ramp_min_forward_m = self.cfg.lane_change_ramp_min_forward_m
        self.transition_anchor_stride = max(1, int(self.cfg.transition_anchor_stride))
        self.transition_follow_points = max(1, int(self.cfg.transition_follow_points))
        self.offset_path_horizon_m = max(0.5, float(self.cfg.offset_path_horizon_m))
        self.automatic_return_enabled = self.cfg.automatic_return_enabled
        self.hold_adjacent_lane_after_change = (
            self.cfg.hold_adjacent_lane_after_change
        )
        self.return_reacquire_dist = self.cfg.return_reacquire_dist
        self.return_clear_delay_sec = self.cfg.return_clear_delay_sec
        self.return_lookahead_pts = self.cfg.return_lookahead_pts
        self.return_transition_steps = self.cfg.return_transition_steps
        self.return_use_path_index = self.cfg.return_use_path_index
        self.lane_change_rebuild_index_delta = max(
            1, int(self.cfg.lane_change_rebuild_index_delta)
        )
        self.lane_change_rebuild_pose_delta_m = max(
            0.0, float(self.cfg.lane_change_rebuild_pose_delta_m)
        )
        self.return_rebuild_index_delta = max(
            1, int(self.cfg.return_rebuild_index_delta)
        )
        self.return_rebuild_pose_delta_m = max(
            0.0, float(self.cfg.return_rebuild_pose_delta_m)
        )
        self.min_lane_change_travel_m = self.cfg.min_lane_change_travel_m
        self.min_lane_change_time_sec = self.cfg.min_lane_change_time_sec
        self.use_bidirectional_edges = self.cfg.use_bidirectional_edges
        self.publish_rate_hz = self.cfg.publish_rate_hz
        self.stop_on_obstacle = self.cfg.stop_on_obstacle

        self.lane_change_sections = self.cfg.lane_change_sections

        try:
            self.node_pos, self.edge_pairs = load_graph(self.graph_file)
        except RuntimeError as exc:
            self.get_logger().error(str(exc))
            self.node_pos, self.edge_pairs = {}, []
        self.adj_all = build_adjacency(self.edge_pairs, self.use_bidirectional_edges)
        self.section_index = build_section_index(self.lane_change_sections)
        self.dst_nodes_cache = build_dst_nodes_cache(self.node_pos, self.lane_change_sections)

        # 상태 변수
        self.global_path_msg = None
        self.global_points = []
        self.global_s = []
        self.global_path_version = 0
        self.global_node_ids = []
        self.global_node_ids_version = 0
        self.path_state = None
        self.pose = None
        self.active_path_points = None
        self.active_path_frame_id = None
        self.active_path_source = None
        self._held_local_path_msg = None
        self._held_local_path_until_ns = 0

        self.lane_change_needed = False
        self.manual_lane_change_trigger = False
        self.lane_change_needed_input = False
        self.parking_requested = False
        self.latest_lateral_reason = int(LateralCommand.REASON_NONE)

        self.lane_change_active = False
        self.lane_change_path = None
        self.lane_change_hold_active = False
        self.lane_change_target_offset_m = 0.0
        self.return_path = None
        self.return_active = False
        self._clear_start_ns = 0
        self._lane_change_start_pos = None
        self._lane_change_start_ns = 0
        self._last_lane_change_needed = None
        self._debug_last_ns = {}
        self.latest_locked_obstacle = None
        self.active_maneuver_path = None
        self.active_maneuver_meta = None
        self.outside_zone_stop_active = False
        self._last_completed_maneuver_track_id = -1
        self._last_completed_maneuver_end_s = -1.0
        self._last_completed_maneuver_ns = 0
        self._post_return_rebuild_block_until_ns = 0
        self._last_maneuver_failure = None
        self._rejoin_anchor_sequence = 0
        self._last_rejoin_anchor_publish_ns = 0

        # caching
        self._nearest_idx_global = None
        self._nearest_idx_active = None
        self._nearest_idx_lane_change = None
        self._projection_seg_global = None
        self._projection_seg_maneuver = None
        self._nearest_window = max(200, self.path_roi_vis_ahead_pts * 4)
        self._adj_points_cache = {}
        self._node_seq_cache = {}
        self._roi_cache = PathRoiCache()
        self._lane_change_cache_state = None
        self._return_cache_state = None
        self._last_path_source = None

        # ROS 통신
        self.create_subscription(Path, self.track_path_topic, self._track_path_cb, 10)
        self.create_subscription(
            Int32MultiArray, self.track_path_node_ids_topic, self._node_ids_cb, 10
        )
        self.create_subscription(
            PathTrackingState, self.path_tracking_state_topic, self._path_state_cb, 10
        )
        self.create_subscription(PoseStamped, self.pf_pose_topic, self._pose_cb, 20)
        self.create_subscription(
            ObstacleState, self.locked_obstacle_topic, self._locked_obstacle_cb, 10
        )

        self.create_subscription(Bool, self.lane_change_needed_topic, self._lane_change_cb, 10)
        if self.lateral_cmd_topic:
            self.create_subscription(
                LateralCommand, self.lateral_cmd_topic, self._lateral_cmd_cb, 10
            )
        if self.manual_lane_change_topic:
            self.create_subscription(
                Bool, self.manual_lane_change_topic, self._manual_trigger_cb, 10
            )

        self.local_path_pub = self.create_publisher(Path, self.local_path_topic, 10)
        self.debug_pub = self.create_publisher(String, self.debug_topic, 10)
        self.planner_state_pub = self.create_publisher(
            PlannerState, self.planner_state_topic, 10
        )
        self.local_path_source_pub = self.create_publisher(
            String, self.local_path_source_topic, 10
        )
        self.lane_change_path_active_pub = self.create_publisher(
            Bool, self.lane_change_path_active_topic, 10
        )
        if self.publish_lane_change_triggers:
            self.lane_change_started_pub = self.create_publisher(
                Bool, self.lane_change_started_topic, 10
            )
            self.lane_return_completed_pub = self.create_publisher(
                Bool, self.lane_return_completed_topic, 10
            )
        else:
            self.lane_change_started_pub = None
            self.lane_return_completed_pub = None
        if self.publish_lane_rejoin_anchor:
            self.lane_rejoin_anchor_pub = self.create_publisher(
                LaneRejoinAnchor, self.lane_rejoin_anchor_topic, 10
            )
        else:
            self.lane_rejoin_anchor_pub = None
        self.lane_change_nodes_pub = self.create_publisher(
            Int32MultiArray, self.lane_change_nodes_topic, 10
        )
        if self.publish_path_roi_markers:
            self.path_roi_marker_pub = self.create_publisher(
                MarkerArray, self.path_roi_marker_topic, 10
            )
        else:
            self.path_roi_marker_pub = None

        timer_period = 1.0 / max(1.0, self.publish_rate_hz)
        self.timer = self.create_timer(timer_period, self._timer_cb)

        self.get_logger().info("LocalPathPlanner (Separated) started.")
        self.get_logger().info(
            f"lane_change_sections loaded: {self.lane_change_sections}"
        )

    # =========================================================
    # trigger publish helpers
    # =========================================================
    def _publish_lane_change_started(self, active: bool):
        if not self.publish_lane_change_triggers or self.lane_change_started_pub is None:
            return
        msg = Bool()
        msg.data = bool(active)
        self.lane_change_started_pub.publish(msg)

    def _publish_lane_return_completed(self):
        if (
            not self.publish_lane_change_triggers
            or self.lane_return_completed_pub is None
        ):
            return
        msg = Bool()
        msg.data = True
        self.lane_return_completed_pub.publish(msg)

    @staticmethod
    def _path_uid(path_msg: Path) -> int:
        if path_msg is None or not path_msg.poses:
            return 0
        sig = 1469598103934665603  # FNV-1a 64-bit
        prime = 1099511628211
        sig ^= int(len(path_msg.poses)) & 0xFFFFFFFFFFFFFFFF
        sig = (sig * prime) & 0xFFFFFFFFFFFFFFFF
        for pose_stamped in path_msg.poses:
            qx = int(round(float(pose_stamped.pose.position.x) * 1000.0))
            qy = int(round(float(pose_stamped.pose.position.y) * 1000.0))
            sig ^= qx & 0xFFFFFFFFFFFFFFFF
            sig = (sig * prime) & 0xFFFFFFFFFFFFFFFF
            sig ^= qy & 0xFFFFFFFFFFFFFFFF
            sig = (sig * prime) & 0xFFFFFFFFFFFFFFFF
        return int(sig & 0xFFFFFFFF)

    def _global_yaw_at(self, idx: int) -> float:
        if not self.global_points:
            return 0.0
        n = len(self.global_points)
        idx = max(0, min(int(idx), n - 1))
        if n == 1:
            return 0.0
        if idx + 1 < n:
            x0, y0 = self.global_points[idx]
            x1, y1 = self.global_points[idx + 1]
        else:
            x0, y0 = self.global_points[idx - 1]
            x1, y1 = self.global_points[idx]
        return math.atan2(float(y1) - float(y0), float(x1) - float(x0))

    def _build_rejoin_anchor_msg(self, meta: dict):
        if (
            meta is None
            or self.global_path_msg is None
            or not self.global_points
        ):
            return None

        n = len(self.global_points)
        if n < 2:
            return None

        end_idx = int(meta.get("end_idx", -1))
        if end_idx < 0:
            return None
        end_idx = max(0, min(end_idx, n - 1))

        tail_end_idx = int(meta.get("tail_end_idx", end_idx))
        tail_end_idx = max(end_idx, min(tail_end_idx, n - 1))

        end_s = float(meta.get("end_s", -1.0))
        tail_end_s = float(meta.get("tail_end_s", end_s))
        if tail_end_s < end_s:
            tail_end_s = end_s

        end_node_id = -1
        tail_end_node_id = -1
        if self.global_node_ids:
            if 0 <= end_idx < len(self.global_node_ids):
                end_node_id = int(self.global_node_ids[end_idx])
            if 0 <= tail_end_idx < len(self.global_node_ids):
                tail_end_node_id = int(self.global_node_ids[tail_end_idx])

        end_x, end_y = self.global_points[end_idx]
        end_yaw = self._global_yaw_at(end_idx)

        msg = LaneRejoinAnchor()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = (
            self.global_path_msg.header.frame_id
            if self.global_path_msg.header.frame_id
            else "map"
        )
        msg.sequence = int(self._rejoin_anchor_sequence)
        msg.path_uid = int(self._path_uid(self.global_path_msg))
        msg.end_idx = int(end_idx)
        msg.tail_end_idx = int(tail_end_idx)
        msg.end_s = float(end_s)
        msg.tail_end_s = float(tail_end_s)
        msg.end_node_id = int(end_node_id)
        msg.tail_end_node_id = int(tail_end_node_id)
        msg.end_x = float(end_x)
        msg.end_y = float(end_y)
        msg.end_yaw = float(end_yaw)
        return msg

    def _publish_lane_rejoin_anchor(self, meta=None, force=False, reason=""):
        if (
            not self.publish_lane_rejoin_anchor
            or self.lane_rejoin_anchor_pub is None
        ):
            return False

        now_ns = self.get_clock().now().nanoseconds
        if not force:
            period_ns = int(1e9 / self.lane_rejoin_anchor_republish_hz)
            if (
                self._last_rejoin_anchor_publish_ns > 0
                and now_ns - self._last_rejoin_anchor_publish_ns < period_ns
            ):
                return False

        source_meta = meta if meta is not None else self.active_maneuver_meta
        anchor_msg = self._build_rejoin_anchor_msg(source_meta)
        if anchor_msg is None:
            return False

        self.lane_rejoin_anchor_pub.publish(anchor_msg)
        self._last_rejoin_anchor_publish_ns = int(now_ns)
        self._rejoin_anchor_sequence += 1
        self._publish_debug(
            (
                "lane_rejoin_anchor published "
                f"(seq={anchor_msg.sequence}, end_idx={anchor_msg.end_idx}, "
                f"tail_end_idx={anchor_msg.tail_end_idx}, reason={reason or 'periodic'})"
            ),
            throttle_sec=0.5,
            key="lane_rejoin_anchor_pub",
        )
        return True

    # =========================================================
    # 입력 콜백
    # =========================================================
    def _lane_change_cb(self, msg: Bool):
        self.lane_change_needed_input = bool(msg.data)
        self._update_lane_change_needed(reason="topic")

    def _lateral_cmd_cb(self, msg: LateralCommand):
        prev_parking = self.parking_requested
        self.parking_requested = msg.command == LateralCommand.COMMAND_PARKING
        self.latest_lateral_reason = int(msg.reason)

        self.lane_change_needed_input = (
            msg.command == LateralCommand.COMMAND_LANE_CHANGE
        )
        self._update_lane_change_needed(reason="lateral_cmd")

        if self.parking_requested and not prev_parking:
            self.get_logger().warn(
                "Parking lateral command received, but no dedicated parking path generator is implemented yet.",
                throttle_duration_sec=2.0,
            )
            self._publish_debug(
                "Parking lateral command received; keeping global path until parking path is implemented.",
                throttle_sec=2.0,
                key="parking_cmd_received",
            )
        elif prev_parking and not self.parking_requested:
            self._publish_debug(
                "Parking lateral command cleared.",
                throttle_sec=0.5,
                key="parking_cmd_cleared",
            )

    def _manual_trigger_cb(self, msg: Bool):
        self.manual_lane_change_trigger = bool(msg.data)
        if self.manual_lane_change_trigger:
            self._clear_start_ns = 0
        self._update_lane_change_needed(reason="manual")

    def _update_lane_change_needed(self, reason=""):
        prev = self.lane_change_needed
        self.lane_change_needed = (
            self.lane_change_needed_input or self.manual_lane_change_trigger
        )
        if prev != self.lane_change_needed:
            state = "ON" if self.lane_change_needed else "OFF"
            self.get_logger().info(
                f"lane_change_needed -> {state} (reason={reason})"
            )
            self._publish_debug(
                f"lane_change_needed -> {state} (reason={reason})",
                throttle_sec=0.5,
                key="lc_needed_state",
            )

    def _freeze_track_reference_updates(self):
        return (
            self.use_fixed_maneuver_planner
            and self.maneuver_freeze_after_build
            and self.active_maneuver_meta is not None
        )

    def _track_path_cb(self, msg: Path):
        new_points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if self._freeze_track_reference_updates():
            if new_points != self.global_points:
                self._publish_debug(
                    "Ignoring switched /global_path update while fixed maneuver is active",
                    throttle_sec=0.5,
                    key="freeze_track_path_update",
                )
            return
        if new_points != self.global_points:
            self.global_path_version += 1
            self._nearest_idx_global = None
            self._projection_seg_global = None
            self._invalidate_return_cache()
            self._invalidate_lane_change_cache()
            self._clear_active_maneuver(reason="global_path_updated")
        self.global_path_msg = msg
        self.global_points = new_points
        self.global_s = self._build_global_s(new_points)

    def _node_ids_cb(self, msg: Int32MultiArray):
        new_node_ids = list(msg.data)
        if self._freeze_track_reference_updates():
            if new_node_ids != self.global_node_ids:
                self._publish_debug(
                    "Ignoring switched track_path_node_ids update while fixed maneuver is active",
                    throttle_sec=0.5,
                    key="freeze_track_node_ids_update",
                )
            return
        if new_node_ids != self.global_node_ids:
            self.global_node_ids_version += 1
            self._node_seq_cache.clear()
            self._adj_points_cache.clear()
            self._invalidate_lane_change_cache()
        self.global_node_ids = new_node_ids

    def _path_state_cb(self, msg: PathTrackingState):
        self.path_state = msg
        node_id = None
        if self.global_node_ids and 0 <= int(msg.path_index) < len(self.global_node_ids):
            node_id = int(self.global_node_ids[int(msg.path_index)])
        self._publish_debug(
            f"path_state: idx={msg.path_index} edge(field)={msg.edge_id} node={node_id} in_zone={msg.in_lane_change_zone}",
            throttle_sec=0.5,
            key="path_state",
        )

    def _pose_cb(self, msg: PoseStamped):
        self.pose = msg.pose

    def _locked_obstacle_cb(self, msg: ObstacleState):
        self.latest_locked_obstacle = msg

    # =========================================================
    # 메인 루프
    # =========================================================
    def _timer_cb(self):
        if not self.global_path_msg or not self.global_points:
            return

        if self.use_fixed_maneuver_planner:
            self._timer_cb_fixed_maneuver()
            return

        now_ns = self.get_clock().now().nanoseconds
        in_zone = self._in_lane_change_zone()

        if self.parking_requested:
            self.lane_change_active = False
            self.lane_change_hold_active = False
            self.lane_change_target_offset_m = 0.0
            self.return_active = False
            self._invalidate_lane_change_cache()
            self._invalidate_return_cache()
            self._clear_start_ns = 0
            if self.global_path_msg:
                self._publish_global_reference(source="parking_passthrough")
            self._publish_debug(
                "Parking lateral command active: publishing global path (parking path not implemented).",
                throttle_sec=2.0,
                key="parking_passthrough",
            )
            self._publish_path_roi_markers()
            return

        # 1. 복귀 로직
        if self.return_active:
            if not self.automatic_return_enabled:
                self.return_active = False
                self._invalidate_return_cache()
            else:
                if self.lane_change_needed:
                    self.return_active = False
                    self.lane_change_hold_active = True
                    self._invalidate_return_cache()
                else:
                    if self._is_back_on_global():
                        self.return_active = False
                        self.lane_change_hold_active = False
                        self.lane_change_target_offset_m = 0.0
                        self._invalidate_return_cache()
                        self._invalidate_lane_change_cache()
                        self._publish_lane_change_started(False)
                        self._publish_lane_return_completed()
                        self._publish_debug(
                            "Lane return completed",
                            throttle_sec=0.5,
                            key="lane_return_completed",
                        )
                    else:
                        return_path = self._get_return_path()
                        if return_path:
                            self._publish_path(return_path, source="return")
                            return

        # 2. 차선 변경 진행 중
        if self.lane_change_active:
            if not self.lane_change_needed:
                if self._clear_start_ns == 0:
                    self._clear_start_ns = now_ns
                elapsed = (now_ns - self._clear_start_ns) / 1e9

                if (elapsed < self.return_clear_delay_sec or
                    not self._lane_change_min_distance_ok() or
                    not self._lane_change_min_time_ok()):
                    lane_path = self._get_lane_change_path()
                    if lane_path:
                        self.lane_change_path = lane_path
                else:
                    self._clear_start_ns = 0
                    self.lane_change_active = False
                    self.lane_change_hold_active = True
                    if self.automatic_return_enabled:
                        self._invalidate_lane_change_cache()
                        self.return_active = True
                        return_path = self._get_return_path(force=True)
                        if return_path:
                            self._publish_path(return_path, source="return")
                            return
                    else:
                        self.return_active = False
                        self.lane_change_hold_active = bool(
                            self.hold_adjacent_lane_after_change
                        )
                        self._publish_lane_change_started(False)
                        self.get_logger().info(
                            "Lane change ramp completed: adjacent hold active",
                            throttle_duration_sec=1.0,
                        )
                        self._publish_debug(
                            "Lane change ramp completed: adjacent hold active",
                            throttle_sec=1.0,
                            key="adjacent_hold_enter",
                        )
            else:
                self._clear_start_ns = 0
                self.lane_change_hold_active = False
                if self._lane_change_start_pos is None:
                    self._lane_change_start_pos = self._current_pose_xy()
                    self._lane_change_start_ns = now_ns

                lane_path = self._get_lane_change_path()
                if lane_path:
                    self.lane_change_path = lane_path

        if (
            self.lane_change_hold_active
            and not self.lane_change_active
            and not self.return_active
        ):
            if self.automatic_return_enabled and not self.lane_change_needed:
                self.return_active = True
                return_path = self._get_return_path(force=True)
                if return_path:
                    self._publish_path(return_path, source="return")
                    return
                self.return_active = False
            else:
                hold_path = self._build_hold_path()
                if hold_path:
                    self.lane_change_path = hold_path

        # 3. 차선 변경 시작 트리거
        if (not self.lane_change_active and not self.return_active and
            not self.lane_change_hold_active and
            self.lane_change_needed and self.path_state and in_zone):

            lane_path = self._get_lane_change_path(force=True)
            if lane_path:
                self.lane_change_hold_active = False
                self.lane_change_active = True
                self._lane_change_start_pos = self._current_pose_xy()
                self._lane_change_start_ns = now_ns
                self.lane_change_path = lane_path
                self._publish_lane_change_started(True)
                self.get_logger().info("Lane Change Sequence STARTED!")
                self._publish_debug(
                    "Lane Change Sequence STARTED!",
                    throttle_sec=1.0,
                    key="lc_started",
                )
        elif self.lane_change_needed and self.path_state and not in_zone:
            self.get_logger().info(
                "Lane change blocked: not in lane_change_zone",
                throttle_duration_sec=2.0,
            )
            self._publish_debug(
                "Lane change blocked: not in lane_change_zone",
                throttle_sec=2.0,
                key="lc_block_not_in_zone",
            )
        elif self.lane_change_needed and not self.path_state:
            self.get_logger().warn(
                "Lane change blocked: path_state missing",
                throttle_duration_sec=2.0,
            )
            self._publish_debug(
                "Lane change blocked: path_state missing",
                throttle_sec=2.0,
                key="lc_block_path_state_missing",
            )

        # 4. 경로 발행
        if self.stop_on_obstacle and self.lane_change_needed:
            if self._publish_stop_path():
                self.get_logger().info(
                    "Obstacle stop active: published stop path",
                    throttle_duration_sec=1.0,
                )
                return
            self.get_logger().warn(
                "Obstacle stop requested but pose/path not ready",
                throttle_duration_sec=2.0,
            )

        if self.lane_change_active and self.lane_change_path:
            self._publish_path(self.lane_change_path, source="lane_change")
        elif self.lane_change_hold_active and self.lane_change_path:
            self._publish_path(self.lane_change_path, source="adjacent_hold")
        elif (
            not self.lane_change_active
            and not self.return_active
            and not self.lane_change_hold_active
        ):
            if self.global_path_msg:
                self._publish_global_reference(source="global")

        self._publish_path_roi_markers()

    def _timer_cb_fixed_maneuver(self):
        now_ns = self.get_clock().now().nanoseconds
        in_zone = self._in_lane_change_zone()
        current_idx = self._current_reference_index()

        if self.parking_requested:
            self._clear_active_maneuver(reason="parking")
            self.outside_zone_stop_active = False
            if self.global_path_msg:
                self._publish_global_reference(source="parking_passthrough")
            self._publish_planner_state(
                mode="parking_passthrough",
                selected_candidate="fixed_maneuver",
                stop_required=False,
                note="parking_passthrough",
            )
            self._publish_path_roi_markers()
            return

        if self.active_maneuver_path is not None and self.active_maneuver_meta is not None:
            if self._active_maneuver_completed(current_idx):
                self._clear_active_maneuver(
                    reason="completed", publish_completion=True
                )
                if self.global_path_msg:
                    self._publish_global_reference(source="global")
                self._publish_planner_state(
                    mode="global",
                    selected_candidate="fixed_maneuver",
                    stop_required=False,
                    note="maneuver_completed_same_tick_blocked",
                )
                self._publish_path_roi_markers()
                return
            else:
                self.outside_zone_stop_active = False
                self._publish_lane_rejoin_anchor(
                    meta=self.active_maneuver_meta,
                    force=False,
                    reason="maneuver_active",
                )
                self._publish_path(self.active_maneuver_path, source="maneuver")
                self._publish_planner_state(
                    mode="maneuver_active",
                    selected_candidate="fixed_maneuver",
                    stop_required=False,
                    note="fixed_maneuver_active",
                )
                self._publish_path_roi_markers()
                return

        self.outside_zone_stop_active = False

        if self.lane_change_needed:
            if in_zone:
                maneuver = self._build_fixed_lane_change_maneuver()
                if maneuver is not None:
                    self.active_maneuver_path = maneuver["path_msg"]
                    self.active_maneuver_meta = maneuver
                    self._publish_lane_rejoin_anchor(
                        meta=maneuver,
                        force=True,
                        reason="maneuver_built",
                    )
                    self._publish_lane_change_started(True)
                    self._publish_debug(
                        (
                            "Fixed maneuver built: "
                            f"mode={maneuver.get('maneuver_profile_mode', self.maneuver_profile_mode)} "
                            f"offset={maneuver['target_offset_m']:.2f} "
                            f"profile={maneuver.get('target_offset_profile', 'primary')} "
                            f"entry_ramp={maneuver.get('entry_ramp_used_m', 0.0):.2f} "
                            f"return_ramp={maneuver.get('return_ramp_used_m', 0.0):.2f} "
                            f"center_dist={maneuver.get('center_dist_m', -1.0):.2f} "
                            f"start_dist={maneuver.get('ad_start_dist_m', -1.0):.2f} "
                            f"total_dist={maneuver.get('ad_total_distance_m', -1.0):.2f} "
                            f"k_allowed={maneuver.get('k_allowed', 0.0):.2f} "
                            f"k_path={maneuver.get('k_path_max', 0.0):.2f} "
                            f"preview_req={maneuver.get('required_preview_m', 0.0):.2f} "
                            f"preview_avail={maneuver.get('available_preview_m', 0.0):.2f} "
                            f"iter={maneuver.get('rebuild_iter', 0)}"
                        ),
                        throttle_sec=0.5,
                        key="fixed_maneuver_built",
                    )
                    self._publish_path(self.active_maneuver_path, source="maneuver")
                    self._publish_planner_state(
                        mode="maneuver_active",
                        selected_candidate="fixed_maneuver",
                        stop_required=False,
                        note="fixed_maneuver_built",
                    )
                    self._publish_path_roi_markers()
                    return
                failure = self._last_maneuver_failure or {}
                if self.global_path_msg:
                    self._publish_global_reference(source="global")
                self._publish_planner_state(
                    mode="global",
                    selected_candidate="fixed_maneuver",
                    stop_required=False,
                    note=str(failure.get("note", "maneuver_blocked_no_locked_obstacle")),
                )
            elif self._should_stop_outside_lane_change_zone(current_idx):
                self.outside_zone_stop_active = False
                if self.global_path_msg:
                    self._publish_global_reference(source="global")
                self._publish_planner_state(
                    mode="global",
                    selected_candidate="outside_zone_blocked",
                    stop_required=False,
                    note="outside_zone_blocked_continue_global",
                )
                self._publish_path_roi_markers()
                return
            else:
                if self.global_path_msg:
                    self._publish_global_reference(source="global")
                self._publish_planner_state(
                    mode="global",
                    selected_candidate="fixed_maneuver",
                    stop_required=False,
                    note="lane_change_needed_waiting_for_zone_or_obstacle",
                )
        else:
            if self.global_path_msg:
                self._publish_global_reference(source="global")
            self._publish_planner_state(
                mode="global",
                selected_candidate="fixed_maneuver",
                stop_required=False,
                note="global_follow",
            )

        self._publish_path_roi_markers()

    # =========================================================
    # 헬퍼
    # =========================================================
    def _build_global_s(self, points):
        return build_arc_length(points)

    def _set_maneuver_failure(
        self,
        reason,
        *,
        note=None,
        stop_required=False,
        debug_text=None,
        throttle_sec=0.5,
        debug_key=None,
        **extra,
    ):
        self._last_maneuver_failure = {
            "reason": str(reason),
            "note": str(note or reason),
            "stop_required": bool(stop_required),
        }
        self._last_maneuver_failure.update(extra)
        if debug_text:
            self._publish_debug(
                str(debug_text),
                throttle_sec=throttle_sec,
                key=debug_key or f"fixed_maneuver_{reason}",
            )
        return None

    def _allowed_maneuver_curvature(self):
        steer_deg = max(0.1, float(self.vehicle_max_steer_deg))
        steer_rad = math.radians(steer_deg)
        return (
            math.tan(steer_rad)
            / max(0.05, float(self.vehicle_wheelbase_m))
            * float(self.maneuver_curvature_margin)
        )

    def _hard_min_target_offset(self):
        return max(
            0.0,
            0.5 * float(self.track_clear_lane_width_m)
            + float(self.track_lane_line_thickness_m)
            + 0.5 * float(self.vehicle_width_m)
            + float(self.maneuver_body_clearance_margin_m),
        )

    def _required_ramp_lower_bound(self, offset_m, k_allowed):
        offset_mag = abs(float(offset_m))
        if offset_mag <= self.maneuver_curvature_epsilon:
            return 0.0
        return math.sqrt(
            6.0 * offset_mag / max(self.maneuver_curvature_epsilon, float(k_allowed))
        )

    def _required_preview_m(self, entry_ramp_m, obstacle_length_m):
        return (
            0.5 * float(obstacle_length_m)
            + float(self.maneuver_rear_clear_m)
            + float(entry_ramp_m)
        )

    def _path_curvature_stats(self, points):
        if not points or len(points) < 3:
            return {
                "max_curvature": 0.0,
                "mean_curvature": 0.0,
                "idx_max": -1,
                "count": 0,
            }

        curvatures = []
        idx_max = -1
        max_curvature = 0.0
        for i in range(1, len(points) - 1):
            x0, y0 = points[i - 1]
            x1, y1 = points[i]
            x2, y2 = points[i + 1]
            a = math.hypot(float(x1) - float(x0), float(y1) - float(y0))
            b = math.hypot(float(x2) - float(x1), float(y2) - float(y1))
            c = math.hypot(float(x2) - float(x0), float(y2) - float(y0))
            if min(a, b, c) <= self.maneuver_curvature_epsilon:
                continue
            cross = (
                (float(x1) - float(x0)) * (float(y2) - float(y0))
                - (float(y1) - float(y0)) * (float(x2) - float(x0))
            )
            curvature = abs(2.0 * float(cross) / max(a * b * c, self.maneuver_curvature_epsilon))
            curvatures.append(curvature)
            if curvature > max_curvature:
                max_curvature = curvature
                idx_max = i

        if not curvatures:
            return {
                "max_curvature": 0.0,
                "mean_curvature": 0.0,
                "idx_max": -1,
                "count": 0,
            }
        return {
            "max_curvature": float(max_curvature),
            "mean_curvature": float(sum(curvatures) / float(len(curvatures))),
            "idx_max": int(idx_max),
            "count": int(len(curvatures)),
        }

    def _offset_sign_reference(self, estimated_offset_m):
        est = float(estimated_offset_m)
        if abs(est) > self.maneuver_curvature_epsilon:
            return math.copysign(1.0, est)

        for candidate in (
            self.maneuver_target_offset_primary_m,
            self.maneuver_target_offset_m,
            self.maneuver_target_offset_fallback_m,
        ):
            if abs(float(candidate)) > self.maneuver_curvature_epsilon:
                return math.copysign(1.0, float(candidate))
        return 1.0

    def _select_maneuver_target_offsets(self, estimated_offset_m):
        sign = self._offset_sign_reference(estimated_offset_m)
        hard_min = self._hard_min_target_offset()

        if not self.maneuver_use_scale_car_offset_policy:
            target_mag = 0.0
            if self.maneuver_use_estimated_lane_offset:
                target_mag = abs(float(estimated_offset_m))
            if target_mag <= self.maneuver_curvature_epsilon:
                target_mag = abs(float(self.maneuver_target_offset_m))
            if target_mag <= self.maneuver_curvature_epsilon:
                target_mag = max(0.1, float(self.lane_width_m))
            target_mag = max(target_mag, hard_min)
            return [{
                "profile": "legacy",
                "target_offset_m": math.copysign(target_mag, sign),
                "hard_min_m": hard_min,
                "degraded": False,
            }]

        primary_mag = abs(float(self.maneuver_target_offset_primary_m))
        if primary_mag <= self.maneuver_curvature_epsilon:
            primary_mag = abs(float(self.maneuver_target_offset_m))
        primary_mag = max(primary_mag, hard_min)

        candidates = [{
            "profile": "primary",
            "target_offset_m": math.copysign(primary_mag, sign),
            "hard_min_m": hard_min,
            "degraded": False,
        }]

        if self.maneuver_offset_fallback_enabled and not self.maneuver_strict_lane_center_shift:
            fallback_mag = abs(float(self.maneuver_target_offset_fallback_m))
            fallback_mag = max(fallback_mag, hard_min)
            if fallback_mag + self.maneuver_curvature_epsilon < primary_mag:
                candidates.append({
                    "profile": "fallback",
                    "target_offset_m": math.copysign(fallback_mag, sign),
                    "hard_min_m": hard_min,
                    "degraded": True,
                })
        return candidates

    def _project_xy_to_path(
        self,
        points,
        s_values,
        x,
        y,
        *,
        seed_seg=None,
        window=None,
    ):
        if not points or not s_values or len(points) < 2 or len(s_values) != len(points):
            return None

        seg_count = len(points) - 1
        start = 0
        end = seg_count - 1
        if seed_seg is not None and window is not None:
            w = max(1, int(window))
            start = max(0, int(seed_seg) - w)
            end = min(seg_count - 1, int(seed_seg) + w)

        best = None
        best_d2 = None
        for i in range(start, end + 1):
            ax, ay = points[i]
            bx, by = points[i + 1]
            vx = float(bx) - float(ax)
            vy = float(by) - float(ay)
            vv = vx * vx + vy * vy
            if vv < 1e-9:
                continue
            t = ((float(x) - float(ax)) * vx + (float(y) - float(ay)) * vy) / vv
            t = max(0.0, min(1.0, t))
            proj_x = float(ax) + t * vx
            proj_y = float(ay) + t * vy
            dx = float(x) - proj_x
            dy = float(y) - proj_y
            d2 = dx * dx + dy * dy
            if best_d2 is not None and d2 >= best_d2:
                continue

            seg_len = math.sqrt(vv)
            tx = vx / seg_len
            ty = vy / seg_len
            nx = -ty
            ny = tx
            signed_d = dx * nx + dy * ny
            proj_s = float(s_values[i]) + seg_len * t
            idx = i if t < 0.5 else (i + 1)
            best_d2 = d2
            best = {
                "idx": int(max(0, min(idx, len(points) - 1))),
                "seg_idx": int(i),
                "s": float(proj_s),
                "d": float(signed_d),
                "distance": float(math.sqrt(d2)),
                "x": float(proj_x),
                "y": float(proj_y),
            }

        return best

    def _project_pose_to_global_path(self):
        if not self.pose or not self.global_points or not self.global_s:
            return None

        pose_x = float(self.pose.position.x)
        pose_y = float(self.pose.position.y)
        projection = self._project_xy_to_path(
            self.global_points,
            self.global_s,
            pose_x,
            pose_y,
            seed_seg=self._projection_seg_global,
            window=max(20, self._nearest_window // 4),
        )
        if projection is None:
            projection = self._project_xy_to_path(
                self.global_points,
                self.global_s,
                pose_x,
                pose_y,
            )
        if projection is not None:
            self._projection_seg_global = int(projection["seg_idx"])
        return projection

    def _project_pose_to_active_maneuver(self):
        if self.pose is None or self.active_maneuver_meta is None:
            return None
        points = self.active_maneuver_meta.get("points")
        s_values = self.active_maneuver_meta.get("path_s")
        if not points or not s_values:
            return None

        pose_x = float(self.pose.position.x)
        pose_y = float(self.pose.position.y)
        projection = self._project_xy_to_path(
            points,
            s_values,
            pose_x,
            pose_y,
            seed_seg=self._projection_seg_maneuver,
            window=max(10, self.transition_follow_points * 8),
        )
        if projection is None:
            projection = self._project_xy_to_path(points, s_values, pose_x, pose_y)
        if projection is not None:
            self._projection_seg_maneuver = int(projection["seg_idx"])
        return projection

    def _current_reference_sample(self):
        projection = self._project_pose_to_global_path()
        state_idx = None
        state_s = None
        state_dist = None
        if self.path_state is not None:
            try:
                cand_idx = int(self.path_state.path_index)
                if 0 <= cand_idx < len(self.global_points):
                    state_idx = cand_idx
            except Exception:
                state_idx = None
            try:
                state_s = float(self.path_state.s_on_path)
            except Exception:
                state_s = None
            try:
                state_dist = float(self.path_state.distance_to_path)
            except Exception:
                state_dist = None

        if projection is None:
            if state_idx is None:
                return None
            return {
                "idx": int(state_idx),
                "s": float(self.global_s[int(state_idx)]),
                "distance": float(state_dist) if state_dist is not None else math.inf,
                "source": "path_state_only",
            }

        if (
            state_idx is not None
            and state_s is not None
            and state_dist is not None
            and state_dist <= self.planner_reference_state_max_distance_m
            and abs(int(state_idx) - int(projection["idx"]))
            <= self.planner_reference_idx_consistency_max
            and abs(float(state_s) - float(projection["s"]))
            <= self.planner_reference_s_consistency_max_m
        ):
            return {
                "idx": int(state_idx),
                "s": float(state_s),
                "distance": float(state_dist),
                "source": "path_state",
            }

        if state_idx is not None and state_s is not None:
            self._publish_debug(
                (
                    "reference fallback -> planner_projection "
                    f"(state_idx={state_idx}, proj_idx={projection['idx']}, "
                    f"state_s={state_s:.2f}, proj_s={projection['s']:.2f}, "
                    f"state_dist={(state_dist if state_dist is not None else -1.0):.2f})"
                ),
                throttle_sec=0.5,
                key="reference_projection_fallback",
            )

        return {
            "idx": int(projection["idx"]),
            "s": float(projection["s"]),
            "distance": float(projection["distance"]),
            "source": "planner_projection",
        }

    def _clear_active_maneuver(self, reason="", publish_completion=False):
        completed_meta = self.active_maneuver_meta if self.active_maneuver_meta is not None else None
        had_maneuver = completed_meta is not None
        self.active_maneuver_path = None
        self.active_maneuver_meta = None
        self._projection_seg_maneuver = None
        if had_maneuver and publish_completion:
            now_ns = self.get_clock().now().nanoseconds
            self._last_completed_maneuver_track_id = int(
                completed_meta.get("locked_track_id", -1)
            )
            self._last_completed_maneuver_end_s = float(
                completed_meta.get("end_s", -1.0)
            )
            self._last_completed_maneuver_ns = int(now_ns)
            self._post_return_rebuild_block_until_ns = int(
                now_ns + max(0.0, self.maneuver_post_return_block_sec) * 1e9
            )
            self._publish_lane_rejoin_anchor(
                meta=completed_meta,
                force=True,
                reason=f"completion:{reason or 'done'}",
            )
            self._publish_lane_change_started(False)
            self._publish_lane_return_completed()
            self._publish_debug(
                f"Fixed maneuver cleared ({reason or 'done'})",
                throttle_sec=0.5,
                key="fixed_maneuver_cleared",
            )

    def _active_maneuver_completed(self, current_idx):
        if self.active_maneuver_meta is None:
            return False
        projection = self._project_pose_to_active_maneuver()
        path_s = self.active_maneuver_meta.get("path_s")
        if projection is not None and path_s:
            remaining_m = float(path_s[-1]) - float(projection["s"])
            if remaining_m <= self.maneuver_completion_remaining_m:
                return True
        end_s = self.active_maneuver_meta.get("end_s")
        global_projection = self._project_pose_to_global_path()
        if global_projection is not None and end_s is not None:
            if float(global_projection["s"]) >= (
                float(end_s) - self.maneuver_completion_remaining_m
            ):
                return True
        if current_idx is None:
            return False
        return int(current_idx) >= int(self.active_maneuver_meta["end_idx"])

    def _has_valid_locked_obstacle(self):
        if self.latest_locked_obstacle is None:
            return False
        try:
            return int(self.latest_locked_obstacle.track_id) >= 0
        except Exception:
            return False

    def _locked_obstacle_length_m(self):
        if self.latest_locked_obstacle is None:
            return float(self.maneuver_obstacle_length_m)
        try:
            length_est = float(self.latest_locked_obstacle.length_est)
        except Exception:
            length_est = 0.0
        if length_est <= 1e-3:
            length_est = float(self.maneuver_obstacle_length_m)
        return max(0.05, length_est)

    def _effective_locked_obstacle_ds(self, current_idx=None):
        ego_s = self._current_reference_s()
        if ego_s is None:
            if current_idx is None:
                current_idx = self._current_reference_index()
            if current_idx is None or not self.global_s:
                return None
            ego_s = float(self.global_s[int(current_idx)])
        if not self.global_s:
            return None
        if not self._has_valid_locked_obstacle():
            return None
        obs_s = float(self.latest_locked_obstacle.s_obs)
        ds = obs_s - ego_s
        if self.stop_outside_zone_use_obstacle_length:
            ds -= 0.5 * self._locked_obstacle_length_m()
        return ds

    def _should_stop_outside_lane_change_zone(self, current_idx):
        if not self.stop_outside_zone_enabled:
            return False
        ds = self._effective_locked_obstacle_ds(current_idx)
        if ds is None:
            return False
        return 0.0 < float(ds) <= float(self.stop_outside_zone_distance_m)

    def _index_from_s(self, target_s):
        if not self.global_s:
            return None
        target_s = max(0.0, min(float(target_s), float(self.global_s[-1])))
        idx = bisect_left(self.global_s, target_s)
        if idx >= len(self.global_s):
            idx = len(self.global_s) - 1
        return idx

    def _make_path_msg_from_points(self, points, yaws=None):
        if not points or self.global_path_msg is None:
            return None
        msg = Path()
        msg.header.frame_id = self.global_path_msg.header.frame_id
        use_yaws = bool(yaws) and len(yaws) == len(points)
        for idx, (x, y) in enumerate(points):
            pose = PoseStamped()
            pose.header.frame_id = msg.header.frame_id
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            if use_yaws:
                half_yaw = 0.5 * float(yaws[idx])
                pose.pose.orientation.z = math.sin(half_yaw)
                pose.pose.orientation.w = math.cos(half_yaw)
            else:
                pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        return msg

    def _build_maneuver_reference_segment(self, start_idx, tail_end_idx):
        if not self.global_points or not self.global_s:
            return None
        if start_idx is None or tail_end_idx is None:
            return None

        ref_start_idx = max(0, int(start_idx) - self.maneuver_reference_pad_points)
        ref_end_idx = min(
            len(self.global_points) - 1,
            int(tail_end_idx) + self.maneuver_reference_pad_points,
        )
        if ref_end_idx - ref_start_idx + 1 < 2:
            return None

        raw_points = list(self.global_points[ref_start_idx:ref_end_idx + 1])
        raw_s = [float(self.global_s[i]) for i in range(ref_start_idx, ref_end_idx + 1)]
        if len(raw_points) < self.maneuver_reference_min_points:
            if not self.maneuver_frenet_allow_linear_fallback:
                return None
            dense_points = list(raw_points)
        else:
            dense_points = resample_polyline_linear(
                raw_points,
                self.maneuver_reference_resample_ds,
            )
            if len(dense_points) < self.maneuver_reference_min_points:
                if not self.maneuver_frenet_allow_linear_fallback:
                    return None
                dense_points = list(raw_points)

        if len(dense_points) < 2:
            return None

        dense_local_s = build_arc_length(dense_points)
        ref_points = [(float(point[0]), float(point[1])) for point in dense_points]
        ref_s = [float(raw_s[0]) + float(s_val) for s_val in dense_local_s]

        if len(ref_points) < 2 or ref_s[-1] - ref_s[0] < 0.05:
            return None

        return {
            "points": ref_points,
            "global_s": ref_s,
            "start_idx": int(ref_start_idx),
            "end_idx": int(ref_end_idx),
            "start_s": float(ref_s[0]),
            "end_s": float(ref_s[-1]),
        }

    def _evaluate_smoothstep_offset(
        self,
        s_global,
        *,
        entry_start_s,
        plateau_start_s,
        return_start_s,
        end_s,
        target_offset_m,
    ):
        s_val = float(s_global)
        if s_val <= entry_start_s:
            return 0.0
        if s_val < plateau_start_s:
            blend = self._smoothstep(
                (s_val - float(entry_start_s))
                / max(1e-4, float(plateau_start_s) - float(entry_start_s))
            )
            return float(target_offset_m) * blend
        if s_val < return_start_s:
            return float(target_offset_m)
        if s_val < end_s:
            blend = self._smoothstep(
                (s_val - float(return_start_s))
                / max(1e-4, float(end_s) - float(return_start_s))
            )
            return float(target_offset_m) * (1.0 - blend)
        return 0.0

    def _evaluate_ad_fixed_window_offset(
        self,
        s_global,
        *,
        start_s,
        entry_end_s,
        return_start_s,
        end_s,
        target_offset_m,
    ):
        s_val = float(s_global)
        if s_val <= float(start_s):
            return 0.0
        if s_val < float(entry_end_s):
            blend = self._smoothstep(
                (s_val - float(start_s))
                / max(1e-4, float(entry_end_s) - float(start_s))
            )
            return float(target_offset_m) * blend
        if s_val < float(return_start_s):
            return float(target_offset_m)
        if s_val < float(end_s):
            blend = self._smoothstep(
                (s_val - float(return_start_s))
                / max(1e-4, float(end_s) - float(return_start_s))
            )
            return float(target_offset_m) * (1.0 - blend)
        return 0.0

    @staticmethod
    def _normalize_angle(angle):
        return math.atan2(math.sin(float(angle)), math.cos(float(angle)))

    def _anchor_maneuver_head(self, points):
        if not points or self.pose is None:
            return points, 0.0, 0

        anchored = [(float(px), float(py)) for px, py in points]
        pose_x = float(self.pose.position.x)
        pose_y = float(self.pose.position.y)

        raw_gap_m = math.hypot(pose_x - anchored[0][0], pose_y - anchored[0][1])
        if not self.maneuver_head_anchor_always and raw_gap_m > 0.10:
            return anchored, raw_gap_m, 0

        anchored[0] = (pose_x, pose_y)

        blend_count = min(int(self.maneuver_head_blend_points), len(anchored) - 1)
        if blend_count <= 0 or self.maneuver_head_blend_max_yaw_rad <= 1e-6:
            return anchored, raw_gap_m, 0

        pose_yaw = float(self._pose_yaw())
        yaws = compute_path_yaws(anchored)
        if not yaws:
            return anchored, raw_gap_m, 0

        base_points = list(anchored)
        prev_x, prev_y = anchored[0]
        blended_points = 0
        max_yaw_delta = float(self.maneuver_head_blend_max_yaw_rad)
        for i in range(1, blend_count + 1):
            yaw_i = float(yaws[min(i, len(yaws) - 1)])
            yaw_delta = self._normalize_angle(yaw_i - pose_yaw)
            yaw_delta = max(-max_yaw_delta, min(max_yaw_delta, yaw_delta))
            yaw_limited = pose_yaw + yaw_delta

            blend = self._smoothstep(float(i) / float(blend_count + 1))
            yaw_blend = pose_yaw + blend * (yaw_limited - pose_yaw)

            seg_len = math.hypot(
                base_points[i][0] - base_points[i - 1][0],
                base_points[i][1] - base_points[i - 1][1],
            )
            seg_len = max(1e-4, float(seg_len))

            next_x = prev_x + seg_len * math.cos(yaw_blend)
            next_y = prev_y + seg_len * math.sin(yaw_blend)
            anchored[i] = (next_x, next_y)
            prev_x, prev_y = next_x, next_y
            blended_points += 1

        return anchored, raw_gap_m, blended_points

    def _sample_frenet_maneuver_points(
        self,
        reference,
        *,
        sample_start_s,
        sample_end_s,
        offset_evaluator,
        offset_kwargs,
    ):
        if reference is None:
            return None, None
        ref_points = reference.get("points")
        ref_global_s = reference.get("global_s")
        if not ref_points or not ref_global_s or len(ref_points) < 2:
            return None, None

        sample_start_s = max(float(sample_start_s), float(ref_global_s[0]))
        sample_end_s = min(float(sample_end_s), float(ref_global_s[-1]))
        span = float(sample_end_s) - float(sample_start_s)
        if span <= 1e-4:
            return None, None

        sample_count = max(
            int(math.ceil(span / max(1e-4, self.maneuver_output_ds))) + 1,
            self.maneuver_output_min_points,
            self.maneuver_min_publish_points,
        )
        if sample_count < 2:
            return None, None
        ds = span / float(max(1, sample_count - 1))

        points = []
        for k in range(sample_count):
            if k == sample_count - 1:
                s_query = float(sample_end_s)
            else:
                s_query = float(sample_start_s) + float(k) * ds
            sample = sample_polyline_at_s(ref_points, ref_global_s, s_query)
            tangent = tangent_at_s(ref_points, ref_global_s, s_query)
            if sample is None or tangent is None:
                continue
            cx, cy, _ = sample
            tx, ty = tangent
            normal_x = -float(ty)
            normal_y = float(tx)
            offset_m = offset_evaluator(s_query, **offset_kwargs)
            px = float(cx) + normal_x * float(offset_m)
            py = float(cy) + normal_y * float(offset_m)
            if (
                not points
                or math.hypot(px - points[-1][0], py - points[-1][1]) > 1e-4
            ):
                points.append((px, py))

        if len(points) < 2:
            return None, None

        points, head_raw_gap_m, head_blended_points = self._anchor_maneuver_head(points)
        if self.pose is not None and (
            head_raw_gap_m > 0.03 or head_blended_points > 0
        ):
            self._publish_debug(
                (
                    "head_anchor_applied=1 "
                    f"head_raw_gap_m={head_raw_gap_m:.3f} "
                    f"head_blend_points={head_blended_points} "
                    f"head_blend_max_yaw_deg={math.degrees(self.maneuver_head_blend_max_yaw_rad):.1f}"
                ),
                throttle_sec=0.5,
                key="maneuver_head_anchor",
            )

        yaws = compute_path_yaws(points) if self.maneuver_publish_orientations else None
        return points, yaws

    def _ad_window_vehicle_length(self, obstacle_length_m):
        if self.ad_use_fixed_vehicle_length:
            return float(self.ad_vehicle_length_m)
        return max(float(self.ad_vehicle_length_m), float(obstacle_length_m))

    def _compute_ad_fixed_window_metrics(
        self,
        reference_sample,
        *,
        obstacle_s,
        obstacle_length_m,
        manual_mode=False,
    ):
        if reference_sample is None or not self.global_s:
            return None, "reference_missing"

        ego_s = float(reference_sample["s"])
        current_idx = int(reference_sample["idx"])
        center_dist_m = float(obstacle_s) - float(ego_s)
        if center_dist_m <= self.maneuver_min_obstacle_forward_m:
            return None, "obstacle_not_forward"
        if (
            not manual_mode
            and center_dist_m
            > float(self.ad_min_consider_center_dist_m) + self.maneuver_curvature_epsilon
        ):
            return None, "ad_trigger_wait_center_distance"

        vehicle_length_m = self._ad_window_vehicle_length(obstacle_length_m)
        start_dist_m = max(
            center_dist_m - vehicle_length_m,
            float(self.ad_min_front_back_clear_m),
        ) - float(self.ad_min_front_back_clear_m)
        start_dist_m = max(0.0, float(start_dist_m))

        relative_speed_mps = max(
            float(self.ad_rel_speed_floor_mps),
            float(self.ad_nominal_ego_speed_mps)
            - float(self.ad_assumed_obstacle_speed_mps),
        )
        static_distance_m = (
            2.0 * float(vehicle_length_m)
            + 2.0 * float(self.ad_min_front_back_clear_m)
        )
        total_distance_m = (
            static_distance_m
            * float(self.ad_nominal_ego_speed_mps)
            / max(relative_speed_mps, self.maneuver_curvature_epsilon)
        )
        total_distance_m = max(
            float(total_distance_m),
            2.0 * float(self.ad_ramp_m) + self.maneuver_curvature_epsilon,
        )

        start_s = float(ego_s) + float(start_dist_m)
        entry_end_s = float(start_s) + float(self.ad_ramp_m)
        return_start_s = max(
            float(entry_end_s),
            float(start_s) + float(total_distance_m) - float(self.ad_ramp_m),
        )
        end_s = max(
            float(return_start_s) + float(self.ad_ramp_m),
            float(start_s) + float(total_distance_m),
        )
        tail_end_s = max(
            float(end_s) + float(self.ad_publish_tail_m),
            float(ego_s) + float(self.maneuver_min_publish_horizon_m),
        )
        tail_end_s = min(float(self.global_s[-1]), float(tail_end_s))

        start_idx = self._index_from_s(start_s)
        end_idx = self._index_from_s(end_s)
        tail_end_idx = self._index_from_s(tail_end_s)
        min_tail_end_idx = min(
            len(self.global_points) - 1,
            current_idx + max(1, self.maneuver_min_publish_points - 1),
        )
        if tail_end_idx is None:
            tail_end_idx = int(min_tail_end_idx)
        else:
            tail_end_idx = max(int(tail_end_idx), int(min_tail_end_idx))

        if (
            start_idx is None
            or end_idx is None
            or tail_end_idx is None
            or int(end_idx) <= int(current_idx)
        ):
            return None, "path_too_short"

        return {
            "ego_s": float(ego_s),
            "center_dist_m": float(center_dist_m),
            "vehicle_length_m": float(vehicle_length_m),
            "start_dist_m": float(start_dist_m),
            "static_distance_m": float(static_distance_m),
            "relative_speed_mps": float(relative_speed_mps),
            "total_distance_m": float(total_distance_m),
            "start_s": float(start_s),
            "entry_end_s": float(entry_end_s),
            "return_start_s": float(return_start_s),
            "end_s": float(end_s),
            "tail_end_s": float(tail_end_s),
            "start_idx": int(start_idx),
            "end_idx": int(end_idx),
            "tail_end_idx": int(tail_end_idx),
        }, None

    def _estimate_maneuver_target_offset(self, start_idx):
        if (
            not self.global_node_ids
            or start_idx is None
            or start_idx < 0
            or start_idx >= len(self.global_node_ids)
        ):
            return 0.0

        current_node_id = int(self.global_node_ids[start_idx])
        lane_section = self.section_index.get(current_node_id)
        if not lane_section:
            return 0.0

        src_min, src_max, dst_min, dst_max, forward = lane_section
        end_idx = start_idx
        for i in range(start_idx, len(self.global_node_ids)):
            nid = int(self.global_node_ids[i])
            if src_min <= nid <= src_max:
                end_idx = i
            else:
                break

        node_seq = []
        prev = None
        for i in range(start_idx, end_idx + 1):
            nid = int(self.global_node_ids[i])
            if nid < src_min or nid > src_max:
                continue
            if nid != prev:
                node_seq.append(nid)
                prev = nid

        adj_seq, _ = self._build_adjacent_sequence(
            node_seq, src_min, src_max, dst_min, dst_max, forward
        )
        coords = []
        for nid in adj_seq:
            if nid in self.node_pos:
                coords.append((nid, self.node_pos[nid][0], self.node_pos[nid][1]))
        if len(coords) < 2:
            return 0.0

        adj_points = self._get_adj_points(adj_seq, coords)
        if not adj_points:
            return 0.0

        gx, gy = self.global_points[start_idx]
        start_adj_idx = nearest_index(adj_points, gx, gy, None, None)
        if start_adj_idx is None:
            return 0.0
        return float(
            self._estimate_lane_change_offset(start_idx, adj_points, start_adj_idx)
        )

    def _build_fixed_maneuver_candidate(
        self,
        *,
        reference_sample,
        obstacle_s,
        obstacle_length_m,
        locked_track_id,
        target_offset_m,
        target_offset_profile,
        estimated_target_offset_m,
        hard_min_offset_m,
        available_preview_m,
        required_preview_m,
        k_allowed,
        entry_ramp_m,
        return_ramp_m,
        rebuild_iter,
    ):
        current_idx = int(reference_sample["idx"])
        ego_s = float(reference_sample["s"])

        entry_start_s = max(
            ego_s,
            float(obstacle_s)
            - (
                0.5 * float(obstacle_length_m)
                + float(self.maneuver_rear_clear_m)
                + float(entry_ramp_m)
            ),
        )
        plateau_start_s = float(entry_start_s) + float(entry_ramp_m)
        return_start_s = max(
            plateau_start_s,
            float(obstacle_s)
            + 0.5 * float(obstacle_length_m)
            + float(self.maneuver_front_clear_m),
        )
        end_s = float(return_start_s) + float(return_ramp_m)
        tail_end_s = max(
            float(end_s) + float(self.maneuver_publish_horizon_m),
            float(ego_s) + float(self.maneuver_min_publish_horizon_m),
        )
        tail_end_s = min(float(self.global_s[-1]), float(tail_end_s))

        return_start_idx = self._index_from_s(return_start_s)
        end_idx = self._index_from_s(end_s)
        tail_end_idx = self._index_from_s(tail_end_s)
        min_tail_end_idx = min(
            len(self.global_points) - 1,
            current_idx + max(1, self.maneuver_min_publish_points - 1),
        )
        if tail_end_idx is not None:
            tail_end_idx = max(int(tail_end_idx), int(min_tail_end_idx))
        else:
            tail_end_idx = int(min_tail_end_idx)

        if (
            return_start_idx is None
            or end_idx is None
            or tail_end_idx is None
            or end_idx <= current_idx
        ):
            return None, "path_too_short"

        reference_segment = self._build_maneuver_reference_segment(
            current_idx, tail_end_idx
        )
        if reference_segment is None:
            return None, "reference_failed"

        points, yaws = self._sample_frenet_maneuver_points(
            reference_segment,
            sample_start_s=ego_s,
            sample_end_s=tail_end_s,
            offset_evaluator=self._evaluate_smoothstep_offset,
            offset_kwargs={
                "entry_start_s": float(entry_start_s),
                "plateau_start_s": float(plateau_start_s),
                "return_start_s": float(return_start_s),
                "end_s": float(end_s),
                "target_offset_m": float(target_offset_m),
            },
        )
        if not points:
            return None, "sampling_failed"

        path_msg = self._make_path_msg_from_points(points, yaws=yaws)
        if path_msg is None:
            return None, "path_msg_failed"

        curvature_stats = self._path_curvature_stats(points)
        path_s = self._build_global_s(points)
        candidate = {
            "path_msg": path_msg,
            "points": list(points),
            "path_s": path_s,
            "yaws": list(yaws) if yaws else [],
            "reference_points": list(reference_segment["points"]),
            "reference_global_s": list(reference_segment["global_s"]),
            "reference_start_s": float(reference_segment["start_s"]),
            "reference_end_s": float(reference_segment["end_s"]),
            "start_idx": current_idx,
            "entry_start_s": float(entry_start_s),
            "plateau_start_s": float(plateau_start_s),
            "return_start_idx": int(return_start_idx),
            "return_start_s": float(return_start_s),
            "end_idx": int(end_idx),
            "end_s": float(end_s),
            "tail_end_idx": int(tail_end_idx),
            "tail_end_s": float(tail_end_s),
            "locked_track_id": int(locked_track_id),
            "locked_s_obs": float(obstacle_s),
            "target_offset_m": float(target_offset_m),
            "target_offset_profile": str(target_offset_profile),
            "estimated_target_offset_m": float(estimated_target_offset_m),
            "target_offset_hard_min_m": float(hard_min_offset_m),
            "reference_source": str(reference_sample["source"]),
            "entry_ramp_used_m": float(entry_ramp_m),
            "return_ramp_used_m": float(return_ramp_m),
            "required_preview_m": float(required_preview_m),
            "available_preview_m": float(available_preview_m),
            "k_allowed": float(k_allowed),
            "k_path_max": float(curvature_stats["max_curvature"]),
            "k_path_mean": float(curvature_stats["mean_curvature"]),
            "k_path_idx_max": int(curvature_stats["idx_max"]),
            "rebuild_iter": int(rebuild_iter),
            "maneuver_profile_mode": str(self.maneuver_profile_mode),
        }
        return candidate, None

    def _build_ad_fixed_window_candidate(
        self,
        *,
        reference_sample,
        obstacle_s,
        obstacle_length_m,
        locked_track_id,
        target_offset_m,
        target_offset_profile,
        estimated_target_offset_m,
        hard_min_offset_m,
        k_allowed,
        manual_mode,
    ):
        current_idx = int(reference_sample["idx"])
        metrics, metric_error = self._compute_ad_fixed_window_metrics(
            reference_sample,
            obstacle_s=obstacle_s,
            obstacle_length_m=obstacle_length_m,
            manual_mode=manual_mode,
        )
        if metrics is None:
            return None, metric_error or "ad_metrics_failed"

        reference_segment = self._build_maneuver_reference_segment(
            current_idx, metrics["tail_end_idx"]
        )
        if reference_segment is None:
            return None, "reference_failed"

        points, yaws = self._sample_frenet_maneuver_points(
            reference_segment,
            sample_start_s=float(metrics["ego_s"]),
            sample_end_s=float(metrics["tail_end_s"]),
            offset_evaluator=self._evaluate_ad_fixed_window_offset,
            offset_kwargs={
                "start_s": float(metrics["start_s"]),
                "entry_end_s": float(metrics["entry_end_s"]),
                "return_start_s": float(metrics["return_start_s"]),
                "end_s": float(metrics["end_s"]),
                "target_offset_m": float(target_offset_m),
            },
        )
        if not points:
            return None, "sampling_failed"

        path_msg = self._make_path_msg_from_points(points, yaws=yaws)
        if path_msg is None:
            return None, "path_msg_failed"

        curvature_stats = self._path_curvature_stats(points)
        path_s = self._build_global_s(points)
        candidate = {
            "path_msg": path_msg,
            "points": list(points),
            "path_s": path_s,
            "yaws": list(yaws) if yaws else [],
            "reference_points": list(reference_segment["points"]),
            "reference_global_s": list(reference_segment["global_s"]),
            "reference_start_s": float(reference_segment["start_s"]),
            "reference_end_s": float(reference_segment["end_s"]),
            "start_idx": int(metrics["start_idx"]),
            "entry_start_s": float(metrics["start_s"]),
            "plateau_start_s": float(metrics["entry_end_s"]),
            "return_start_idx": int(self._index_from_s(metrics["return_start_s"])),
            "return_start_s": float(metrics["return_start_s"]),
            "end_idx": int(metrics["end_idx"]),
            "end_s": float(metrics["end_s"]),
            "tail_end_idx": int(metrics["tail_end_idx"]),
            "tail_end_s": float(metrics["tail_end_s"]),
            "locked_track_id": int(locked_track_id),
            "locked_s_obs": float(obstacle_s),
            "target_offset_m": float(target_offset_m),
            "target_offset_profile": str(target_offset_profile),
            "estimated_target_offset_m": float(estimated_target_offset_m),
            "target_offset_hard_min_m": float(hard_min_offset_m),
            "reference_source": str(reference_sample["source"]),
            "entry_ramp_used_m": float(self.ad_ramp_m),
            "return_ramp_used_m": float(self.ad_ramp_m),
            "required_preview_m": float(self.ad_min_consider_center_dist_m),
            "available_preview_m": float(metrics["center_dist_m"]),
            "k_allowed": float(k_allowed),
            "k_path_max": float(curvature_stats["max_curvature"]),
            "k_path_mean": float(curvature_stats["mean_curvature"]),
            "k_path_idx_max": int(curvature_stats["idx_max"]),
            "rebuild_iter": 0,
            "maneuver_profile_mode": str(self.maneuver_profile_mode),
            "center_dist_m": float(metrics["center_dist_m"]),
            "ad_start_dist_m": float(metrics["start_dist_m"]),
            "ad_total_distance_m": float(metrics["total_distance_m"]),
            "ad_static_distance_m": float(metrics["static_distance_m"]),
            "ad_relative_speed_mps": float(metrics["relative_speed_mps"]),
            "ad_vehicle_length_m": float(metrics["vehicle_length_m"]),
            "curvature_warning": bool(
                self.maneuver_curvature_check_enabled
                and curvature_stats["max_curvature"]
                > k_allowed + self.maneuver_curvature_epsilon
            ),
        }
        return candidate, None

    def _build_fixed_lane_change_maneuver(self):
        self._last_maneuver_failure = None
        if not self.global_points or not self.global_s:
            return self._set_maneuver_failure(
                "global_reference_missing",
                note="global_reference_missing",
                stop_required=False,
            )

        reference_sample = self._current_reference_sample()
        if reference_sample is None:
            return self._set_maneuver_failure(
                "reference_sample_missing",
                note="reference_sample_missing",
                stop_required=False,
            )
        current_idx = int(reference_sample["idx"])
        if current_idx >= len(self.global_points) - 2:
            return self._set_maneuver_failure(
                "reference_near_end",
                note="reference_near_end",
                stop_required=False,
            )

        ego_s = float(reference_sample["s"])
        obstacle_length_m = self._locked_obstacle_length_m()
        now_ns = self.get_clock().now().nanoseconds
        manual_mode = False

        if self._has_valid_locked_obstacle():
            obstacle_s = float(self.latest_locked_obstacle.s_obs)
            locked_track_id = int(self.latest_locked_obstacle.track_id)
            rel_s = obstacle_s - ego_s
            if rel_s <= self.maneuver_min_obstacle_forward_m:
                return self._set_maneuver_failure(
                    "obstacle_not_forward",
                    note="obstacle_not_forward",
                    stop_required=False,
                    debug_text=(
                        "Fixed maneuver skipped: obstacle not sufficiently forward "
                        f"(rel_s={rel_s:.2f})"
                    ),
                    debug_key="fixed_maneuver_skip_obstacle_behind",
                    available_preview_m=float(rel_s),
                )
            if (
                self.ignore_same_track_after_return
                and locked_track_id >= 0
                and locked_track_id == self._last_completed_maneuver_track_id
            ):
                if now_ns < self._post_return_rebuild_block_until_ns:
                    return self._set_maneuver_failure(
                        "post_return_block",
                        note="post_return_block",
                        stop_required=False,
                        debug_text=(
                            "Fixed maneuver skipped: post-return block active "
                            f"(track_id={locked_track_id})"
                        ),
                        debug_key="fixed_maneuver_skip_post_return_block",
                    )
                if (
                    self._last_completed_maneuver_end_s >= 0.0
                    and ego_s
                    <= self._last_completed_maneuver_end_s
                    + self.maneuver_rearm_after_s_margin_m
                ):
                    return self._set_maneuver_failure(
                        "same_track_rearm_block",
                        note="same_track_rearm_block",
                        stop_required=False,
                        debug_text=(
                            "Fixed maneuver skipped: same-track rearm margin not met "
                            f"(track_id={locked_track_id})"
                        ),
                        debug_key="fixed_maneuver_skip_same_track",
                    )
        elif self.manual_lane_change_trigger:
            manual_mode = True
            manual_entry_preview_m = (
                float(self.ad_ramp_m)
                if self.maneuver_profile_mode == "ad_fixed_window"
                else float(self.maneuver_entry_ramp_m)
            )
            obstacle_s = (
                ego_s
                + manual_entry_preview_m
                + 0.5 * obstacle_length_m
                + float(self.maneuver_rear_clear_m)
            )
            locked_track_id = -1
        else:
            return self._set_maneuver_failure(
                "no_locked_obstacle",
                note="maneuver_blocked_no_locked_obstacle",
                stop_required=False,
            )

        estimated_target_offset_m = self._estimate_maneuver_target_offset(current_idx)
        target_candidates = self._select_maneuver_target_offsets(estimated_target_offset_m)
        k_allowed = self._allowed_maneuver_curvature()
        available_preview_m = math.inf if manual_mode else float(obstacle_s) - float(ego_s)

        if self.maneuver_profile_mode == "ad_fixed_window":
            center_dist_m = float(obstacle_s) - float(ego_s)
            if (
                not manual_mode
                and center_dist_m
                > float(self.ad_min_consider_center_dist_m) + self.maneuver_curvature_epsilon
            ):
                return self._set_maneuver_failure(
                    "ad_trigger_wait_center_distance",
                    note="ad_trigger_wait_center_distance",
                    stop_required=False,
                    debug_text=(
                        "AD fixed-window waiting: "
                        f"center_dist={center_dist_m:.2f} "
                        f"trigger={self.ad_min_consider_center_dist_m:.2f}"
                    ),
                    debug_key="ad_fixed_window_wait_center_distance",
                    available_preview_m=float(center_dist_m),
                    required_preview_m=float(self.ad_min_consider_center_dist_m),
                )

            built_warning = None
            build_failure = None
            for candidate in target_candidates:
                target_offset_m = float(candidate["target_offset_m"])
                target_profile = str(candidate["profile"])
                hard_min_m = float(candidate["hard_min_m"])
                built, build_error = self._build_ad_fixed_window_candidate(
                    reference_sample=reference_sample,
                    obstacle_s=obstacle_s,
                    obstacle_length_m=obstacle_length_m,
                    locked_track_id=locked_track_id,
                    target_offset_m=target_offset_m,
                    target_offset_profile=target_profile,
                    estimated_target_offset_m=estimated_target_offset_m,
                    hard_min_offset_m=hard_min_m,
                    k_allowed=k_allowed,
                    manual_mode=manual_mode,
                )
                if built is None:
                    if build_failure is None:
                        build_failure = {
                            "reason": str(build_error or "candidate_build_failed"),
                            "note": str(build_error or "candidate_build_failed"),
                            "stop_required": False,
                            "target_offset_m": float(target_offset_m),
                            "target_offset_profile": target_profile,
                            "target_offset_hard_min_m": hard_min_m,
                            "required_preview_m": float(self.ad_min_consider_center_dist_m),
                            "available_preview_m": float(center_dist_m),
                            "entry_ramp_required_m": float(self.ad_ramp_m),
                            "return_ramp_required_m": float(self.ad_ramp_m),
                            "k_allowed": float(k_allowed),
                        }
                    continue

                if (
                    not self.maneuver_curvature_check_enabled
                    or built["k_path_max"]
                    <= k_allowed + self.maneuver_curvature_epsilon
                ):
                    return built
                if built_warning is None:
                    built_warning = built

            if built_warning is not None:
                self._publish_debug(
                    (
                        "AD fixed-window curvature warning: "
                        f"k_path={built_warning.get('k_path_max', 0.0):.2f} "
                        f"k_allowed={k_allowed:.2f}"
                    ),
                    throttle_sec=0.5,
                    key="ad_fixed_window_curvature_warning",
                )
                return built_warning

            failure = build_failure
            if failure is None:
                return self._set_maneuver_failure(
                    "maneuver_candidate_missing",
                    note="maneuver_candidate_missing",
                    stop_required=False,
                )

            reason = failure.get("reason", "maneuver_rejected")
            target_offset_m = float(failure.get("target_offset_m", 0.0))
            target_profile = str(failure.get("target_offset_profile", "unknown"))
            required_preview_m = float(failure.get("required_preview_m", 0.0))
            available_preview_m = float(failure.get("available_preview_m", -1.0))
            entry_ramp_required_m = float(failure.get("entry_ramp_required_m", 0.0))
            debug_text = (
                "AD fixed-window rejected: "
                f"offset={target_offset_m:.2f} "
                f"profile={target_profile} "
                f"entry_ramp={entry_ramp_required_m:.2f} "
                f"trigger={required_preview_m:.2f} "
                f"center_dist={available_preview_m:.2f} "
                f"reason={reason}"
            )
            failure_extra = dict(failure)
            failure_extra.pop("reason", None)
            failure_extra.pop("note", None)
            failure_extra.pop("stop_required", None)
            return self._set_maneuver_failure(
                reason,
                note=str(failure.get("note", reason)),
                stop_required=bool(failure.get("stop_required", False)),
                debug_text=debug_text,
                debug_key=f"fixed_maneuver_{reason}",
                **failure_extra,
            )

        first_late_failure = None
        first_infeasible_failure = None
        for candidate in target_candidates:
            target_offset_m = float(candidate["target_offset_m"])
            target_profile = str(candidate["profile"])
            hard_min_m = float(candidate["hard_min_m"])

            entry_ramp_base = max(
                float(self.maneuver_entry_ramp_m),
                self._required_ramp_lower_bound(target_offset_m, k_allowed),
            )
            return_ramp_base = max(
                float(self.maneuver_return_ramp_m),
                self._required_ramp_lower_bound(target_offset_m, k_allowed),
            )
            required_preview_m = self._required_preview_m(entry_ramp_base, obstacle_length_m)

            if (
                not manual_mode
                and available_preview_m + self.maneuver_curvature_epsilon
                < required_preview_m
            ):
                failure = {
                    "reason": "late_detection",
                    "note": "maneuver_late_detection_continue_global",
                    "stop_required": False,
                    "target_offset_m": float(target_offset_m),
                    "target_offset_profile": target_profile,
                    "target_offset_hard_min_m": hard_min_m,
                    "required_preview_m": float(required_preview_m),
                    "available_preview_m": float(available_preview_m),
                    "entry_ramp_required_m": float(entry_ramp_base),
                    "return_ramp_required_m": float(return_ramp_base),
                }
                if first_late_failure is None:
                    first_late_failure = failure
                continue

            entry_ramp_m = float(entry_ramp_base)
            return_ramp_m = float(return_ramp_base)
            accepted_candidate = None
            last_infeasible = None
            for rebuild_iter in range(max(1, self.maneuver_curvature_rebuild_max_iter)):
                scale_entry = entry_ramp_m / max(float(self.maneuver_entry_ramp_m), 1e-6)
                scale_return = return_ramp_m / max(float(self.maneuver_return_ramp_m), 1e-6)
                if (
                    scale_entry > float(self.maneuver_ramp_scale_limit)
                    or scale_return > float(self.maneuver_ramp_scale_limit)
                ):
                    last_infeasible = {
                        "reason": "ramp_scale_limit",
                        "note": "maneuver_infeasible_curvature_continue_global",
                        "stop_required": False,
                        "target_offset_m": float(target_offset_m),
                        "target_offset_profile": target_profile,
                        "target_offset_hard_min_m": hard_min_m,
                        "required_preview_m": float(required_preview_m),
                        "available_preview_m": float(available_preview_m),
                        "entry_ramp_required_m": float(entry_ramp_m),
                        "return_ramp_required_m": float(return_ramp_m),
                    }
                    break

                built, build_error = self._build_fixed_maneuver_candidate(
                    reference_sample=reference_sample,
                    obstacle_s=obstacle_s,
                    obstacle_length_m=obstacle_length_m,
                    locked_track_id=locked_track_id,
                    target_offset_m=target_offset_m,
                    target_offset_profile=target_profile,
                    estimated_target_offset_m=estimated_target_offset_m,
                    hard_min_offset_m=hard_min_m,
                    available_preview_m=available_preview_m,
                    required_preview_m=required_preview_m,
                    k_allowed=k_allowed,
                    entry_ramp_m=entry_ramp_m,
                    return_ramp_m=return_ramp_m,
                    rebuild_iter=rebuild_iter,
                )
                if built is None:
                    last_infeasible = {
                        "reason": str(build_error or "candidate_build_failed"),
                        "note": str(build_error or "candidate_build_failed"),
                        "stop_required": False,
                        "target_offset_m": float(target_offset_m),
                        "target_offset_profile": target_profile,
                        "target_offset_hard_min_m": hard_min_m,
                        "required_preview_m": float(required_preview_m),
                        "available_preview_m": float(available_preview_m),
                        "entry_ramp_required_m": float(entry_ramp_m),
                        "return_ramp_required_m": float(return_ramp_m),
                    }
                    break

                if not self.maneuver_curvature_check_enabled:
                    accepted_candidate = built
                    break

                if built["k_path_max"] <= k_allowed + self.maneuver_curvature_epsilon:
                    accepted_candidate = built
                    break

                ratio = built["k_path_max"] / max(k_allowed, self.maneuver_curvature_epsilon)
                scale = max(1.01, math.sqrt(max(1.0, ratio)) * 1.05)
                entry_ramp_m *= scale
                return_ramp_m *= scale
                last_infeasible = {
                    "reason": "infeasible_curvature",
                    "note": "maneuver_infeasible_curvature_continue_global",
                    "stop_required": False,
                    "target_offset_m": float(target_offset_m),
                    "target_offset_profile": target_profile,
                    "target_offset_hard_min_m": hard_min_m,
                    "required_preview_m": float(required_preview_m),
                    "available_preview_m": float(available_preview_m),
                    "entry_ramp_required_m": float(entry_ramp_m),
                    "return_ramp_required_m": float(return_ramp_m),
                    "k_allowed": float(k_allowed),
                    "k_path_max": float(built["k_path_max"]),
                }

            if accepted_candidate is not None:
                return accepted_candidate
            if first_infeasible_failure is None and last_infeasible is not None:
                first_infeasible_failure = last_infeasible

        failure = first_late_failure or first_infeasible_failure
        if failure is None:
            return self._set_maneuver_failure(
                "maneuver_candidate_missing",
                note="maneuver_candidate_missing",
                stop_required=False,
            )

        reason = failure.get("reason", "maneuver_rejected")
        target_offset_m = float(failure.get("target_offset_m", 0.0))
        target_profile = str(failure.get("target_offset_profile", "unknown"))
        required_preview_m = float(failure.get("required_preview_m", 0.0))
        available_preview_m = float(failure.get("available_preview_m", -1.0))
        entry_ramp_required_m = float(failure.get("entry_ramp_required_m", 0.0))
        debug_text = (
            "Fixed maneuver rejected: "
            f"offset={target_offset_m:.2f} "
            f"profile={target_profile} "
            f"entry_ramp={entry_ramp_required_m:.2f} "
            f"preview_req={required_preview_m:.2f} "
            f"preview_avail={available_preview_m:.2f} "
            f"reason={reason}"
        )
        failure_extra = dict(failure)
        failure_extra.pop("reason", None)
        failure_extra.pop("note", None)
        failure_extra.pop("stop_required", None)
        return self._set_maneuver_failure(
            reason,
            note=str(failure.get("note", reason)),
            stop_required=bool(failure.get("stop_required", False)),
            debug_text=debug_text,
            debug_key=f"fixed_maneuver_{reason}",
            **failure_extra,
        )

    def _publish_planner_state(
        self,
        *,
        mode,
        selected_candidate,
        stop_required,
        note,
    ):
        if self.planner_state_pub is None:
            return
        active_source = str(self.active_path_source or "unknown")
        local_override_active = active_source in (
            "lane_change",
            "maneuver",
            "adjacent_hold",
            "return",
        )
        local_path_valid = bool(self.active_path_points) and local_override_active
        control_mode = "STOP" if bool(stop_required) else (
            "FOLLOW_LOCAL" if local_override_active else "FOLLOW_GLOBAL"
        )
        msg = PlannerState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.mode = str(mode)
        msg.control_mode = control_mode
        msg.active_path_source = active_source
        msg.selected_candidate = str(selected_candidate)
        msg.locked_obstacle_id = (
            int(self.active_maneuver_meta["locked_track_id"])
            if self.active_maneuver_meta is not None
            else (
                int(self.latest_locked_obstacle.track_id)
                if self._has_valid_locked_obstacle()
                else -1
            )
        )
        target_offset = 0.0
        if self.active_maneuver_meta is not None:
            target_offset = float(self.active_maneuver_meta.get("target_offset_m", 0.0))
        msg.target_d = float(target_offset)
        msg.avoid_side = (
            "left" if target_offset > 1e-3 else "right" if target_offset < -1e-3 else "none"
        )
        msg.reference_valid = bool(self.global_points)
        msg.global_path_valid = bool(self.global_points)
        msg.local_path_valid = bool(local_path_valid)
        msg.use_local_path = bool(local_override_active)
        msg.stop_required = bool(stop_required)
        ds = self._effective_locked_obstacle_ds()
        msg.best_score = float(ds) if ds is not None else -1.0
        msg.note = str(note)
        self.planner_state_pub.publish(msg)

    def _publish_global_reference(self, source="global"):
        if self._publish_held_local_path_if_active():
            return True
        if self.global_path_msg is None:
            return False
        if self.publish_global_on_local_path:
            return self._publish_path(self.global_path_msg, source=source)
        return self._publish_local_path_clear(source=source)

    def _publish_local_path_clear(self, source="global"):
        msg = Path()
        if self.global_path_msg is not None:
            msg.header.frame_id = self.global_path_msg.header.frame_id
        else:
            msg.header.frame_id = self.active_path_frame_id or "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        self.local_path_pub.publish(msg)
        self._set_active_path_points(msg, source)
        self._publish_path_status(source)
        return True

    def _publish_path(self, path_msg, source=None):
        now = self.get_clock().now().to_msg()
        if isinstance(path_msg, Path):
            path_msg.header.stamp = now
            self.local_path_pub.publish(path_msg)
            self._update_local_path_hold_cache(path_msg, source)
            self._set_active_path_points(path_msg, source)
            self._publish_path_status(source)
        else:
            msg = Path()
            msg.header.frame_id = path_msg.header.frame_id
            msg.header.stamp = now
            msg.poses = path_msg.poses
            self.local_path_pub.publish(msg)
            self._update_local_path_hold_cache(msg, source)
            self._set_active_path_points(msg, source)
            self._publish_path_status(source)

    def _publish_held_local_path_if_active(self):
        if self.local_path_hold_sec <= 0.0 or self._held_local_path_msg is None:
            return False
        now_ns = self.get_clock().now().nanoseconds
        if now_ns >= self._held_local_path_until_ns:
            self._held_local_path_msg = None
            self._held_local_path_until_ns = 0
            return False
        self._publish_path(copy.deepcopy(self._held_local_path_msg), source="local_hold")
        return True

    def _update_local_path_hold_cache(self, path_msg, source):
        if self.local_path_hold_sec <= 0.0:
            return
        if source in (None, "global", "parking_passthrough", "local_hold"):
            return

        pts = [(p.pose.position.x, p.pose.position.y) for p in path_msg.poses]
        if len(pts) < 2:
            return

        now_ns = self.get_clock().now().nanoseconds
        if self._held_local_path_msg is not None and now_ns < self._held_local_path_until_ns:
            return

        self._held_local_path_msg = copy.deepcopy(path_msg)
        self._held_local_path_until_ns = now_ns + int(self.local_path_hold_sec * 1e9)

    def _set_active_path_points(self, path_msg, source):
        if not path_msg:
            self.active_path_points = None
            self.active_path_frame_id = self.global_path_msg.header.frame_id if self.global_path_msg else "map"
            self.active_path_source = source
            self._nearest_idx_active = None
            return
        pts = [(p.pose.position.x, p.pose.position.y) for p in path_msg.poses]
        self.active_path_points = pts if len(pts) >= 2 else None
        self.active_path_frame_id = path_msg.header.frame_id
        self.active_path_source = source
        self._nearest_idx_active = None

    def _publish_debug(self, text, throttle_sec=None, key=None):
        if not self.debug_pub or self.debug_pub.get_subscription_count() == 0:
            return
        if throttle_sec is not None:
            now_ns = self.get_clock().now().nanoseconds
            throttle_ns = int(throttle_sec * 1e9)
            k = key or text
            last_ns = self._debug_last_ns.get(k, 0)
            if now_ns - last_ns < throttle_ns:
                return
            self._debug_last_ns[k] = now_ns
        msg = String()
        msg.data = text
        self.debug_pub.publish(msg)

    def _publish_stop_path(self, source="stop"):
        if not self.pose or not self.global_path_msg:
            return False
        self._invalidate_return_cache()
        msg = Path()
        msg.header.frame_id = self.global_path_msg.header.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        pose = PoseStamped()
        pose.header.frame_id = msg.header.frame_id
        pose.pose.position.x = float(self.pose.position.x)
        pose.pose.position.y = float(self.pose.position.y)
        pose.pose.orientation.w = 1.0
        msg.poses.append(pose)
        self.local_path_pub.publish(msg)
        self._set_active_path_points(msg, source)
        self._publish_path_status(source)
        return True

    def _publish_path_status(self, source):
        status = String()
        status.data = source or "unknown"
        if self.local_path_source_pub.get_subscription_count() > 0:
            self.local_path_source_pub.publish(status)

        active = Bool()
        active.data = source in ("lane_change", "maneuver", "adjacent_hold", "return")
        if self.lane_change_path_active_pub.get_subscription_count() > 0:
            self.lane_change_path_active_pub.publish(active)

        if self._last_path_source != status.data:
            self._last_path_source = status.data
            self.get_logger().info(
                f"local_path source -> {status.data}",
                throttle_duration_sec=0.5,
            )
            self._publish_debug(
                f"local_path source -> {status.data}",
                throttle_sec=0.5,
                key="local_path_source_state",
            )

    def _build_lane_change_path(self, include_return=False):
        if not self.path_state:
            self.get_logger().warn(
                "Lane change path blocked: path_state missing",
                throttle_duration_sec=2.0,
            )
            self._publish_debug(
                "Lane change path blocked: path_state missing",
                throttle_sec=2.0,
                key="lc_path_block_path_state",
            )
            return None, None
        if not self.pose:
            self.get_logger().warn(
                "Lane change path blocked: pose missing",
                throttle_duration_sec=2.0,
            )
            self._publish_debug(
                "Lane change path blocked: pose missing",
                throttle_sec=2.0,
                key="lc_path_block_pose",
            )
            return None, None
        if not self.global_node_ids:
            self.get_logger().warn(
                "Lane change path blocked: track_path_node_ids missing",
                throttle_duration_sec=2.0,
            )
            self._publish_debug(
                "Lane change path blocked: track_path_node_ids missing",
                throttle_sec=2.0,
                key="lc_path_block_node_ids",
            )
            return None, None

        start_idx = int(self.path_state.path_index)
        if start_idx < 0 or start_idx >= len(self.global_points):
            self.get_logger().warn(
                f"Lane change path blocked: path_index out of range ({start_idx})",
                throttle_duration_sec=2.0,
            )
            self._publish_debug(
                f"Lane change path blocked: path_index out of range ({start_idx})",
                throttle_sec=2.0,
                key="lc_path_block_path_index",
            )
            return None, None

        current_node_id = int(self.global_node_ids[start_idx])
        lane_section = self.section_index.get(current_node_id)

        if not lane_section:
            self.get_logger().warn(
                f"Lane change path blocked: node {current_node_id} not in lane_change_sections",
                throttle_duration_sec=2.0,
            )
            self._publish_debug(
                f"Lane change path blocked: node {current_node_id} not in lane_change_sections",
                throttle_sec=2.0,
                key="lc_path_block_node_section",
            )
            return None, None

        src_min, src_max, dst_min, dst_max, forward = lane_section

        end_idx = start_idx
        for i in range(start_idx, len(self.global_node_ids)):
            nid = int(self.global_node_ids[i])
            if src_min <= nid <= src_max:
                end_idx = i
            else:
                break

        node_seq_key = (start_idx, end_idx, self.global_node_ids_version)
        node_seq = self._node_seq_cache.get(node_seq_key)
        if node_seq is None:
            node_seq = []
            prev = None
            for i in range(start_idx, end_idx + 1):
                nid = int(self.global_node_ids[i])
                if nid < src_min or nid > src_max:
                    continue
                if nid != prev:
                    node_seq.append(nid)
                    prev = nid
            self._node_seq_cache[node_seq_key] = node_seq

        adj_seq, adj_map = self._build_adjacent_sequence(
            node_seq, src_min, src_max, dst_min, dst_max, forward
        )
        if adj_map:
            sample = adj_map[:3] + adj_map[-3:] if len(adj_map) > 6 else adj_map
            sample_str = ", ".join(
                [f"{s}->{d}({m})" for s, d, _, m in sample if d is not None]
            )
            mapped = sum(1 for _, d, _, _ in adj_map if d is not None)
            self._publish_debug(
                f"adjacent_map: {sample_str} (mapped={mapped}/{len(adj_map)})",
                throttle_sec=2.0,
                key="adjacent_map",
            )
        if adj_seq:
            nodes_msg = Int32MultiArray()
            nodes_msg.data = list(adj_seq)
            self.lane_change_nodes_pub.publish(nodes_msg)

            max_n = max(1, self.lane_change_nodes_debug_max)
            if len(adj_seq) > max_n * 2:
                sample_nodes = adj_seq[:max_n] + adj_seq[-max_n:]
            else:
                sample_nodes = adj_seq
            sample_str = ", ".join([str(n) for n in sample_nodes])
            self._publish_debug(
                f"lane_change_nodes: {sample_str} (count={len(adj_seq)})",
                throttle_sec=2.0,
                key="lane_change_nodes",
            )

        coords = []
        for nid in adj_seq:
            if nid in self.node_pos:
                coords.append((nid, self.node_pos[nid][0], self.node_pos[nid][1]))

        if len(coords) < 2:
            return None, None

        adj_points = self._get_adj_points(adj_seq, coords)
        if not adj_points:
            return None, None

        pose_x, pose_y = float(self.pose.position.x), float(self.pose.position.y)

        start_adj_idx = self._nearest_index_cached(adj_points, pose_x, pose_y, "lane_change")
        if start_adj_idx is None:
            return None, None

        target_offset_m = float(self.lane_change_target_offset_m)
        if (
            abs(target_offset_m) < 1e-4
            or (not self.lane_change_active and not self.lane_change_hold_active)
        ):
            target_offset_m = self._estimate_lane_change_offset(
                start_idx,
                adj_points,
                start_adj_idx,
            )
            if abs(target_offset_m) < 1e-4:
                target_offset_m = max(0.1, float(self.lane_width_m))
            self.lane_change_target_offset_m = float(target_offset_m)

        current_offset_m = self._estimate_current_offset(start_idx)
        ramp_distance_m = max(
            float(self.lane_change_lookahead_m),
            float(self.lane_change_ramp_min_forward_m),
        )
        local_points = self._build_offset_path(
            current_offset_m,
            self.lane_change_target_offset_m,
            ramp_distance_m,
        )
        if not local_points:
            return None, None

        path_msg = Path()
        path_msg.header.frame_id = self.global_path_msg.header.frame_id
        for x, y in local_points:
            pose = PoseStamped()
            pose.header.frame_id = path_msg.header.frame_id
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)

        self.get_logger().info(
            (
                f"Lane change offset path built: {len(path_msg.poses)} poses "
                f"(node {current_node_id}, offset={self.lane_change_target_offset_m:.2f}m)"
            ),
            throttle_duration_sec=2.0,
        )
        self._publish_debug(
            (
                f"Lane change offset path built: {len(path_msg.poses)} poses "
                f"(node {current_node_id}, offset={self.lane_change_target_offset_m:.2f}m)"
            ),
            throttle_sec=2.0,
            key="lc_path_built",
        )
        return path_msg, end_idx

    def _get_lane_change_path(self, force=False):
        if (
            not force
            and self.lane_change_path
            and not self._lane_change_path_needs_refresh()
        ):
            return self.lane_change_path

        lane_path, _ = self._build_lane_change_path()
        if lane_path:
            self.lane_change_path = lane_path
            self._lane_change_cache_state = self._lane_change_cache_snapshot()
        return self.lane_change_path

    def _build_hold_path(self):
        ref_idx = self._current_reference_index()
        if ref_idx is None:
            return None
        current_offset_m = self._estimate_current_offset(ref_idx)
        hold_points = self._build_offset_path(
            current_offset_m,
            float(self.lane_change_target_offset_m),
            max(0.2, 0.5 * float(self.lane_change_ramp_min_forward_m)),
        )
        if not hold_points:
            return None

        path_msg = Path()
        path_msg.header.frame_id = self.global_path_msg.header.frame_id
        for x, y in hold_points:
            pose = PoseStamped()
            pose.header.frame_id = path_msg.header.frame_id
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)
        return path_msg

    def _get_adj_points(self, adj_seq, coords):
        key = (tuple(adj_seq), self.lane_change_resolution, self.lane_change_use_spline)
        cached = self._adj_points_cache.get(key)
        if cached is not None:
            return cached

        base_points = [(c[1], c[2]) for c in coords]
        if self.lane_change_use_spline:
            adj_points = resample_catmull_rom(
                base_points, self.lane_change_resolution
            )
        else:
            adj_points = build_dense_path(coords, self.lane_change_resolution)
        if adj_points:
            self._adj_points_cache[key] = adj_points
            self._nearest_idx_lane_change = None
        return adj_points

    def _pose_yaw(self):
        if not self.pose:
            return None
        q = self.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _append_anchor(self, anchors, point):
        if not anchors:
            anchors.append(point)
            return
        if math.hypot(
            float(point[0]) - float(anchors[-1][0]),
            float(point[1]) - float(anchors[-1][1]),
        ) > 1e-4:
            anchors.append(point)

    def _build_transition_path(self, target_points, target_idx, linear_steps):
        if not self.pose or not target_points:
            return None

        pose_x = float(self.pose.position.x)
        pose_y = float(self.pose.position.y)
        target_idx = max(0, min(int(target_idx), len(target_points) - 1))

        if not self.use_ramp_transition:
            transition = interpolate_points(
                (pose_x, pose_y),
                target_points[target_idx],
                max(1, int(linear_steps)),
            )
            return transition + target_points[target_idx + 1 :]

        anchors = []
        self._append_anchor(anchors, (pose_x, pose_y))

        yaw = self._pose_yaw()
        if yaw is not None and self.transition_anchor_forward_m > 1e-4:
            forward_anchor = (
                pose_x + self.transition_anchor_forward_m * math.cos(yaw),
                pose_y + self.transition_anchor_forward_m * math.sin(yaw),
            )
            self._append_anchor(anchors, forward_anchor)

        self._append_anchor(anchors, target_points[target_idx])

        last_anchor_idx = target_idx
        for step in range(1, self.transition_follow_points + 1):
            follow_idx = min(
                target_idx + step * self.transition_anchor_stride,
                len(target_points) - 1,
            )
            self._append_anchor(anchors, target_points[follow_idx])
            last_anchor_idx = follow_idx
            if follow_idx >= len(target_points) - 1:
                break

        if len(anchors) < 3:
            transition = interpolate_points(
                (pose_x, pose_y),
                target_points[target_idx],
                max(1, int(linear_steps)),
            )
            return transition + target_points[target_idx + 1 :]

        ramp_points = resample_catmull_rom(
            anchors,
            max(1e-4, float(self.lane_change_resolution)),
        )
        if not ramp_points:
            transition = interpolate_points(
                (pose_x, pose_y),
                target_points[target_idx],
                max(1, int(linear_steps)),
            )
            return transition + target_points[target_idx + 1 :]

        return ramp_points + target_points[last_anchor_idx + 1 :]

    def _build_return_path(self):
        if not self.pose or not self.global_points:
            return None
        ref_idx = self._current_reference_index()
        if ref_idx is None:
            return None

        current_offset_m = self._estimate_current_offset(ref_idx)
        if abs(current_offset_m) < 1e-3:
            current_offset_m = float(self.lane_change_target_offset_m)
        ramp_distance_m = max(
            float(self.lane_change_ramp_min_forward_m),
            float(self.return_lookahead_pts) * max(0.01, float(self.lane_change_resolution)),
        )
        local_points = self._build_offset_path(
            current_offset_m,
            0.0,
            ramp_distance_m,
        )
        if not local_points:
            return None

        path_msg = Path()
        path_msg.header.frame_id = self.global_path_msg.header.frame_id
        for x, y in local_points:
            pose = PoseStamped()
            pose.header.frame_id = path_msg.header.frame_id
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)

        return path_msg

    def _get_return_path(self, force=False):
        if (
            not force
            and self.return_path
            and not self._return_path_needs_refresh()
        ):
            return self.return_path

        return_path = self._build_return_path()
        if return_path:
            self.return_path = return_path
            self._return_cache_state = self._return_cache_snapshot()
        return self.return_path

    def _build_adjacent_sequence(self, node_seq, src_min, src_max, dst_min, dst_max, forward):
        adj_seq = []
        adj_map = []
        prev_neighbor = None
        prev_weight = 0.3
        dst_nodes = self.dst_nodes_cache.get(
            (src_min, src_max, dst_min, dst_max, forward), []
        )

        for nid in node_seq:
            candidates = []
            method = "adjacent"
            if nid in self.adj_all:
                candidates = [
                    n for n in self.adj_all[nid] if dst_min <= n <= dst_max
                ]
            if not candidates:
                candidates = dst_nodes
                method = "nearest"
            if not candidates:
                adj_map.append((nid, None, 0, "none"))
                continue

            if nid in self.node_pos:
                cx, cy = self.node_pos[nid]
            else:
                cx, cy = None, None

            best = None
            best_score = None
            for cand in candidates:
                score = 0.0
                if cx is not None and cand in self.node_pos:
                    dx = self.node_pos[cand][0] - cx
                    dy = self.node_pos[cand][1] - cy
                    score += math.hypot(dx, dy)
                else:
                    score += 1e3
                if prev_neighbor is not None and cand in self.node_pos and prev_neighbor in self.node_pos:
                    dxp = self.node_pos[cand][0] - self.node_pos[prev_neighbor][0]
                    dyp = self.node_pos[cand][1] - self.node_pos[prev_neighbor][1]
                    score += prev_weight * math.hypot(dxp, dyp)
                if best_score is None or score < best_score:
                    best_score = score
                    best = cand

            if best is not None:
                if not adj_seq or adj_seq[-1] != best:
                    adj_seq.append(best)
                prev_neighbor = best
                adj_map.append((nid, best, len(candidates), method))

        return adj_seq, adj_map

    def _nearest_index_cached(self, points, x, y, key):
        if key == "global":
            last_idx = self._nearest_idx_global
        elif key == "lane_change":
            last_idx = self._nearest_idx_lane_change
        else:
            last_idx = self._nearest_idx_active
        idx = nearest_index(points, x, y, last_idx, self._nearest_window)
        if idx is None:
            return None
        if last_idx is not None and self._nearest_window is not None:
            spacing = None
            if 0 <= last_idx + 1 < len(points):
                dx = points[last_idx + 1][0] - points[last_idx][0]
                dy = points[last_idx + 1][1] - points[last_idx][1]
                spacing = math.hypot(dx, dy)
            elif last_idx > 0:
                dx = points[last_idx][0] - points[last_idx - 1][0]
                dy = points[last_idx][1] - points[last_idx - 1][1]
                spacing = math.hypot(dx, dy)
            if spacing is None or spacing < 1e-6:
                spacing = 0.05
            px, py = points[last_idx]
            dist = math.hypot(x - px, y - py)
            max_range = spacing * (self._nearest_window + 5)
            if dist > max_range:
                idx = nearest_index(points, x, y, None, None)
        if key == "global":
            self._nearest_idx_global = idx
        elif key == "lane_change":
            self._nearest_idx_lane_change = idx
        else:
            self._nearest_idx_active = idx
        return idx

    def _current_pose_xy(self):
        if not self.pose:
            return None
        return float(self.pose.position.x), float(self.pose.position.y)

    def _current_reference_s(self):
        reference = self._current_reference_sample()
        if reference is None:
            return None
        return float(reference["s"])

    def _current_reference_index(self):
        reference = self._current_reference_sample()
        if reference is None:
            return None
        return int(reference["idx"])

    def _point_tangent(self, points, idx):
        if len(points) < 2:
            return None
        if idx <= 0:
            dx = points[1][0] - points[0][0]
            dy = points[1][1] - points[0][1]
        elif idx >= len(points) - 1:
            dx = points[-1][0] - points[-2][0]
            dy = points[-1][1] - points[-2][1]
        else:
            dx = points[idx + 1][0] - points[idx - 1][0]
            dy = points[idx + 1][1] - points[idx - 1][1]
        norm = math.hypot(dx, dy)
        if norm < 1e-6:
            return None
        return dx / norm, dy / norm

    def _point_normal(self, points, idx):
        tangent = self._point_tangent(points, idx)
        if tangent is None:
            return None
        tx, ty = tangent
        return -ty, tx

    def _smoothstep(self, t):
        t = max(0.0, min(1.0, float(t)))
        # Quintic smootherstep: preserves [0,1] endpoints with smoother
        # velocity/acceleration transitions than cubic smoothstep.
        return t * t * t * (t * (t * 6.0 - 15.0) + 10.0)

    def _estimate_current_offset(self, ref_idx):
        if not self.pose or not self.global_points:
            return 0.0
        ref_idx = max(0, min(int(ref_idx), len(self.global_points) - 1))
        normal = self._point_normal(self.global_points, ref_idx)
        if normal is None:
            return 0.0
        gx, gy = self.global_points[ref_idx]
        dx = float(self.pose.position.x) - gx
        dy = float(self.pose.position.y) - gy
        return dx * normal[0] + dy * normal[1]

    def _estimate_lane_change_offset(self, start_idx, adj_points, start_adj_idx):
        if (
            not self.global_points
            or not adj_points
            or start_idx is None
            or start_adj_idx is None
        ):
            return 0.0

        sample_stride = max(
            1,
            int(
                max(
                    self.lane_change_resolution,
                    self.lane_change_ramp_min_forward_m / 4.0,
                )
                / max(1e-4, float(self.lane_change_resolution))
            ),
        )
        sample_count = max(3, int(self.transition_follow_points) + 1)
        last_adj_idx = int(start_adj_idx)
        offsets = []

        for sample_idx in range(sample_count):
            gi = min(
                int(start_idx) + sample_idx * sample_stride,
                len(self.global_points) - 1,
            )
            gx, gy = self.global_points[gi]
            ai = nearest_index(
                adj_points,
                gx,
                gy,
                last_adj_idx,
                max(20, sample_stride * 6),
            )
            if ai is None:
                continue
            normal = self._point_normal(self.global_points, gi)
            if normal is None:
                continue
            ax, ay = adj_points[ai]
            signed_offset = (ax - gx) * normal[0] + (ay - gy) * normal[1]
            if abs(signed_offset) > 1e-3:
                offsets.append(float(signed_offset))
                last_adj_idx = ai

        if not offsets:
            base_idx = max(0, min(int(start_idx), len(self.global_points) - 1))
            base_normal = self._point_normal(self.global_points, base_idx)
            if base_normal is not None:
                gx, gy = self.global_points[base_idx]
                ax, ay = adj_points[max(0, min(int(start_adj_idx), len(adj_points) - 1))]
                offsets.append((ax - gx) * base_normal[0] + (ay - gy) * base_normal[1])

        if not offsets:
            return 0.0

        offsets.sort()
        mid = len(offsets) // 2
        if len(offsets) % 2 == 1:
            estimate = offsets[mid]
        else:
            estimate = 0.5 * (offsets[mid - 1] + offsets[mid])

        fallback_mag = max(0.1, float(self.lane_width_m))
        if abs(estimate) < 0.03:
            estimate = math.copysign(fallback_mag, estimate if abs(estimate) > 1e-6 else 1.0)

        max_mag = max(fallback_mag * 1.8, fallback_mag + 0.1)
        return max(-max_mag, min(max_mag, estimate))

    def _build_offset_path(self, start_offset_m, target_offset_m, ramp_distance_m):
        if not self.pose or not self.global_points:
            return None
        ref_idx = self._current_reference_index()
        if ref_idx is None:
            return None
        ref_idx = max(0, min(int(ref_idx), len(self.global_points) - 1))
        horizon_points = [self.global_points[ref_idx]]
        traveled_ref_m = 0.0
        for gi in range(ref_idx + 1, len(self.global_points)):
            prev_pt = self.global_points[gi - 1]
            point = self.global_points[gi]
            traveled_ref_m += math.hypot(
                point[0] - prev_pt[0],
                point[1] - prev_pt[1],
            )
            horizon_points.append(point)
            if traveled_ref_m >= self.offset_path_horizon_m:
                break

        if len(horizon_points) < 2:
            return None

        ramp_distance_m = max(1e-4, float(ramp_distance_m))
        start_offset_m = float(start_offset_m)
        target_offset_m = float(target_offset_m)
        local_points = []
        traveled_m = 0.0

        for i, point in enumerate(horizon_points):
            if i > 0:
                prev_pt = horizon_points[i - 1]
                traveled_m += math.hypot(
                    point[0] - prev_pt[0],
                    point[1] - prev_pt[1],
                )
            normal = self._point_normal(horizon_points, i)
            if normal is None:
                continue
            blend = self._smoothstep(traveled_m / ramp_distance_m)
            offset_m = start_offset_m + (target_offset_m - start_offset_m) * blend
            ox = float(point[0]) + normal[0] * offset_m
            oy = float(point[1]) + normal[1] * offset_m
            if (
                not local_points
                or math.hypot(ox - local_points[-1][0], oy - local_points[-1][1]) > 1e-4
            ):
                local_points.append((ox, oy))

        if not local_points:
            return None

        pose_pt = (float(self.pose.position.x), float(self.pose.position.y))
        if math.hypot(
            pose_pt[0] - local_points[0][0],
            pose_pt[1] - local_points[0][1],
        ) <= 0.03:
            local_points[0] = pose_pt
        else:
            local_points.insert(0, pose_pt)
        return local_points

    def _publish_path_roi_markers(self):
        points = self.active_path_points if self.active_path_points else self.global_points
        if (
            not self.path_roi_marker_pub
            or self.path_roi_marker_pub.get_subscription_count() == 0
            or not points
        ):
            return

        idx = None
        if self.path_state and self.active_path_source == "global":
            try:
                idx = int(self.path_state.path_index)
            except Exception:
                idx = None
        if idx is None and self.pose:
            idx = self._nearest_index_cached(
                points,
                float(self.pose.position.x),
                float(self.pose.position.y),
                "active",
            )
        if idx is None:
            return

        frame_id = self.active_path_frame_id or "map"
        now = self.get_clock().now().to_msg()
        markers = self._roi_cache.build_markers(
            points,
            idx,
            frame_id,
            now,
            self.lane_width_m,
            self.roi_margin_m,
            self.path_roi_vis_ahead_pts,
            self.path_roi_vis_behind_pts,
        )
        if markers:
            self.path_roi_marker_pub.publish(markers)

    def _in_lane_change_zone(self):
        if not self.path_state:
            return False
        return bool(getattr(self.path_state, "in_lane_change_zone", False))

    def _lane_change_min_distance_ok(self):
        if self.min_lane_change_travel_m <= 0:
            return True
        if not self._lane_change_start_pos or not self.pose:
            return False
        dx = self.pose.position.x - self._lane_change_start_pos[0]
        dy = self.pose.position.y - self._lane_change_start_pos[1]
        return math.hypot(dx, dy) >= self.min_lane_change_travel_m

    def _lane_change_min_time_ok(self):
        if self.min_lane_change_time_sec <= 0:
            return True
        if self._lane_change_start_ns == 0:
            return False
        return (
            (self.get_clock().now().nanoseconds - self._lane_change_start_ns) / 1e9
        ) >= self.min_lane_change_time_sec

    def _is_back_on_global(self):
        if not self.pose or not self.global_points:
            return False
        idx = self._nearest_index_cached(
            self.global_points,
            float(self.pose.position.x),
            float(self.pose.position.y),
            "global",
        )
        if idx is None:
            return False
        gx, gy = self.global_points[idx]
        return math.hypot(
            self.pose.position.x - gx,
            self.pose.position.y - gy,
        ) <= self.return_reacquire_dist

    def _invalidate_lane_change_cache(self):
        self.lane_change_path = None
        self._lane_change_cache_state = None
        self._nearest_idx_lane_change = None

    def _invalidate_return_cache(self):
        self.return_path = None
        self._return_cache_state = None

    def _pose_delta_m(self, cached_pose):
        current_pose = self._current_pose_xy()
        if not current_pose or cached_pose is None:
            return math.inf
        return math.hypot(
            current_pose[0] - cached_pose[0],
            current_pose[1] - cached_pose[1],
        )

    def _lane_change_cache_snapshot(self):
        if not self.path_state:
            return None
        pose_xy = self._current_pose_xy()
        if pose_xy is None:
            return None
        return (
            int(self.path_state.path_index),
            pose_xy,
            self.global_path_version,
            self.global_node_ids_version,
        )

    def _lane_change_path_needs_refresh(self):
        if not self.path_state or self._lane_change_cache_state is None:
            return True
        cached_idx, cached_pose, cached_path_ver, cached_node_ids_ver = (
            self._lane_change_cache_state
        )
        current_idx = int(self.path_state.path_index)
        if cached_path_ver != self.global_path_version:
            return True
        if cached_node_ids_ver != self.global_node_ids_version:
            return True
        if abs(current_idx - cached_idx) >= self.lane_change_rebuild_index_delta:
            return True
        return (
            self._pose_delta_m(cached_pose) >= self.lane_change_rebuild_pose_delta_m
        )

    def _return_cache_snapshot(self):
        pose_xy = self._current_pose_xy()
        if pose_xy is None:
            return None
        return (
            self._current_return_index_hint(),
            pose_xy,
            self.global_path_version,
        )

    def _current_return_index_hint(self):
        if self.return_use_path_index and self.path_state:
            try:
                idx = int(self.path_state.path_index)
                if 0 <= idx < len(self.global_points):
                    return idx
            except Exception:
                pass
        if not self.pose or not self.global_points:
            return None
        return self._nearest_index_cached(
            self.global_points,
            float(self.pose.position.x),
            float(self.pose.position.y),
            "global",
        )

    def _return_path_needs_refresh(self):
        if self._return_cache_state is None:
            return True
        cached_idx, cached_pose, cached_path_ver = self._return_cache_state
        current_idx = self._current_return_index_hint()
        if current_idx is None:
            return True
        if cached_path_ver != self.global_path_version:
            return True
        if cached_idx is None:
            return True
        if abs(current_idx - cached_idx) >= self.return_rebuild_index_delta:
            return True
        return self._pose_delta_m(cached_pose) >= self.return_rebuild_pose_delta_m


def main(args=None):
    rclpy.init(args=args)
    node = LocalPathPlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
