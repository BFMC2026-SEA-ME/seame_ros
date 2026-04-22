#!/usr/bin/env python3
# coding: utf-8

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Tuple

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory


def _default_graph_file() -> str:
    filename = "Competition_track_graph.graphml"

    try:
        share_dir = Path(get_package_share_directory("planning_2"))
        share_candidate = share_dir / "maps" / filename
        if share_candidate.exists():
            return str(share_candidate)
    except (PackageNotFoundError, ValueError):
        pass

    source_candidate = Path(__file__).resolve().parents[2] / "maps" / filename
    return str(source_candidate)


def _resolve_graph_file(path_str: str) -> str:
    path = Path(path_str).expanduser()
    if path.is_absolute():
        return str(path)

    candidates = []
    try:
        share_dir = Path(get_package_share_directory("planning_2"))
        candidates.append(share_dir / path)
        candidates.append(share_dir / "maps" / path)
    except (PackageNotFoundError, ValueError):
        pass

    source_root = Path(__file__).resolve().parents[2]
    candidates.append(source_root / path)
    candidates.append(source_root / "maps" / path)

    for candidate in candidates:
        if candidate.exists():
            return str(candidate)

    return str(path)


@dataclass(frozen=True)
class LocalPathConfig:
    graph_file: str = field(default_factory=_default_graph_file)
    track_path_topic: str = "/global_path"
    track_path_node_ids_topic: str = "/track_path_node_ids"
    lane_change_needed_topic: str = "/lane_change_needed"
    lateral_cmd_topic: str = "/lateral_cmd"
    manual_lane_change_topic: str = ""
    path_tracking_state_topic: str = "/path_tracking_state"
    pf_pose_topic: str = "/global_pose"
    local_path_topic: str = "/local_path"
    locked_obstacle_topic: str = "/planning/locked_obstacle_state"
    planner_state_topic: str = "/planner_state"
    publish_global_on_local_path: bool = True
    local_path_hold_sec: float = 0.0

    lane_change_sections: Any = ""

    use_fixed_maneuver_planner: bool = False
    maneuver_profile_mode: str = "ad_fixed_window"
    maneuver_entry_ramp_m: float = 0.55
    maneuver_return_ramp_m: float = 0.55
    maneuver_front_clear_m: float = 0.22
    maneuver_rear_clear_m: float = 0.16
    maneuver_obstacle_length_m: float = 0.40
    maneuver_publish_horizon_m: float = 1.2
    maneuver_min_publish_horizon_m: float = 1.0
    maneuver_min_publish_points: int = 25
    maneuver_reference_resample_ds: float = 0.03
    maneuver_reference_min_points: int = 8
    maneuver_reference_pad_points: int = 3
    maneuver_output_ds: float = 0.03
    maneuver_output_min_points: int = 25
    maneuver_head_anchor_always: bool = True
    maneuver_head_blend_points: int = 3
    maneuver_head_blend_max_yaw_deg: float = 20.0
    maneuver_publish_orientations: bool = True
    vehicle_wheelbase_m: float = 0.264
    vehicle_max_steer_deg: float = 20.0
    vehicle_length_m: float = 0.40
    vehicle_width_m: float = 0.20
    track_clear_lane_width_m: float = 0.35
    track_lane_line_thickness_m: float = 0.02
    maneuver_body_clearance_margin_m: float = 0.02
    maneuver_curvature_margin: float = 1.0
    maneuver_curvature_check_enabled: bool = True
    maneuver_curvature_rebuild_max_iter: int = 4
    maneuver_ramp_scale_limit: float = 4.0
    maneuver_curvature_epsilon: float = 1e-4
    maneuver_target_offset_m: float = 0.35
    maneuver_target_offset_primary_m: float = 0.37
    maneuver_target_offset_fallback_m: float = 0.32
    maneuver_offset_fallback_enabled: bool = False
    maneuver_use_scale_car_offset_policy: bool = True
    maneuver_strict_lane_center_shift: bool = True
    maneuver_use_estimated_lane_offset: bool = True
    maneuver_freeze_after_build: bool = True
    maneuver_stop_on_new_obstacle: bool = False
    maneuver_frenet_allow_linear_fallback: bool = True
    maneuver_min_obstacle_forward_m: float = 0.20
    maneuver_completion_remaining_m: float = 0.15
    maneuver_post_return_block_sec: float = 0.8
    maneuver_rearm_after_s_margin_m: float = 0.8
    ignore_same_track_after_return: bool = True
    ad_vehicle_length_m: float = 0.375
    ad_min_front_back_clear_m: float = 0.34
    ad_min_consider_center_dist_m: float = 1.0
    ad_nominal_ego_speed_mps: float = 0.35
    ad_assumed_obstacle_speed_mps: float = 0.0
    ad_rel_speed_floor_mps: float = 0.10
    ad_ramp_m: float = 0.125
    ad_publish_tail_m: float = 1.0
    ad_use_fixed_vehicle_length: bool = True
    stop_outside_zone_enabled: bool = True
    stop_outside_zone_distance_m: float = 1.2
    stop_outside_zone_use_obstacle_length: bool = True
    planner_reference_idx_consistency_max: int = 12
    planner_reference_s_consistency_max_m: float = 0.45
    planner_reference_state_max_distance_m: float = 0.25

    lane_change_resolution: float = 0.03
    transition_steps: int = 20
    lane_change_use_spline: bool = True
    use_ramp_transition: bool = True
    transition_anchor_forward_m: float = 0.18
    lane_change_ramp_min_forward_m: float = 0.45
    transition_anchor_stride: int = 3
    transition_follow_points: int = 4
    offset_path_horizon_m: float = 2.2
    automatic_return_enabled: bool = False
    hold_adjacent_lane_after_change: bool = True
    return_reacquire_dist: float = 0.15
    return_clear_delay_sec: float = 1.5
    return_lookahead_pts: int = 10
    return_transition_steps: int = 4
    return_use_path_index: bool = True
    lane_change_rebuild_index_delta: int = 2
    lane_change_rebuild_pose_delta_m: float = 0.08
    return_rebuild_index_delta: int = 2
    return_rebuild_pose_delta_m: float = 0.08
    min_lane_change_travel_m: float = 1.0
    min_lane_change_time_sec: float = 1.5
    use_bidirectional_edges: bool = True
    publish_rate_hz: float = 10.0
    lane_change_lookahead_m: float = 0.4
    stop_on_obstacle: bool = False
    debug_topic: str = "/local_path_debug"
    local_path_source_topic: str = "/local_path_source"
    lane_change_path_active_topic: str = "/lane_change_path_active"
    lane_change_started_topic: str = "/lane_change_started"
    lane_return_completed_topic: str = "/lane_return_completed"
    publish_lane_change_triggers: bool = True
    lane_rejoin_anchor_topic: str = "/lane_rejoin_anchor"
    publish_lane_rejoin_anchor: bool = True
    lane_rejoin_anchor_republish_hz: float = 10.0
    lane_change_nodes_topic: str = "/lane_change_nodes"
    lane_change_nodes_debug_max: int = 8
    lane_width_m: float = 0.35
    roi_margin_m: float = 0.02
    publish_path_roi_markers: bool = True
    path_roi_marker_topic: str = "/path_roi_markers"
    path_roi_vis_ahead_pts: int = 30
    path_roi_vis_behind_pts: int = 5


Section = Tuple[int, int, int, int, bool]


def _normalize_lane_change_sections(raw: Any) -> List[Section]:
    sections: List[Section] = []
    entries: List[List[int]] = []

    if isinstance(raw, str):
        tokens = [t for t in raw.replace(',', ' ').split() if t]
        try:
            ints = [int(t) for t in tokens]
        except Exception:
            ints = []
        if len(ints) % 5 == 0 and ints:
            entries = [ints[i:i + 5] for i in range(0, len(ints), 5)]
    elif isinstance(raw, (list, tuple)):
        if raw and all(isinstance(v, (list, tuple)) for v in raw):
            entries = [list(v) for v in raw]
        else:
            flat: List[int] = []
            for v in raw:
                try:
                    flat.append(int(v))
                except Exception:
                    continue
            if len(flat) % 5 == 0 and flat:
                entries = [flat[i:i + 5] for i in range(0, len(flat), 5)]

    for entry in entries:
        if len(entry) != 5:
            continue
        try:
            s_min, s_max, d_min, d_max, direction = entry
            sections.append((
                int(s_min), int(s_max), int(d_min), int(d_max), bool(direction == 1)
            ))
        except Exception:
            continue

    if not sections:
        raise RuntimeError(
            "lane_change_sections is empty or invalid. "
            "Set planning_2/config/lane_change.yaml with [src_min, src_max, dst_min, dst_max, direction_flag] entries."
        )
    return sections


def declare_params(node) -> None:
    cfg = LocalPathConfig()
    for k, v in cfg.__dict__.items():
        node.declare_parameter(k, v)


def load_config(node) -> LocalPathConfig:
    gp = lambda name: node.get_parameter(name).value
    cfg = LocalPathConfig(
        graph_file=_resolve_graph_file(str(gp("graph_file"))),
        track_path_topic=str(gp("track_path_topic")),
        track_path_node_ids_topic=str(gp("track_path_node_ids_topic")),
        lane_change_needed_topic=str(gp("lane_change_needed_topic")),
        lateral_cmd_topic=str(gp("lateral_cmd_topic")),
        manual_lane_change_topic=str(gp("manual_lane_change_topic")),
        path_tracking_state_topic=str(gp("path_tracking_state_topic")),
        pf_pose_topic=str(gp("pf_pose_topic")),
        local_path_topic=str(gp("local_path_topic")),
        locked_obstacle_topic=str(gp("locked_obstacle_topic")),
        planner_state_topic=str(gp("planner_state_topic")),
        publish_global_on_local_path=bool(gp("publish_global_on_local_path")),
        local_path_hold_sec=float(gp("local_path_hold_sec")),

        lane_change_sections=gp("lane_change_sections"),

        use_fixed_maneuver_planner=bool(gp("use_fixed_maneuver_planner")),
        maneuver_profile_mode=str(gp("maneuver_profile_mode")),
        maneuver_entry_ramp_m=float(gp("maneuver_entry_ramp_m")),
        maneuver_return_ramp_m=float(gp("maneuver_return_ramp_m")),
        maneuver_front_clear_m=float(gp("maneuver_front_clear_m")),
        maneuver_rear_clear_m=float(gp("maneuver_rear_clear_m")),
        maneuver_obstacle_length_m=float(gp("maneuver_obstacle_length_m")),
        maneuver_publish_horizon_m=float(gp("maneuver_publish_horizon_m")),
        maneuver_min_publish_horizon_m=float(gp("maneuver_min_publish_horizon_m")),
        maneuver_min_publish_points=int(gp("maneuver_min_publish_points")),
        maneuver_reference_resample_ds=float(gp("maneuver_reference_resample_ds")),
        maneuver_reference_min_points=int(gp("maneuver_reference_min_points")),
        maneuver_reference_pad_points=int(gp("maneuver_reference_pad_points")),
        maneuver_output_ds=float(gp("maneuver_output_ds")),
        maneuver_output_min_points=int(gp("maneuver_output_min_points")),
        maneuver_head_anchor_always=bool(gp("maneuver_head_anchor_always")),
        maneuver_head_blend_points=int(gp("maneuver_head_blend_points")),
        maneuver_head_blend_max_yaw_deg=float(gp("maneuver_head_blend_max_yaw_deg")),
        maneuver_publish_orientations=bool(gp("maneuver_publish_orientations")),
        vehicle_wheelbase_m=float(gp("vehicle_wheelbase_m")),
        vehicle_max_steer_deg=float(gp("vehicle_max_steer_deg")),
        vehicle_length_m=float(gp("vehicle_length_m")),
        vehicle_width_m=float(gp("vehicle_width_m")),
        track_clear_lane_width_m=float(gp("track_clear_lane_width_m")),
        track_lane_line_thickness_m=float(gp("track_lane_line_thickness_m")),
        maneuver_body_clearance_margin_m=float(gp("maneuver_body_clearance_margin_m")),
        maneuver_curvature_margin=float(gp("maneuver_curvature_margin")),
        maneuver_curvature_check_enabled=bool(gp("maneuver_curvature_check_enabled")),
        maneuver_curvature_rebuild_max_iter=int(gp("maneuver_curvature_rebuild_max_iter")),
        maneuver_ramp_scale_limit=float(gp("maneuver_ramp_scale_limit")),
        maneuver_curvature_epsilon=float(gp("maneuver_curvature_epsilon")),
        maneuver_target_offset_m=float(gp("maneuver_target_offset_m")),
        maneuver_target_offset_primary_m=float(gp("maneuver_target_offset_primary_m")),
        maneuver_target_offset_fallback_m=float(gp("maneuver_target_offset_fallback_m")),
        maneuver_offset_fallback_enabled=bool(gp("maneuver_offset_fallback_enabled")),
        maneuver_use_scale_car_offset_policy=bool(gp("maneuver_use_scale_car_offset_policy")),
        maneuver_strict_lane_center_shift=bool(gp("maneuver_strict_lane_center_shift")),
        maneuver_use_estimated_lane_offset=bool(gp("maneuver_use_estimated_lane_offset")),
        maneuver_freeze_after_build=bool(gp("maneuver_freeze_after_build")),
        maneuver_stop_on_new_obstacle=bool(gp("maneuver_stop_on_new_obstacle")),
        maneuver_frenet_allow_linear_fallback=bool(gp("maneuver_frenet_allow_linear_fallback")),
        maneuver_min_obstacle_forward_m=float(gp("maneuver_min_obstacle_forward_m")),
        maneuver_completion_remaining_m=float(gp("maneuver_completion_remaining_m")),
        maneuver_post_return_block_sec=float(gp("maneuver_post_return_block_sec")),
        maneuver_rearm_after_s_margin_m=float(gp("maneuver_rearm_after_s_margin_m")),
        ignore_same_track_after_return=bool(gp("ignore_same_track_after_return")),
        ad_vehicle_length_m=float(gp("ad_vehicle_length_m")),
        ad_min_front_back_clear_m=float(gp("ad_min_front_back_clear_m")),
        ad_min_consider_center_dist_m=float(gp("ad_min_consider_center_dist_m")),
        ad_nominal_ego_speed_mps=float(gp("ad_nominal_ego_speed_mps")),
        ad_assumed_obstacle_speed_mps=float(gp("ad_assumed_obstacle_speed_mps")),
        ad_rel_speed_floor_mps=float(gp("ad_rel_speed_floor_mps")),
        ad_ramp_m=float(gp("ad_ramp_m")),
        ad_publish_tail_m=float(gp("ad_publish_tail_m")),
        ad_use_fixed_vehicle_length=bool(gp("ad_use_fixed_vehicle_length")),
        stop_outside_zone_enabled=bool(gp("stop_outside_zone_enabled")),
        stop_outside_zone_distance_m=float(gp("stop_outside_zone_distance_m")),
        stop_outside_zone_use_obstacle_length=bool(
            gp("stop_outside_zone_use_obstacle_length")
        ),
        planner_reference_idx_consistency_max=int(
            gp("planner_reference_idx_consistency_max")
        ),
        planner_reference_s_consistency_max_m=float(
            gp("planner_reference_s_consistency_max_m")
        ),
        planner_reference_state_max_distance_m=float(
            gp("planner_reference_state_max_distance_m")
        ),

        lane_change_resolution=float(gp("lane_change_resolution")),
        transition_steps=int(gp("transition_steps")),
        lane_change_use_spline=bool(gp("lane_change_use_spline")),
        use_ramp_transition=bool(gp("use_ramp_transition")),
        transition_anchor_forward_m=float(gp("transition_anchor_forward_m")),
        lane_change_ramp_min_forward_m=float(gp("lane_change_ramp_min_forward_m")),
        transition_anchor_stride=int(gp("transition_anchor_stride")),
        transition_follow_points=int(gp("transition_follow_points")),
        offset_path_horizon_m=float(gp("offset_path_horizon_m")),
        automatic_return_enabled=bool(gp("automatic_return_enabled")),
        hold_adjacent_lane_after_change=bool(gp("hold_adjacent_lane_after_change")),
        return_reacquire_dist=float(gp("return_reacquire_dist")),
        return_clear_delay_sec=float(gp("return_clear_delay_sec")),
        return_lookahead_pts=int(gp("return_lookahead_pts")),
        return_transition_steps=int(gp("return_transition_steps")),
        return_use_path_index=bool(gp("return_use_path_index")),
        lane_change_rebuild_index_delta=int(gp("lane_change_rebuild_index_delta")),
        lane_change_rebuild_pose_delta_m=float(gp("lane_change_rebuild_pose_delta_m")),
        return_rebuild_index_delta=int(gp("return_rebuild_index_delta")),
        return_rebuild_pose_delta_m=float(gp("return_rebuild_pose_delta_m")),
        min_lane_change_travel_m=float(gp("min_lane_change_travel_m")),
        min_lane_change_time_sec=float(gp("min_lane_change_time_sec")),
        use_bidirectional_edges=bool(gp("use_bidirectional_edges")),
        publish_rate_hz=float(gp("publish_rate_hz")),
        lane_change_lookahead_m=float(gp("lane_change_lookahead_m")),
        stop_on_obstacle=bool(gp("stop_on_obstacle")),
        debug_topic=str(gp("debug_topic")),
        local_path_source_topic=str(gp("local_path_source_topic")),
        lane_change_path_active_topic=str(gp("lane_change_path_active_topic")),
        lane_change_started_topic=str(gp("lane_change_started_topic")),
        lane_return_completed_topic=str(gp("lane_return_completed_topic")),
        publish_lane_change_triggers=bool(gp("publish_lane_change_triggers")),
        lane_rejoin_anchor_topic=str(gp("lane_rejoin_anchor_topic")),
        publish_lane_rejoin_anchor=bool(gp("publish_lane_rejoin_anchor")),
        lane_rejoin_anchor_republish_hz=float(gp("lane_rejoin_anchor_republish_hz")),
        lane_change_nodes_topic=str(gp("lane_change_nodes_topic")),
        lane_change_nodes_debug_max=int(gp("lane_change_nodes_debug_max")),
        lane_width_m=float(gp("lane_width_m")),
        roi_margin_m=float(gp("roi_margin_m")),
        publish_path_roi_markers=bool(gp("publish_path_roi_markers")),
        path_roi_marker_topic=str(gp("path_roi_marker_topic")),
        path_roi_vis_ahead_pts=int(gp("path_roi_vis_ahead_pts")),
        path_roi_vis_behind_pts=int(gp("path_roi_vis_behind_pts")),
    )

    sections = _normalize_lane_change_sections(cfg.lane_change_sections)

    return LocalPathConfig(
        **{**cfg.__dict__, "lane_change_sections": sections}
    )
