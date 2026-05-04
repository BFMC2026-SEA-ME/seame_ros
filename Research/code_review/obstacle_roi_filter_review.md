---
title: obstacle_roi_filter 모듈 코드 리뷰 — 함수별/파라미터별 상세 분석
target_dir: src/perception_2/scripts/obstacle_roi_filter/
launch_file: src/perception_2/launch/sim.launch.py
yaml_sim: src/perception_2/params/obstacle_roi_filter_sim.yaml
yaml_lab: src/perception_2/params/obstacle_roi_filter.yaml
date: 2026-04-27
last_updated: 2026-04-28
---

# obstacle_roi_filter 모듈 코드 리뷰

## 변경 이력

| 일자 | 변경 | 영향 섹션 |
|------|------|----------|
| 2026-04-27 | 최초 작성 | 전체 |
| 2026-04-28 | `stop_candidate` 재배선: zone 밖 STOP이 `car_blocking_s_max_m`(1.2/1.3m) 대신 `car_stop_s_max_m` 게이트로 동작하도록 수정. lab yaml `car_stop_s_max_m: 0.55 → 0.6`. 상세는 [`Research/STOP_CANDIDATE_REWIRE_PLAN.md`](../STOP_CANDIDATE_REWIRE_PLAN.md). | §1.6.14, §1.6.15, §1.6.16, §1.8, §5.15, §5.17, §13.3, §14.3 |
| 2026-04-30 | **Highway zone fallback 추가** — global_planning 의 `/in_highway_zone` (Bool) 구독 추가. `FilterState`에 `path_in_highway_zone`, `path_highway_zone_valid`, `_highway_zone_was_active` 3 필드 + `set_path_highway_zone()` setter 신설. `apply_hits()` highway 분기를 표지판 hit OR zone rising/falling edge 기반으로 변경 (idempotent guard 포함). yaml `highway_zone_bool_topic`, `highway_zone_bool_timeout_sec` 신규. 상세 계획: [`highway_zone_plan.md`](highway_zone_plan.md). | §0.3, §0.4, §1.1, §1.2, §2.2, §3.2, §3.3, §5.6, §5.10 |
| 2026-05-04 | **TUNNEL/FOG/RAMP zone event publisher 추가** — global_planning 의 `/in_tunnel_zone`, `/in_fog_zone`, `/in_ramp_zone` (Bool) 3개 토픽을 SSOT 패턴으로 구독. rising edge 검출 시 현재 `pf_pose.(x,y)` 를 박아서 `/obstacle_roi/event_xy` 에 `"TUNNEL,x,y"` / `"FOG,x,y"` / `"RAMP,x,y"` String 을 **단 1회** 발행 (재진입 가능, falling edge 무발행). `_zone_bool`, `_zone_bool_ns`, `_zone_event_was_active`, `_zone_event_last_pub_ns` 4개 dict 추가. 신규 함수 4개: `_zone_event_bool_cb`, `_zone_event_status`, `_eval_zone_event`, `_publish_zone_event`. yaml/dataclass: `tunnel_zone_bool_topic`, `fog_zone_bool_topic`, `ramp_zone_bool_topic` (+ 각 timeout) + `zone_event_min_gap_sec` (default 2.0s, chattering 안전망). `CUSTOM_CLASS_NAMES` 미접촉 (yolo class_id 충돌 회피, String 만 사용). 신규 subscriber 0 (pf_pose 는 이미 구독 중). 상세 계획: [`pose_zone_event_plan.md`](pose_zone_event_plan.md). | §0.3, §0.4, §1.1, §1.2, §3.2, §3.3 |
| 2026-05-04 | **5 Bool zone topic → `/zone_states` 통합 구독으로 마이그레이션** — `/in_lane_change_zone`, `/in_highway_zone`, `/in_tunnel_zone`, `/in_fog_zone`, `/in_ramp_zone` 5개 `std_msgs/Bool` 구독자를 `/zone_states` (`seame_msgs/ZoneStates` — 5 bool + Header) 단일 구독자로 통합. 멤버 변수 정리: `_lane_change_zone_bool`, `_last_lane_change_zone_bool_ns`, `_highway_zone_bool`, `_last_highway_zone_bool_ns`, `_zone_bool` (dict), `_zone_bool_ns` (dict) 6개 → `_latest_zone_states`, `_last_zone_states_ns` 2개. 콜백 통합: `_lane_change_zone_bool_cb`, `_highway_zone_bool_cb`, `_zone_event_bool_cb` 3개 → `_zone_states_cb` 1개. 헬퍼 신규: `_zone_states_status` (단일 stale 검사), `_eval_zone_event_in_msg` (rising edge + min_gap 안전망). `_path_lane_change_zone_status` / `_path_highway_zone_status` 시그니처는 그대로 (호출부 무변경) — 단지 `_latest_zone_states` 를 source 로 읽도록 내부 변경. yaml/dataclass: 5쌍 (5 topic + 5 timeout) → 1쌍 (`zone_states_topic`, `zone_states_timeout_sec`). `_zone_event_was_active`, `_zone_event_last_pub_ns`, `zone_event_min_gap_sec` 보존 (rising edge 추적). state_tracker.py 무변경. 외부 소비자 0 확인 후 완전 교체. 상세: [`zone_states_unify_plan.md`](zone_states_unify_plan.md). | §0.3, §0.4, §1.1, §1.2, §3.2, §3.3 |

## 0. 개요

`obstacle_roi_filter` 는 BFMC 자율주행 스택의 **perception 후처리 + 의사결정** 핵심 노드. yolo 의 3D detection 결과를 받아 path 좌표계 (s-d frenet) 로 변환·필터링·분류해서 다음을 산출:

1. **차량 정지 / 추월 결정** — 길 위의 차량 (`car_class_id=12`) 이 차선을 막고 있는지 판단해 `LongitudinalCommand` (cruise/stop/change) + `LateralCommand` (keep_lane/lane_change) 발행
2. **`/planning/locked_obstacle_state`** — global_planning 의 in-process patch 가 사용할 lock 정보 (track id + s/d 좌표 + length)
3. **표지판/신호등/횡단보도/주차/하이웨이 인식** — 각각의 ROI rect 안에 들어온 detection 으로 mission state 갱신
4. **/parking/sign** — parking 표지판 oneshot trigger
5. **시각화 마커** — locked obstacle markers, car blocking window markers

### 0.1 디렉토리 구조

```
src/perception_2/scripts/obstacle_roi_filter/
├── __init__.py            (1 LoC, empty)
├── obstacle_roi_filter.py (2497 LoC) ← 메인 ROS Node
├── config.py              (558 LoC) ← 파라미터 정의 + load
├── state_tracker.py       (559 LoC) ← FilterState + StateTracker (decision builder)
├── evaluator.py           (326 LoC) ← evaluate_detections (ROI hit 판정)
├── path_utils.py          (504 LoC) ← path cache, frenet projection
├── projection.py          (110 LoC) ← project_vehicle_to_path, project_detection_to_path
├── vehicle_logic.py       (110 LoC) ← VehicleObstacle, lane band overlap
├── roi_checks.py          (27 LoC)  ← in_*_rect 헬퍼
├── detection_utils.py     (20 LoC)  ← extract_class_id_and_score
└── traffic_light_selector.py (178 LoC) ← 별도 ROS Node (sim.launch.py 가 같이 실행)
```

총 4916 LoC.

### 0.2 sim.launch.py 가 실행하는 노드

| Node | Executable | Yaml |
|------|-----------|------|
| `obstacle_roi_filter` | `obstacle_roi_filter.py` | `params/obstacle_roi_filter_sim.yaml` |
| `traffic_light_selector` | `traffic_light_selector.py` | (인자 직접 주입) |
| `obj_detect` (TensorRT YOLO) | `new_obj_detect_lane_node` | `params/yolo_fusion.yaml` |

### 0.3 토픽 그래프

```
[Subscribers]                                       [Publishers]
/yolo/detections (Detection3DArray) ────────┐
/control_path (Path) ──────────────────────┐│
/global_pose (PoseStamped) ───────────────┐││
/zone_states (seame_msgs/ZoneStates) ────┐│││  ← 5 bool: in_lane_change/highway/
  (2026-05-04 통합. 5 Bool 토픽 흡수)    ││││    tunnel/fog/ramp_zone + Header
/traffic_color_nearest (Int32) ─────────┐││││  ← in_tunnel/fog/ramp rising edge 시
/perception/tracked_objects (옵션) ──────│││││    /obstacle_roi/event_xy 에
                                        ▼▼▼▼▼    "TUNNEL,x,y" / "FOG,x,y" / "RAMP,x,y"
                                obstacle_roi_filter Node    1회 발행
                                        ▼▼▼▼▼  ← in_lane_change/highway_zone 은
        ┌────────────────────────────────────┐    의사결정 게이트로 직접 사용
        ▼                                    │
/longitudinal_cmd                            /locked_obstacle_markers
/planning/locked_obstacle_state              /car_blocking_window_markers
/parking/sign (oneshot, latched)             /obstacle_roi_debug, /obstacle_roi/event_xy
```

### 0.4 외부 의존

- **`/yolo/detections`** — yolo node 의 결과 (`vision_msgs/Detection3DArray`)
- **`/control_path`** — global_planning_node 발행 (patch 반영된 path)
- **`/global_pose`** — lane_pf_localizer 발행 (~30 Hz)
- **`/zone_states`** (2026-05-04 통합 — 기존 5 Bool 토픽 `/in_lane_change_zone`, `/in_highway_zone`, `/in_tunnel_zone`, `/in_fog_zone`, `/in_ramp_zone` 모두 흡수) — global_planning_node 발행 (`seame_msgs/ZoneStates`, ~30 Hz). 5 bool 필드 + Header. `in_lane_change_zone` / `in_highway_zone` 는 본 노드의 의사결정 게이트로 사용 (state_tracker), `in_tunnel_zone` / `in_fog_zone` / `in_ramp_zone` 는 rising edge 검출 시 `/obstacle_roi/event_xy` 에 String 1회 변환 발행 (publish-only relay). 빈 yaml `*_node_ranges` (= 항상 false) 또는 `zone_states_topic` 빈 문자열 시 자동 비활성
- **`seame_msgs`** — `LongitudinalCommand`, `ObstacleState`, `TrackedObjectArray` 등

---

## 1. 파라미터 카테고리 (obstacle_roi_filter_sim.yaml)

전체 ~75개 파라미터. 카테고리별 정리.

### 1.1 Topics

| Parameter | Default | 의미 |
|-----------|---------|------|
| `detections_topic` | `/yolo/detections` | yolo detection 입력 |
| `longitudinal_cmd_topic` | `/longitudinal_cmd` | (코드 default) 종방향 cmd |
| `debug_topic` | `/obstacle_roi_debug` | per-detection 디버그 |
| `publish_debug_topic` | true | 디버그 토픽 발행 여부 |
| `detection_event_topic` | `/obstacle_roi/event_xy` | mission event point |
| `publish_detection_event_topic` | true | event 발행 여부 |
| `locked_obstacle_state_topic` | `/planning/locked_obstacle_state` | global_planning patch 입력 |
| `locked_obstacle_marker_topic` | `/locked_obstacle_markers` | RViz 마커 |
| `car_blocking_window_marker_topic` | `/car_blocking_window_markers` | car blocking window 시각화 |
| `parking_sign_topic` | `/parking/sign` | parking sign oneshot (TRANSIENT_LOCAL, depth=1) |
| `control_path_topic` | `""` (legacy) | path 입력 (legacy alias) |
| `blocking_reference_path_topic` | `/control_path` | **실제 path 입력 — patch 반영된 control path** |
| `fallback_path_topic` | `/global_path` | (legacy) |
| `pf_pose_topic` | `/global_pose` | 차량 pose 입력 |
| `traffic_color_topic` | `/traffic_color_nearest` | 신호등 색깔 |
| `zone_states_topic` (2026-05-04 통합) | `/zone_states` | **5 zone 통합 SSOT** (`seame_msgs/ZoneStates` — 5 bool + Header). global_planning 의 PathProgressTracker 발행. lane_change/highway 는 의사결정 게이트, tunnel/fog/ramp 는 rising edge → `/obstacle_roi/event_xy` 1회 변환 발행. 빈 문자열이면 구독 disable → 모든 zone 게이트/event 비활성 |
| ~~`lane_change_zone_bool_topic`~~ | — | **제거됨 (2026-05-04)** — `/zone_states` 로 통합 |
| ~~`highway_zone_bool_topic`~~ | — | **제거됨 (2026-05-04)** — 동일 |
| ~~`tunnel_zone_bool_topic`, `fog_zone_bool_topic`, `ramp_zone_bool_topic`~~ | — | **제거됨 (2026-05-04)** — 동일 |
| `tracked_objects_topic` | `/perception/tracked_objects` | tracking_node 발행 (use_tracked_objects=true 시) |
| `control_lookahead_state_topic` | `/control/lookahead_state` | (현재 발행자 없음) |
| `path_topic` | `""` | (legacy alias) |

### 1.2 Path / Pose

| Parameter | Default | 의미 |
|-----------|---------|------|
| `zone_states_timeout_sec` (2026-05-04 통합) | 0.5 s | `/zone_states` 미수신/stale 시 valid=False 반환 → lane_change/highway 게이트 비활성 (안전 측 zone 밖 가정), tunnel/fog/ramp rising edge 판정 skip. 단일 timeout 으로 5 zone 모두 커버 (atomic 메시지) |
| `zone_event_min_gap_sec` (2026-05-04 추가) | 2.0 s | TUNNEL/FOG/RAMP rising edge 의 chattering 안전망. 마지막 발행 후 N초 안 rising edge 는 무시. 0.0 이면 안전망 OFF. 영역 안에 머무는 동안 재발행 정책과는 무관 (rising edge 1회만 발행하는 본 정책상 내부에서 재발행 없음) |
| ~~`lane_change_zone_bool_timeout_sec`, `highway_zone_bool_timeout_sec`, `tunnel_zone_bool_timeout_sec`, `fog_zone_bool_timeout_sec`, `ramp_zone_bool_timeout_sec`~~ | — | **제거됨 (2026-05-04 통합)** — `zone_states_timeout_sec` 단일 키로 통합 |
| `pose_sync_tolerance_sec` | 0.15 s | detection stamp 와 가장 가까운 pose 허용 시차 |
| `pose_buffer_sec` | 2.0 s | pose buffer 깊이 |

### 1.3 Behavior / Timing

| Parameter | Default | 의미 |
|-----------|---------|------|
| `use_path_roi` | true | path-frenet ROI 검사 사용 (false 면 base_link rect 만) |
| `near_path_enabled` | true | 차량 부근만 잘라낸 near_path 로 projection (성능 + 정확도) |
| `near_path_backtrack_m` | 0.5 m | near_path 의 차량 뒤쪽 길이 |
| `near_path_forward_m` | 4.0 m | near_path 의 차량 앞쪽 길이 |
| `near_path_resample_ds` | 0.05 m | near_path 재샘플링 간격 |
| `near_path_min_span_m` | 0.8 m | near_path 최소 길이 |
| `use_control_lookahead_reference` | false | (옵션, 현재 미사용 — `/control/lookahead_state` publisher 없음) |
| `control_lookahead_state_timeout_sec` | 0.15 s | (옵션) |
| `control_lookahead_require_tracking_mode` | true | (옵션) |
| `control_target_corridor_enable` | false | (옵션) |
| `control_target_corridor_margin_m` | 0.25 m | (옵션) |
| `progress_regression_reset_m` | 0.30 m | progress car_s 가 이만큼 후퇴하면 full reproj |
| `detections_timeout_sec` | 0.8 s | detection 미수신 시 mission state reset |
| `publish_rate_hz` | 20.0 Hz | timer 주기 (decision 발행) |

### 1.4 Geometry / ROI

| Parameter | Default (sim) | 의미 |
|-----------|---------------|------|
| `lane_width_m` | 0.35 | 차선 폭 |
| `roi_margin_m` | -0.03 | path-frenet ROI 의 d 방향 margin (음수 = 안쪽) |
| `path_stop_roi_margin_m` | 0.08 | path_stop_class (보행자 등) 용 더 넓은 margin |
| `s_min` | 0.15 m | path-frenet ROI 의 시작 거리 (차량 기준) |
| `s_max` | 1.4 m | path-frenet ROI 끝 (lane_change/blocking 검사) |
| `path_stop_s_max` | 1.0 m | path_stop_class 용 ROI 끝 |
| `search_window` | 200 | (사용 추정 — path 인덱스 검색) |
| `resample_ds` | 0.05 m | path 재샘플링 간격 |
| `sign_roi_x_m` / `_y_m` | 1.4 / 1.4 | base_link 좌표계 stop/highway 표지판 ROI rect |
| `lights_roi_x_m` | 0.6 | 신호등 ROI x (가까이만) |
| `park_sign_roi_x_m` / `_y_m` | 1.4 / 1.4 | park 표지판 전용 ROI |
| `crosswalk_sign_roi_x_m` / `_y_m` | 1.4 / 1.4 | crosswalk 표지판 전용 ROI (보행자 분류 timing 위해 더 넓게) |
| `crosswalk_release_margin_m` | 1.0 m | crosswalk 통과 release s 추가 margin |
| `crosswalk_fallback_distance_m` | 1.5 m | crosswalk_release 추정 fallback |
| `bl_x_min` / `bl_x_max` / `bl_y_half` | 0.0 / 1.5 / 0.3 | base_link rect (use_path_roi=false 시) |

### 1.5 Class IDs (yolo class 매핑)

| Parameter | Default | 의미 |
|-----------|---------|------|
| `lane_change_class_ids` | `[12]` | car (lane change 트리거 가능 class) |
| `lights_class_ids` | `[9]` | traffic light |
| `stop_class_ids` | `[2]` | stop sign |
| `highway_enter_class_ids` | `[1]` | highway enter sign |
| `highway_exit_class_ids` | `[7]` | highway exit sign |
| `crosswalk_class_ids` | `[5]` | crosswalk sign |
| `path_stop_class_ids` | `[11]` | pedestrian 등 (즉시 STOP) |
| `park_class_ids` | `[4]` | parking sign |

### 1.6 Vehicle-on-path reasoning (차량 정지 / 추월 판단)

`_extract_vehicle_obstacles` ([obstacle_roi_filter.py:878-1245](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L878)) 안에서 detection 마다 게이트 역할. 순서가 중요.

#### 1.6.0 차량 → blocking 후보까지 게이트 순서

```
yolo det 1개 → ① class id → ② score → ③ forward x → ④ path projection
              → ⑤ s 앞 → ⑥ proj distance d → ⑦ range → ⑧ s_max 안
              → ⑨ lane band overlap → ⑩ stop window
              → (다음 frame 누적) ⑪ confirm frames → blocking_confirmed
```

#### 1.6.1 `car_class_id` = 12

**의미**: yolo 모델의 "car" class id.

**코드 사용**: [L1061](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1061)
```python
if class_id != self.cfg.car_class_id:
    continue
```
다른 class (보행자, 표지판) 는 _extract_vehicle_obstacles 에서 즉시 탈락. 이 함수는 차량 전용.

**튜닝**: yolo 모델 학습 시 정해진 값. BFMC custom 모델이라 12. 모델 바꾸면 같이 조정.

**Phase 1 tracker 와의 관계**: tracking_node 도 별도로 `tracked_car_class_id=12` 를 갖는데 ([L553](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L553)) 둘 다 동일하게 유지.

#### 1.6.2 `car_min_score` = 0.6

**의미**: yolo confidence score 의 최소값.

**코드 사용**: [L1063](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1063)
```python
if score is not None and float(score) < self.cfg.car_min_score:
    continue
```

**튜닝**:
- ↑ (예 0.75): false positive 줄지만, 멀리 있는 차/측면 차 놓칠 수 있음 → blocking 늦게 확정 → STOP/lane_change 늦어짐
- ↓ (예 0.5): 반응 빠르지만 도로 노이즈 (그늘, 표지판 측면 등) 를 차로 오인할 위험
- 대회 차량처럼 작은 모델 차에 대해선 score 분포가 낮아 0.6 은 균형값. yolo confusion matrix 보고 튜닝 권장.

#### 1.6.3 `car_require_forward_detection` (bool=true) + `car_min_forward_x_m` = 0.05 m 
    >>> car_min_forward_x_m도 굳이 있어야하나 이미 뒤에 car_min_s_ahead_m이 있는데

**의미**: 차량이 base_link 좌표계 기준 **앞쪽 (x > 0.05m)** 에 있어야 후보. 옆이나 뒤의 차는 무시.

**코드 사용**: [L1068-1073](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1068)
```python
if (
    self.cfg.car_require_forward_detection
    and det_frame == "base_link"
    and x_in < self.cfg.car_min_forward_x_m
):
    continue
```

**왜 0.05 (5cm) 인가**: depth/projection 노이즈로 차 앞범퍼 detection 의 x 가 일시적으로 음수까지 흔들릴 수 있음. 0 으로 두면 자기 차의 카메라 앞 범퍼 등이 잠깐씩 들락거리며 noise 됨. 5cm 마진으로 차단.

**튜닝**:
- `car_require_forward_detection=false`: 옆/뒤 차도 검토 — BFMC 환경에선 보통 의미 없음 (단방향 도로)
- ↑ 0.10~0.15m: depth 노이즈 큰 카메라에서 안전. 단 매우 가까운 차 (충돌 직전) 는 놓침
- ↓ 0.0: 가까운 차 빨리 잡지만 false positive 위험

##### 사용자 의견 검토 — "이미 `car_min_s_ahead_m` 이 있는데 굳이 있어야 하나?"

**시나리오별 분석**:

| 시나리오 | base_link x | path s | ① `car_min_forward_x_m`=0.05 | ② `car_min_s_ahead_m`=0.15 |
|---------|-------------|--------|-------------------|-------------------|
| A. 직선, 차 1m 앞 | 1.0 | 1.0 | 통과 | 통과 (둘 다 의미 없이 통과) |
| B. **곡선 (path 가 차량 옆으로 휨)** | **0.03** | **0.20** | **차단** ⚠️ | 통과 — ① 이 잘못 차단 |
| C. 차량 바로 앞 (충돌 직전) | 0.03 | 0.05 | 차단 | 차단 (동일 결과) |
| D. 자기 차 false detection | -0.02 ~ 0.03 | 0.0 ~ 0.10 | 차단 (도움) | 차단 (도움) |

**결론**:
- 거의 모든 정상 case 에서 ② 가 더 보수적 (0.05 < 0.15) → **① 은 중복**
- 시나리오 B (곡선) 에서 ① 이 **false reject 일으킬 수 있음** — 오히려 유해
- 시나리오 D (자기 차 noise) 차단은 ① 의 유일한 가치지만, yolo_fusion 의 `min_base_x_m=0.15` 가 이미 더 보수적으로 차단 중 → ① 의 실효 효과 0
- ① 의 성능 가치 (path projection 호출 회피) 는 detection 5~10개/frame 환경에서 무시 수준

**제거 권고**: ✓ 가능 (사용자 직관 정확)
- **Step 1 (안전)**: yaml `car_require_forward_detection: false` — 게이트 ① 비활성. 코드 변경 0, 회귀 발생 시 즉시 복원
- **Step 2 (코드 정리)**: 회귀 없음 확인 후 `car_require_forward_detection`, `car_min_forward_x_m` 두 파라미터 + L1068-1073 코드 게이트 삭제

**잔여 위험**: 시나리오 D 가 실제 발생 시 yolo_fusion 의 `min_base_x_m` 으로 차단. 또는 자기 차 mask region 추가 (yolo 단계 정석 처리).

#### 1.6.4 `car_min_s_ahead_m` = 0.15 m

**의미**: detection 의 path-frenet 좌표 기준 차량보다 **최소 0.15m 앞에 있어야** 후보.

**코드 사용**: [L1093](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1093)
```python
if (s_anchor - ego_s) < self.cfg.car_min_s_ahead_m:
    continue
```

**`car_min_forward_x_m` 와의 차이**:
- `car_min_forward_x_m` = base_link 직선 x 거리 (0.05m). 카메라 직진 방향
- `car_min_s_ahead_m` = path arc length 거리 (0.15m). 코너에서도 일관됨

코너에서 base_link x 는 작아도 path s 는 클 수 있음 (옆에 있는 차). 두 게이트 모두 통과해야.

**튜닝**:
- ↑ 0.30m+: 매우 가까운 차 무시 → STOP 타이밍 늦음
- ↓ 0.05m: 자기 차 자체 (depth 노이즈) 가 후보에 들 위험

#### 1.6.5 `car_max_projection_distance_m` = 0.5 m

**의미**: detection 의 path 와의 lateral 거리 (`|d_anchor|`) 한계. 0.5m 보다 멀면 차선 밖이라 무시.

**코드 사용**: [L1095-1099](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1095)
```python
if (
    max_proj_dist > 0.0
    and abs(d_anchor) > max_proj_dist
):
    continue
```

**튜닝**:
- BFMC 차선 폭 0.35m, 옆 차선까지 합치면 0.7m 정도 → 0.5m 는 "내 차선 + 약간의 인접 차선" 을 포괄
- ↑ 0.7m+: 옆 차선의 차도 후보에 → 잘못된 lane_change trigger 가능
- ↓ 0.3m: 차선 안에서도 횡방향 흔들리는 차 놓칠 가능성

`car_current_lane_half_width_m` (0.14m) 와의 차이: 이 파라미터는 "후보 진입" 게이트, half_width 는 그 안에서 "blocking 으로 확정" 게이트. 즉 0.5m 는 넓게 후보를 받아들이고 → 0.14m 로 좁게 confirm.

#### 1.6.6 `car_max_range_m` = 1.7 m >>> 안사용하는 방향으로 하고 싶은데? 굳이 있어야하나

**의미**: 차량과 detection 의 직선 거리 (Euclidean range, base_link 기준).

**코드 사용**: [L1112-1114](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1112)
```python
range_m = math.hypot(center_x - ego_xy[0], center_y - ego_xy[1])
if self.cfg.car_max_range_m > 0.0 and range_m > self.cfg.car_max_range_m:
    continue
```

**`car_blocking_s_max_m` (1.3m) 와의 차이**:
- range = 직선 거리 (corner cutting 무시)
- blocking_s_max = path arc length (corner 따라감)

코너 직전에 차가 있으면 path s 는 1.5m 인데 직선 range 는 1.0m 일 수 있음. 둘 다 통과해야.

**튜닝**:
- ↑ 2.5m+: 멀리 있는 차도 후보 → false positive 위험 + depth 정확도 떨어짐
- ↓ 1.0m: 너무 가까이 와서야 잡힘 → STOP 거리 부족

depth 카메라 (D455f) 의 신뢰 거리 (보통 ~3m, 그 이상은 변동 큼) 와 일치하게 1.7m 정도로 튜닝.

##### 사용자 의견 검토 — "안 쓰는 방향으로 가고 싶은데? 굳이 있어야 하나?"

**시나리오별 분석**:

| 시나리오 | range (직선) | path s | ① `car_max_range_m`=1.7 | ② `car_blocking_s_max_m`=1.3 |
|---------|-------------|--------|---------|---------|
| A. 직선, 차 1m 앞 | 1.0 | 1.0 | 통과 | 통과 (동일) |
| B. 코너 진입 (직진 너머에 path 휨) | 1.5 | 2.0 | 통과 | **차단** — ② 가 더 강함 |
| C. 코너 직전 (차가 코너 안쪽) | 0.8 | 1.5 | 통과 | **차단** — ② 가 더 강함 |
| D. closed loop nearest 점프 | 0.5 | 0.05 | 통과 | 차단 (`car_min_s_ahead_m=0.15`) + `car_projection_use_path_order=true` 가 추가 차단 |
| E. 옆 차선 객체 | 1.0 | 1.0 | 통과 | 통과 → ③ `car_max_projection_distance_m=0.5` (d) 가 차단 |
| F. depth 노이즈로 멀게 잡힘 | 2.5 | 2.5 | 차단 | 차단 (둘 다) |

**결론**:
- **모든 정상 시나리오에서 ② 가 더 보수적** — ① 단독 차단 케이스 없음
- depth 신뢰성 게이트 역할 (~3m 한계) 은 yolo_fusion 의 `max_depth_m=3.0` 이 1차에서 이미 차단 → ① 의 1.7~3.0m 영역 추가 차단은 path s 게이트가 이미 처리
- loop closure 안전망 역할은 `car_projection_use_path_order=true` (검색 영역을 [-0.20, +6.0] 로 제한) 이 더 정확하게 처리
- 옆 차선 차 차단은 `car_max_projection_distance_m`(0.5), `car_current_lane_half_width_m`(0.14) 가 처리
- **① 은 사실상 dead 게이트** — 설정값 1.7m 안에서 ② 가 항상 먼저 자름

**제거 권고**: ✓ 매우 안전 (사용자 직관 정확)
- **Step 1 (안전)**: yaml `car_max_range_m: 0.0` — 코드 [L1113](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1113) 의 `if self.cfg.car_max_range_m > 0.0 and ...` 분기로 게이트 자동 비활성. **코드 변경 0**, 회귀 발생 시 즉시 복원.
- **Step 2 (코드 정리)**: 회귀 없음 확인 후 yaml 항목 + config.py + L1112-1114 코드 게이트 삭제

**잔여 위험**: 사실상 없음. ② path s + d 게이트들 + yolo_fusion `max_depth_m` 이 모든 시나리오 커버.

#### 1.6.7 `car_blocking_s_max_m` = 1.3 m

**의미**: blocking window 의 끝 s 거리. 차가 path 따라 1.3m 안에 있을 때만 blocking 후보.

**코드 사용**:
- [L917](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L917): `blocking_window_end_s = ego_s + car_blocking_s_max_m`
- [L1131-1132](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1131): `if s_center > blocking_window_end_s: continue`
- [L1151-1155](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1151): blocking_candidate 판정에 `s_center <= blocking_window_end_s` 사용

**Window 정의**:
```
blocking_window = [ego_s + car_min_s_ahead_m, ego_s + car_blocking_s_max_m]
                = [ego_s + 0.15, ego_s + 1.3]
```
즉 차량 앞 0.15~1.3m 영역.

**튜닝**:
- ↑ 2.0m+: 멀리서부터 미리 lane_change → 부드러운 동작, but 추월 결정 너무 일찍
- ↓ 0.8m: 가까이 와서야 lane_change → 충돌 위험 증가, 반응 시간 부족

**`car_max_range_m` 와 중복?**: 둘 다 거리 게이트지만 하나는 path-aware (s) 다른 하나는 raw (range). 코너 + 직선 모두에서 합리적 동작 보장 위해 둘 다 사용.

#### 1.6.8 `car_current_lane_half_width_m` = 0.14 m

**의미**: "현재 차선" 의 half width. 차량 detection 의 d 값이 이 안에 들어와야 in_current_lane=true.

**코드 사용**: [L1133-1138](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1133)
```python
in_current_lane = point_in_lane_band(
    d_for_lane,
    0.0,                                                          # band center
    lane_half + (lane_hyst if prev_in_current_lane else 0.0),    # half_width
    overlap_margin,                                               # car_width_overlap_margin_m
)
```

**lane_width_m (0.35) 와의 관계**:
- lane_width = 0.35 (전체 차선 폭)
- car_current_lane_half_width = 0.14 (실제 차가 차지할 가운데 영역만)

차선 폭 절반 = 0.175m 인데 0.14 로 더 좁게 잡은 이유: depth/projection 노이즈로 차의 d 값이 ±2~3cm 흔들려도 인접 차선과의 모호 영역을 만들지 않으려고. **inner band** 개념.

**튜닝**:
- ↑ 0.18 (lane_width/2): 차선 안 어디 있든 잡힘. 단 인접 차선 차가 lateral noise 로 잠깐 들어오면 false trigger
- ↓ 0.10: 차가 차선 가운데 정확히 있어야 잡힘. lane_change 필요한데 trigger 안 되는 false negative

`car_lane_hysteresis_m` (0.01) 가 prev frame 에서 in_current_lane=true 였으면 추가로 1cm 더 허용 → 경계에서 toggle 방지.

#### 1.6.9 `car_lane_hysteresis_m` = 0.01 m

**의미**: 차선 안/밖 판정의 hysteresis. 직전 frame 에서 in_current_lane=true 였으면 이번 frame 의 half_width 한계를 1cm 더 넓힘.

**코드 사용**: [L1136](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1136)
```python
in_current_lane = point_in_lane_band(
    d_for_lane,
    0.0,
    lane_half + (lane_hyst if prev_in_current_lane else 0.0),  # ← 여기
    overlap_margin,
)
```

**의도**: 차의 d 값이 0.14m 경계 근처에서 흔들리면 매 frame in_current_lane 이 toggle → blocking_confirmed 깨짐 → state.lane_change_needed flicker. 1cm hysteresis 로 toggling 방지.

**튜닝**: 보통 0.01~0.03m. 너무 크면 (0.05+) 한 번 in_current_lane 진입한 후 차가 차선 밖으로 가도 한참 in 으로 남음 → false blocking.

**현재 코드 주석** ([L1116-1123](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1116)): "Point-ROI Trigger" 모드에선 `prev_in_current_lane=False`, `lane_hyst=0.0` 으로 hysteresis 비활성. 즉 매 frame 독립 판정. 이는 ID 매칭 없이 점-ROI 만으로 즉시 confirmed 처리하는 모드라 hysteresis 가 의미 없음. **현재 정상 코드 경로에서 이 파라미터는 실효적으로 dead** — 다만 코드가 남겨둔 형태로, Phase 1 tracker (per-track 동작) 에선 활성화될 수 있음.

#### 1.6.10 `car_blocking_confirm_frames` = 1

**의미**: blocking 으로 확정하기 위해 연속 frame 수.

**코드 사용**: [state_tracker.py:267-269](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L267)
```python
blocking_confirmed = st.front_blocking_count >= max(
    1, cfg.car_blocking_confirm_frames
)
```

apply_hits 안에서 `front_blocking_count` 를 매 frame 갱신 (active 면 ++, inactive 면 0 또는 hold).

**값=1 의 의미**: 한 frame 만 잡혀도 즉시 blocking_confirmed → state.lane_change_needed=true → patch trigger. 즉 **detection 즉시 반응**.

**왜 1 인가**:
- 코드 코멘트 ([L1116](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1116)) "Point-ROI Trigger: ID 매칭/프레임 카운트 없이 즉시 confirmed"
- BFMC 환경에서 차량 등장은 명확하고 yolo confidence 충분 → confirm 1 frame 으로 충분
- `blocking_count_hold_sec`(0.4s) 가 detection miss 흡수 → 1 frame 이라도 안정적

**튜닝**:
- ↑ 3~5: false trigger 줄지만 STOP 늦어짐 (detection 3프레임 = 100~300ms 지연)
- 1: 가장 빠른 반응

config.py default 는 3 인데 sim yaml 에서 1 로 override 한 것은 BFMC 트랙 환경에 맞게 **즉시 반응** 우선시한 결정.

#### 1.6.11 `car_projection_use_path_order` (bool=true)

**의미**: detection 을 path 에 투영할 때 **path 진행 순서를 보존**하는 검색 사용. 차량 ego_seg 부근의 좁은 영역만 검색해 loop closure 점프 방지.

**코드 사용**: [L929-942](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L929)
```python
if bool(self.cfg.car_projection_use_path_order) and len(s_list) >= 2:
    # path order 보존 영역 검색
    backtrack_m = max(0.0, float(self.cfg.car_projection_backtrack_m))  # 0.20
    forward_m = ...
        float(self.cfg.car_projection_forward_m),                       # 6.00
        float(self.cfg.car_blocking_s_max_m) + float(self.cfg.car_box_length_m),
    ...
```

**왜 필요한가**: BFMC 트랙은 closed loop 라 path 의 시작점과 끝점이 공간상 가까울 수 있음. detection 의 (x,y) 를 path 전체에서 nearest 검색하면 잘못된 segment (loop closure 끝쪽) 로 점프할 수 있음. 차량 현재 ego_seg 기준 [-backtrack, +forward] 영역만 검색해 차단.

`car_projection_backtrack_m` = 0.20 + `car_projection_forward_m` = 6.00 이 검색 윈도우의 양쪽 길이.

**튜닝**:
- false: 전체 path 검색 (단순하지만 closed loop 위험)
- true (권고): 안전성 보장
- backtrack 0.20: 차량이 경로 약간 뒤에 있을 때도 (jitter) 잡음
- forward 6.00: 1.3m blocking_s_max + box length + 여유. 6m 면 충분

#### 1.6.12 `car_projection_backtrack_m` = 0.20 m

§1.6.11 의 한쪽 길이. detection 이 차량보다 약간 뒤에 잡혀도 (depth jitter, occlusion 등) 안전하게 검색. 0.20m 면 차 box length 절반 정도.

#### 1.6.13 `car_projection_forward_m` = 6.00 m

§1.6.11 의 다른 한쪽. 차량 앞 6m 까지의 path segment 에서 검색. `car_blocking_s_max_m`(1.3) + box 여유보다 훨씬 넉넉. 코너 / curve 에서 detection 의 s 가 실제보다 일시적으로 크게 추정될 수 있어 여유분 확보.

**튜닝**:
- ↑ 10m+: 매우 멀리까지 검색 → 대부분 의미 없음 (어차피 car_blocking_s_max 게이트로 잘림)
- ↓ 2m: 검색 범위 부족해 detection 누락 위험

기본값 충분.

#### 1.6.14 yaml 에 없지만 코드에 있는 관련 파라미터

config.py 에 default 로 정의됐지만 sim yaml 에 명시 안 된 것들 — yaml 미설정 시 코드 default 사용:

| Parameter | Code default | 코드 사용 | 의미 |
|-----------|--------------|----------|------|
| `car_box_length_m` | 0.40 | [L1125](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1125), patch length 추정에도 사용 | 차량 길이 (default, detection bbox 가 없을 때) |
| `car_box_width_m` | 0.20 | [L1126](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1126), `_publish_locked_obstacle_state` 에서 width_est 로 사용 | 차량 폭 |
| `car_box_height_m` | 0.18 | [L906](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L906), marker z 중심 | 차량 높이 |
| `car_stop_s_max_m` | code default 0.80, **lab yaml 0.6** (sim yaml 미설정 → default 사용) | [L1161](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1161), [state_tracker.py L437-456](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L437) | blocking 차가 이 거리 이내일 때만 `stop_candidate=true` → zone 밖에서 실제 STOP 트리거. **2026-04-28 이후 active gate** (이전엔 dead field로 `car_blocking_s_max_m`만으로 STOP했음) |
| `car_width_overlap_margin_m` | 0.02 | [L908, L1219](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L908) | lane band overlap 판정 마진 (lane_half + 이만큼 까지 in_lane) |
| `car_min_lane_overlap_m` | 0.10 | locked_obstacle_state 발행 시 [L1986](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1986) | 차 box 가 lane band 와 최소 이만큼 겹쳐야 in_lane 으로 보고 |
| `car_d_lpf_alpha` | 0.35 | (Phase 1 tracker 모드) | d 값 LPF 계수 (현재 Point-ROI 모드에서 dead) |
| `car_d_outlier_jump_m` | 0.18 | (Phase 1 tracker) | d 점프 outlier threshold |
| `car_d_outlier_hold_sec` | 0.20 | (Phase 1 tracker) | outlier 상태 hold |
| `car_track_timeout_sec` | 0.40 | (Phase 1 tracker) | track 메시지 stale 기준 |
| `car_track_match_distance_m` | 0.45 | (Phase 1 tracker) | internal track 매칭 거리 |
| `rear_anchor_shift_ratio` | 0.5 | grep 결과 사용처 0 (dead) | 코드에 미사용 |

#### 1.6.15 게이트 통과 단계 정리 (frame 1개 detection 당)

| # | 게이트 | 파라미터 | fail 시 |
|---|------|----------|---------|
| ① | yolo class | `car_class_id=12` | `continue` (다른 class 는 무시) |
| ② | confidence | `car_min_score=0.6` | `continue` |
| ③ | base_link 앞쪽 | `car_require_forward_detection`, `car_min_forward_x_m=0.05` | `continue` |
| ④ | path projection 성공 | `car_projection_use_path_order`, `car_projection_backtrack_m=0.20`, `car_projection_forward_m=6.0` | `continue` (path-frenet 변환 실패) |
| ⑤ | path 앞쪽 | `car_min_s_ahead_m=0.15` | `continue` |
| ⑥ | path 횡방향 거리 | `car_max_projection_distance_m=0.5` | `continue` |
| ⑦ | 직선 거리 | `car_max_range_m=1.7` | `continue` |
| ⑧ | blocking window 안 | `car_blocking_s_max_m=1.3` | `continue` |
| ⑨ | lane band overlap | `car_current_lane_half_width_m=0.14`, `car_lane_hysteresis_m=0.01`, `car_width_overlap_margin_m=0.02` | `blocking_candidate=False` (후보엔 들어가지만 best 아님) |
| ⑩ | stop window | `car_stop_s_max_m` (lab=0.6, sim=0.80) | `stop_candidate=False` → zone 밖이라도 STOP 안 걸림 (CRUISE 유지). zone 안에서는 lane_change 분기가 우선이라 영향 없음 |
| ⑪ | confirm frames (state) | `car_blocking_confirm_frames=1` | `blocking_confirmed=False` |

⑨까지 통과 → `VehicleObstacle` 객체로 `_latest_car_obstacles` 에 추가
⑨ + best key (가장 가까운 / d 작은 / score 높은) → `_latest_blocking_vehicle`
⑩ 통과 → `stop_candidate=True` → `state.locked_stop_candidate=True` → zone 밖이면 STOP. ⑩ 미통과 시 (0.6m ~ 1.2m 사이) zone 밖에서 CRUISE 유지
⑪ 통과 + zone_trigger_ready → `state.lane_change_needed=True` → lock + lane_change

**거동 매트릭스 (zone 밖, `blocking_vehicle_stop_outside_zone_enabled=true`)**:

| 차량 거리 | ⑧ blocking window | ⑩ stop window | longitudinal | lateral |
|---|---|---|---|---|
| > 1.2m (lab) / 1.3m (sim) | fail | — | CRUISE | KEEP_LANE |
| 0.6 ~ 1.2m (lab) / 0.8 ~ 1.3m (sim) | pass → locked_obstacle_active=True | **fail** | **CRUISE** (변화점) | KEEP_LANE |
| ≤ 0.6m (lab) / ≤ 0.8m (sim) | pass | **pass** → locked_stop_candidate=True | **STOP** | KEEP_LANE |

#### 1.6.16 튜닝 전략 요약

| 목표 | 권장 변경 |
|------|----------|
| **STOP/추월 더 빨리** | `car_min_s_ahead_m` ↓ 0.10, `car_blocking_confirm_frames` 그대로 1, `car_min_score` ↓ 0.5 |
| **False positive 줄이기** | `car_min_score` ↑ 0.7, `car_blocking_confirm_frames` ↑ 2~3, `car_current_lane_half_width_m` ↓ 0.12 |
| **인접 차선 노이즈 차단** | `car_max_projection_distance_m` ↓ 0.4, `car_current_lane_half_width_m` ↓ 0.12 |
| **코너에서 차량 놓치는 문제** | `car_max_range_m` ↑ 2.0, `car_projection_forward_m` ↑ 8.0 |
| **lane_change 진동 (toggling)** | `car_lane_hysteresis_m` ↑ 0.03, `blocking_count_hold_sec` ↑ 0.6 |
| **zone 밖 STOP 거리 조정** | `car_stop_s_max_m` (lab=0.6) 변경. 너무 멀리서 정지하면 ↓, 너무 가까이 가서 정지하면 ↑. blocking window(`car_blocking_s_max_m`)보다 작아야 함 (validator 강제) |
| **0.6m 경계 STOP↔CRUISE 진동** | 1차: `obstacle_hold_sec` ↑로 흡수. 안 되면 `car_stop_s_max_m`을 enter/exit로 분리 (후속 patch 후보) |

#### 1.6.17 단순화 — 중복 게이트 제거 검토 종합

§1.6.3 (`car_min_forward_x_m`) 와 §1.6.6 (`car_max_range_m`) 의 분석을 종합하면 두 파라미터 모두 **다른 게이트와 의미적 중복** 이고, **모든 정상 시나리오에서 더 강한 게이트가 먼저 차단** 함. 단순화 가치가 있음.

| 파라미터 | 중복 대응 게이트 | 단독 차단 시나리오 | 제거 위험도 | 부작용 |
|----------|-----------------|--------------------|-------------|--------|
| `car_require_forward_detection` + `car_min_forward_x_m`=0.05 | `car_min_s_ahead_m`=0.15 (path s) + yolo_fusion `min_base_x_m`=0.15 | 곡선에서 **false reject** 가 오히려 발생 | 낮음 | 시나리오 D (자기 차 noise) — 단 yolo `min_base_x_m` 이 이미 더 보수적 |
| `car_max_range_m`=1.7 | `car_blocking_s_max_m`=1.3 (path s) + yolo_fusion `max_depth_m`=3.0 | 사실상 없음 (모든 시나리오에서 ② 가 먼저 차단) | 매우 낮음 | 사실상 없음 |

**제거 단계 권고**:

| Step | 변경 | 코드 변경 | 검증 |
|------|------|----------|------|
| 1 | yaml `car_require_forward_detection: false`, `car_max_range_m: 0.0` | 0 (분기 자동 비활성) | sim 1회 주행, lane_change 정상 trigger 확인 |
| 2 (Step 1 회귀 없음 후) | yaml + config.py + obstacle_roi_filter.py L1068-1073, L1112-1114 코드 게이트 삭제 | 약 10 LoC 삭제 | 동일 |

**Step 1 + 2 후의 게이트 그래프 (간소화 결과)**:
```
yolo det → ① class id → ② score
         → ③ path projection 성공 (← car_projection_use_path_order)
         → ④ s 앞 (car_min_s_ahead_m)
         → ⑤ d 거리 (car_max_projection_distance_m)
         → ⑥ blocking window 안 (car_blocking_s_max_m)        ← lane_change 트리거 거리
         → ⑦ lane band overlap (car_current_lane_half_width_m)
         → ⑧ stop window (car_stop_s_max_m)                    ← zone 밖 STOP 트리거 거리 (active gate)
         → ⑨ confirm frames (car_blocking_confirm_frames)
```

11 단계 → **9 단계**. 모든 게이트가 **path-frenet 기반** 으로 일관 (base_link 직선 게이트 제거 — projection 후 단일 좌표계로 통일). 의미적으로 더 깔끔하고 곡선/코너에서의 false reject 위험도 제거.

> ⑥과 ⑧이 **별도 책임**임에 주의: ⑥은 lane_change(blocking_confirmed) 트리거, ⑧은 zone 밖 STOP 트리거. 2026-04-28 이전엔 ⑧이 dead였고 zone 밖 STOP은 ⑥ 게이트만으로 결정돼 1.2m에서 정지했음.

**검증 항목** (Step 1 진행 시):
- [ ] sim 1회 주행 — lane_change 정상 trigger (회귀 0)
- [ ] 자기 차 false detection 없음 — 있으면 yolo 단계 mask region 추가 권고
- [ ] 직선 / 곡선 / 코너 진입 / 코너 직후 4개 case 에서 차 정지 거리 동일

> **실행 시점은 사용자 결정**. 본 문서는 분석/검토만 반영, 코드/yaml 변경 미적용.

### 1.7 Confirmation / Holding

| Parameter | Default | 의미 |
|-----------|---------|------|
| `stop_confirm_frames` | 1 | stop sign 확정 frame 수 |
| `crosswalk_confirm_frames` | 1 | crosswalk 확정 frame 수 |
| `lane_change_max_hold_sec` | 2.0 s | lane_change_needed 의 hold 시간 |
| `mission_event_hold_sec` | 0.5 s | mission event code 유지 |
| `stop_hold_sec` | 3.0 s | stop sign 정지 유지 시간 |
| `stop_cooldown_sec` | 4.0 s | stop sign 재트리거 쿨다운 |
| `crosswalk_max_hold_sec` | 5.0 s | crosswalk active 최대 유지 |
| `pedestrian_hold_sec` | 2.0 s | path_stop (보행자) 감지 후 STOP 최소 유지 |
| `blocking_count_hold_sec` | 0.40 s | front_blocking_count 보존 시간 (detection miss 흡수) |
| `obstacle_hold_sec` | 4.0 s | locked_obstacle 감지 miss 시 hold (Point-ROI Trigger) |
| `blocking_suppress_after_lane_change_sec` | 8.0 s | lane_change 후 blocking 판정 억제 시간 |

### 1.8 Locked obstacle / Lock lifecycle

| Parameter | Default | 의미 |
|-----------|---------|------|
| `blocking_vehicle_stop_outside_zone_enabled` | true | zone 밖에서 blocking + `stop_candidate=True`(=`car_stop_s_max_m` 안쪽)일 때 STOP. 단순히 blocking window 안이라고 STOP하지 않음 (2026-04-28 이후 거동) |
| `locked_obstacle_candidate_s_max` | 1.0 m | lock 후보의 s 거리 상한 |
| `original_lane_clear_confirm_frames` | 3 | 원래 차선이 비었다고 확인할 frame 수 |
| `original_lane_forward_check_s_min` / `_s_max` | 0.05 / 1.1 m | 원래 차선 비어있는지 확인할 forward 영역 |

### 1.9 Highway / Traffic light / Speeds

| Parameter | Default | 의미 |
|-----------|---------|------|
| `lights_stop_enabled` | true | 신호등 정지 enable |
| `traffic_light_stop_colors` | `[0, 1]` | red, yellow 정지 |
| `cruise_target_speed` | 35.0 cm/s | cruise 목표 속도 |
| `crosswalk_target_speed` | 20.0 cm/s | 횡단보도 통과 속도 |
| `highway_target_speed` | 45.0 cm/s | highway 모드 속도 |

**2026-04-30 — Highway zone fallback 추가**: highway_mode 전환은 이제 두 source 의 OR.
- 표지판 hit (`highway_enter_class_ids`/`highway_exit_class_ids`) — 즉시 반응 (기존)
- `/in_highway_zone` Bool topic 의 rising/falling edge — path 기반 fallback (신규).
  - global_planning 의 `PathProgressTracker` 가 차량의 nearest path index 가 yaml `highway_node_ranges` 안일 때 true.
  - 표지판 enter 를 못 잡아도 zone 진입 시 자동 ON, exit 를 못 잡아도 zone 이탈 시 자동 OFF.
  - `highway_node_ranges: ""` 또는 Bool topic stale 일 때는 zone fallback 비활성 → 표지판 단독 동작 (기존과 동일).
- 자세한 분기 로직: §5.10 step 13.

### 1.10 Parking sign

| Parameter | Default | 의미 |
|-----------|---------|------|
| `parking_sign_confirm_frames` | 1 | confirm frames |
| `parking_sign_rearm_on_miss` | false | miss 시 rearm 여부 (false = oneshot) |

### 1.11 Detection event publishing

| Parameter | Default | 의미 |
|-----------|---------|------|
| `detection_event_cooldown_sec` | 6.0 s | 같은 위치 event 재발행 쿨다운 |
| `detection_event_pos_quant_m` | 0.12 m | event 위치 quantization (cooldown 비교용) |
| `detection_event_neighbor_cells` | 1 | quantize 인접 셀 검사 범위 |

### 1.12 Markers / History

| Parameter | Default | 의미 |
|-----------|---------|------|
| `publish_locked_obstacle_markers` | true | locked obstacle 마커 발행 |
| `persist_locked_obstacle_history` | true | 지나간 locked 마커 RViz 에 누적 표시 |
| `locked_obstacle_history_max_markers` | 20 | history 최대 개수 |
| `locked_marker_use_fixed_box` | true (sim) | locked marker 를 고정 box 로 |
| `locked_marker_box_length_m` / `_width_m` / `_height_m` | 0.37 / 0.20 / 0.18 | 고정 box 크기 |
| `publish_car_blocking_window_markers` | true | blocking window 시각화 |
| `car_blocking_window_lifetime_sec` | 0.40 s | marker 수명 |
| `car_blocking_window_ds` | 0.05 m | marker 점 간격 |
| `car_blocking_window_show_rejected` | true | 거부된 후보도 표시 |

### 1.13 Phase 1 Tracking (실험적, default false)

| Parameter | Default | 의미 |
|-----------|---------|------|
| `use_tracked_objects` | false | true 시 tracking_node 결과 사용. tracker stale 시 fallback |
| `tracked_car_class_id` | 12 | tracking_node 의 car class id |
| `tracked_obj_stale_timeout_sec` | 1.0 s | tracker 메시지 stale 기준 |

### 1.14 Static blocking reference path (옵션)

| Parameter | Default | 의미 |
|-----------|---------|------|
| `control_path_file` | `""` | (옵션) path csv 경로 |
| `control_path_file_frame` | `map` | path csv frame |
| `blocking_reference_path_file` | `""` | static blocking reference path |
| `blocking_reference_path_file_frame` | `map` | |
| `static_blocking_reference_priority` | true | static path 가 토픽보다 우선 |

---

## 2. 핵심 클래스 / dataclass

### 2.1 `ObstacleRoiFilterConfig` (config.py)

[`config.py:9`](src/perception_2/scripts/obstacle_roi_filter/config.py#L9). frozen dataclass, 모든 파라미터 default 정의. `defaults_dict()` → `declare_params(node)` → `load_config(node)` 순서로 ROS param 시스템에 등록·로드.

`validate_config(cfg)` 가 잘못된 값 (음수 길이, s_min >= s_max 등) 검출.

### 2.2 `FilterState` (state_tracker.py:41)

dataclass. obstacle_roi_filter 의 의사결정 상태머신을 한 곳에 집약:

- **count 류**: lane_change_count, front_blocking_count, stop_count, crosswalk_count
- **flag 류**: lane_change_needed, stop_required, crosswalk_required, crosswalk_active, path_obstacle_active, front_blocking_vehicle_active, traffic_light_stop_active, highway_mode 등
- **locked obstacle 류**: locked_obstacle_active, locked_track_id, locked_s_obs, locked_d_obs, locked_x/y/z, locked_yaw, locked_seen_count, locked_confirmed, locked_passed, locked_obstacle_stale, original_lane_*
- **detection 결과**: lane_change_detected, pedestrian_on_path, stop_sign_detected, traffic_light_detected, traffic_light_color, crosswalk_detected, parking_detected, highway_*_detected
- **Zone**: path_in_lane_change_zone, path_state_zone_valid (Bool subscription 결과)
- **Highway zone** (2026-04-30 추가): path_in_highway_zone, path_highway_zone_valid (Bool subscription 결과), `_highway_zone_was_active` (rising/falling edge 감지용 직전 frame 상태). 셋 다 `reset_on_no_path` 에서 False 로 reset
- **Progress**: car_s, _has_car_s
- **Timing**: _lane_change_true_start_ns, _mission_event_*_ns, _stop_active_until_ns, _stop_ignore_until_ns, _stop_hold_reason, _crosswalk_release_s, _crosswalk_active_until_ns, _blocking_confirmed_last_ns

### 2.3 `LongitudinalDecision`, `LateralDecision` (state_tracker.py:27, 35)

frozen dataclass. command + reason + (long) target_speed.

상수:
- `LONGITUDINAL_COMMAND_CRUISE=0`, `_CHANGE=1`, `_STOP=2`
- `LATERAL_COMMAND_KEEP_LANE=0`, `_LANE_CHANGE=1`
- `LONGITUDINAL_REASON_*` (NONE, PEDESTRIAN, STOP_SIGN, TRAFFIC_LIGHT, CROSSWALK, HIGHWAY_PROFILE)
- `LATERAL_REASON_*` (NONE, OBSTACLE)

### 2.4 `StateTracker` (state_tracker.py:108)

`FilterState` 의 wrapper. apply_hits / apply_detection_timeout / apply_lane_change_hold / apply_crosswalk_progress 으로 detection frame 이 state 갱신, build_longitudinal_decision / build_lateral_decision 으로 명령 산출.

### 2.5 `EvaluationResult`, `DetectionEventCandidate` (evaluator.py:20, 27)

`evaluate_detections()` 의 반환 구조체.

### 2.6 `VehicleObstacle` (vehicle_logic.py:11)

차량 detection 의 정규화된 표현 (track_id, s_obs, d_obs, x, y, ... + interval, lane_overlap 정보).

### 2.7 `PathCache` (path_utils.py)

path 의 미리 계산된 캐시:
- 점 시퀀스 + 누적 arc length s
- 각 segment 의 dx, dy, length, hat normal (precomputed)
- frenet projection 가속용

`build_path_cache(path_msg, resample_ds)` 가 nav_msgs::Path → PathCache.

### 2.8 `TrafficLightSelector` (별도 노드)

`/traffic_color` (multi-light) → `/traffic_color_nearest` (가장 가까운 light 색깔) 변환 노드.

---

## 3. obstacle_roi_filter.py (메인 노드) 함수 분석

### 3.1 모듈 헬퍼

#### `stamp_to_ns(stamp)` ([L82](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L82))

ROS Time → nanoseconds 변환.

### 3.2 `ObstacleRoiFilter.__init__()` ([L86-380](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L86))

생성자 단계:
1. `declare_params(self)` → ROS 시스템에 모든 yaml key 선언 (config.py:declare_params)
2. `load_config(self)` → frozen `ObstacleRoiFilterConfig` 로드 + validate
3. cached config 추출 (topic 이름, marker 옵션 등)
4. **runtime state 초기화** (~30 멤버 변수):
   - `_global_path`, `_last_global_ns` — path cache
   - `_latest_tracked_objects`, `_last_tracked_objects_ns` — Phase 1 tracker
   - `_prev_path_size` (-1 = 첫 path) — path 교체 감지 (size 같으면 seed 유지, 다르면 reset)
   - `_last_det_ns` — detection 수신 시각
   - `_last_car_seg`, `_last_progress_car_seg`, `_last_progress_car_s`, `_last_progress_path_sig` — projection seed
   - `_latest_car_obstacles`, `_latest_blocking_vehicle`, `_last_car_obstacles_ns` — vehicle obstacles cache
   - `_vehicle_tracks`, `_next_vehicle_track_id` — internal track ids
   - `_car_blocking_window_debug*` — viz cache
   - `_car_blocking_suppress_until_ns` — lane_change 후 blocking 억제
   - `_prev_lane_change_cmd`, `_lock_requested`, `_lock_request_start_ns` — lock state machine
   - `_locked_obstacle_history` — viz 누적 마커
   - `_static_blocking_reference_loaded`, `_ignore_blocking_reference_topic` — static path mode
   - `_latest_zone_states`, `_last_zone_states_ns` (2026-05-04 통합) — `/zone_states` (`seame_msgs/ZoneStates`) 단일 SSOT 캐시. 5 zone (lane_change/highway/tunnel/fog/ramp) 한 메시지에 묶여 도착 → atomicity. 기존 5개 Bool 토픽별 `_*_zone_bool`, `_last_*_bool_ns` 멤버 6개를 흡수
   - `_zone_event_was_active`, `_zone_event_last_pub_ns` (2026-05-04 추가) — TUNNEL/FOG/RAMP rising edge 추적용 dict (`{"TUNNEL", "FOG", "RAMP"}` 키). chattering 안전망 (`zone_event_min_gap_sec`) 과 함께 동작
   - `_lookahead_state`, `_last_lookahead_state_ns` — (옵션, 현재 dead)
   - `pf_pose`, `_pose_buffer` (deque) — pose buffer (detection stamp sync 용)
   - `_event_last_pub_ns` — quantized event cooldown 캐시 (yolo detection 경로 전용. zone event 는 `_zone_event_last_pub_ns` 별도 사용)
5. `state = StateTracker()` 생성
6. **static blocking reference path** 로드 (옵션). 성공 시 `_global_path` 채움
7. **Subscriber** 생성:
   - blocking reference path (`Path`, transient_local QoS) - 옵션
   - `/zone_states` (`seame_msgs/ZoneStates`, depth=10) — 5 zone 통합 SSOT (2026-05-04). 단일 콜백 `_zone_states_cb` 에서 lane_change/highway 게이트 + tunnel/fog/ramp rising edge 모두 처리. topic 빈 문자열이면 구독 생략 → 모든 zone 비활성
   - `/control/lookahead_state` (옵션, 현재 publisher 없음)
   - `/global_pose` (PoseStamped)
   - `/traffic_color_nearest` (Int32)
   - `/yolo/detections` (Detection3DArray)
   - `/perception/tracked_objects` (옵션, `use_tracked_objects=true` 시)
8. **Publisher** 생성:
   - `longitudinal_cmd_pub` (LongitudinalCommand)
   - `debug_pub` (String, 옵션)
   - `detection_event_pub` (String, 옵션)
   - `locked_obstacle_marker_pub` (MarkerArray, 옵션)
   - `car_blocking_window_marker_pub` (MarkerArray, 옵션)
   - `locked_obstacle_state_pub` (ObstacleState) — global_planning patch 입력
   - `parking_sign_pub` (Bool, TRANSIENT_LOCAL+depth=1, latched)
9. **Timer**: `publish_timer` = `1.0 / publish_rate_hz` (기본 50ms = 20Hz). `_publish_state` 콜백
10. 초기 상태 + 파라미터 진단 로그

### 3.3 Zone (`/zone_states` 통합 메시지) 콜백 — 2026-05-04 통합

기존 5개 Bool 토픽 (`/in_lane_change_zone`, `/in_highway_zone`, `/in_tunnel_zone`, `/in_fog_zone`, `/in_ramp_zone`) 의 5개 콜백 + 5쌍 timeout 변수를 단일 `_zone_states_cb` + 단일 timeout 으로 통합. 책임 분리는 그대로:

- **`in_lane_change_zone`, `in_highway_zone`** → 본 노드의 *의사결정 게이트* (state_tracker 의 `path_in_*_zone` 필드로 흘러가 lane_change trigger / highway_mode 판정)
- **`in_tunnel_zone`, `in_fog_zone`, `in_ramp_zone`** → rising edge 시 `/obstacle_roi/event_xy` 에 String 1회 변환 (publish-only relay)

#### `_zone_states_cb(msg: ZoneStates)`

콜백 본체. 매 메시지 수신 시:
1. `_latest_zone_states = msg`, `_last_zone_states_ns = now_ns` 갱신 (lane_change/highway status 헬퍼가 읽을 source)
2. `_eval_zone_event_in_msg("TUNNEL", msg.in_tunnel_zone, now_ns)` 등 3 zone 의 rising edge 즉시 평가

#### `_zone_states_status(now_ns) → (msg_or_None, valid)`

`/zone_states` 의 freshness 체크. 미수신/stale → `(None, False)`. 정상 → `(self._latest_zone_states, True)`. **단일 timeout (`zone_states_timeout_sec`) 으로 5 zone 모두 커버** — 메시지 단위 atomic 이라 zone 별 timeout 분리 불필요.

#### `_path_lane_change_zone_status(now_ns) → (in_zone, valid)`

`_zone_states_status` 호출 후 `msg.in_lane_change_zone` 반환. 호출부 ([obstacle_roi_filter.py:2134, 2454](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L2134)) 의 인터페이스 무변경. `set_path_lane_change_zone()` 갱신은 timer + detection callback 둘 다 (기존 패턴 유지).

#### `_path_highway_zone_status(now_ns) → (in_highway_zone, valid)`

동일 패턴, `msg.in_highway_zone` 반환. state_tracker 의 highway_mode rising/falling edge 입력으로 사용 ([state_tracker.py:380-394](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L380-L394)).

#### `_eval_zone_event_in_msg(zone_name, is_active, now_ns)` (2026-05-04, `_eval_zone_event` 후속)

rising edge 검출 + min_gap 안전망. 입력이 zone_name + value pair (개별 stale 검사 불필요 — 메시지 단위 valid 검사는 `_zone_states_status` 가 함):
1. `was = _zone_event_was_active[zone_name]`
2. `is_active and not was` (False→True 전이) 면 `min_gap_ns` 안의 재발행 chatter 로 간주 → skip, 아니면 `_publish_zone_event` 호출
3. `_zone_event_was_active[zone_name] = is_active` 갱신

#### `_publish_zone_event(zone_name, now_ns)`

String 발행 본체. 무변경 (5 Bool 시절과 동일):
- 가드: `detection_event_pub` None / subscription_count 0 / `pf_pose` None → skip (warn 로그 throttle)
- 형식: `f"{zone_name},{px:.3f},{py:.3f}"` — 기존 표지판 이벤트와 동일 포맷. `CUSTOM_CLASS_NAMES` 미접촉 (yolo class_id 충돌 회피, class 이름만 직접 박음)
- 발행 후 `_zone_event_last_pub_ns[zone_name] = now_ns` + INFO 로그

엣지 케이스:
- **노드 시작 시 이미 zone 안**: `_zone_event_was_active` False 초기화 → 첫 True 가 rising edge → 1회 발행 (정상 인지)
- **`/zone_states` publisher 재시작**: stale 동안 `_zone_event_was_active` 보존 (rising edge 평가 skip), 재개 시 진짜 전이만 발행
- **재진입**: zone 나갔다 다시 들어오면 `was=False` 라 다시 1회 발행 (정상)
- **빈 yaml `zone_states_topic`**: 구독 자체 skip → lane_change/highway 게이트 + tunnel/fog/ramp event 모두 영구 비활성

#### 제거된 함수 (2026-05-04 통합)

- ~~`_lane_change_zone_bool_cb`, `_highway_zone_bool_cb`, `_zone_event_bool_cb`~~ — `_zone_states_cb` 1개로 흡수
- ~~`_zone_event_status` (zone_name 별 timeout 검사)~~ — `_zone_states_status` (메시지 단위 단일 timeout) 으로 대체
- ~~`_eval_zone_event` (zone_name → 내부 dict 조회)~~ — `_eval_zone_event_in_msg` (메시지에서 직접 value 받기) 로 대체

### 3.4 Control lookahead reference (옵션, 현재 dead)

#### `_control_lookahead_state_cb(msg)` ([L399](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L399))

#### `_build_pose_from_xy_yaw(x, y, yaw)` ([L403](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L403))

#### `_resolve_control_lookahead_reference(now_ns)` ([L415](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L415))

control_lookahead_state 가 fresh 면 그 pose + car_s 를 progress reference 로 사용. 현재 publisher 없어 항상 None 반환.

### 3.5 Lane change suppression

#### `_start_car_blocking_suppression(now_ns, reason)` ([L461](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L461))

lane_change 명령 발생 후 `blocking_suppress_after_lane_change_sec` (8s) 동안 다음 blocking 후보 무시.

#### `_is_car_blocking_suppressed(now_ns)` ([L476](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L476))

### 3.6 Locked obstacle state machine

#### `_clear_locked_obstacle_state(reason)` ([L484](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L484))

state.clear_locked_obstacle 호출 + lock_requested flag clear + log.

#### `_request_locked_obstacle(now_ns, reason)` ([L496](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L496))

차 한 대를 lock 대상으로 마크 (still candidate, 아직 confirmed 아님).

### 3.7 Pose / sync

#### `_pf_pose_cb(msg)` ([L506](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L506))

`/global_pose` 수신. `pf_pose = msg`. `_push_pose_sample` 호출.

#### `_push_pose_sample(msg)` ([L710](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L710))

pose buffer 에 (timestamp, pose) 추가. `pose_buffer_sec` 보다 오래된 것 제거.

#### `_resolve_pose_for_stamp(stamp)` ([L721](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L721))

detection stamp 에 가장 가까운 pose 찾아 반환 (`pose_sync_tolerance_sec` 안). 못 찾으면 None.

→ detection 이 캡처된 시각의 차량 위치를 사용해 frenet projection 정확도 확보.

### 3.8 Tracked objects (Phase 1, 옵션)

#### `_tracked_objects_cb(msg)` ([L510](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L510))

`/perception/tracked_objects` 수신.

#### `_tracked_obj_fresh(now_ns)` ([L515](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L515))

tracker 메시지 freshness 체크.

#### `_tracked_blocking_vehicle(path_cache, pose_for_path, now_ns)` ([L523](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L523))

tracker 결과를 VehicleObstacle 로 변환해 blocking 후보 판정. legacy `_extract_vehicle_obstacles` 와 평행 경로.

### 3.9 Traffic color

#### `_traffic_color_cb(msg: Int32)` ([L742](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L742))

`/traffic_color_nearest` 수신 → `state.set_traffic_light_color(int)`.

### 3.10 Path 입력

#### `_global_path_cb(msg: Path)` ([L752](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L752))

`/control_path` (또는 `blocking_reference_path_topic`) 수신 → `build_path_cache(msg, resample_ds)` → `_global_path` 갱신.

`_prev_path_size` 와 비교해 size 변경 시 progress seed (`_last_progress_*`) 모두 reset. 같으면 유지 (patch on/off 같은 같은 size 교체에서 ROI 연속성 보존).

#### `_get_blocking_reference_path()` ([L790](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L790))

`_global_path` 반환.

#### `_get_progress_path(reference_path)` ([L795](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L795))

near_path_enabled=true 면 `_build_projection_path` 로 차량 부근만 잘라낸 path 반환. 아니면 전체.

#### `_path_signature(path_cache)` ([L799](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L799))

path 의 첫/끝 점 + size 로 unique signature. progress seed reset 판단용.

#### `_reset_progress_tracking()` ([L825](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L825))

progress seed 모두 None 으로.

#### `_build_projection_path(base_path, ego_s)` ([L830](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L830))

차량 ego_s 기준 `[ego_s - near_path_backtrack_m, ego_s + near_path_forward_m]` 영역만 잘라 PathCache 재구성. 너무 짧으면 전체 path 반환.

### 3.11 Vehicle obstacle 추출 (legacy)

#### `_clear_vehicle_obstacles()` ([L871](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L871))

#### `_extract_vehicle_obstacles(...)` ([L878-1245](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L878))

매우 큰 핵심 함수 (~370 LoC). yolo detection 중 `car_class_id` 의 후보들을 path-frenet 좌표로 투영, lane band overlap 으로 blocking 여부 판단:

1. detection 마다 `extract_class_id_and_score` → score >= car_min_score 통과
2. `project_detection_to_path` → (s_obs, d_obs)
3. forward / range / projection_distance 검사
4. 차량 length/width 추정 (bbox 기반 또는 default)
5. `overlaps_lane_band` (vehicle_logic.py) 로 차선 안에 박스가 들어오는지
6. tangent yaw + lateral hysteresis (low-pass d) 적용
7. internal track id 매칭 (`_vehicle_tracks` 와 distance 비교 — `car_track_match_distance_m`)
8. `VehicleObstacle` 리스트 생성 + `_latest_blocking_vehicle` 결정

### 3.12 Lock lifecycle

#### `_car_obstacles_fresh(now_ns)` ([L1246](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1246))

`_last_car_obstacles_ns` 가 `car_track_timeout_sec` 안인지.

#### `_lock_request_alive(now_ns)` ([L1256](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1256))

`lock_on_start_timeout_sec` 안에 lock_request 가 있는지.

#### `_select_lock_candidate(ego_s, now_ns)` ([L1267](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1267))

`_latest_car_obstacles` 중 lock 대상 후보 선정 (s_obs <= locked_obstacle_candidate_s_max).

#### `_find_locked_obstacle(track_id, now_ns)` ([L1306](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1306))

state.locked_track_id 매칭되는 obstacle 다시 찾기 (frame 별).

#### `_update_original_lane_clear(now_ns)` ([L1314](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1314))

원래 차선이 비었는지 (lane change 종료 trigger 판단). `original_lane_forward_check_s_min/max` 영역 안에 obstacle 없으면 clear count++.

#### `_apply_obstacle_trigger(now_ns)` ([L1345](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1345))

매 frame 호출. lock state machine 의 main:
- `lane_change_trigger_ready` AND `_latest_blocking_vehicle` AND not suppressed → lock 후보 선정/갱신
- locked 상태에서 obstacle stale (`obstacle_hold_sec` 초과) → state.locked_obstacle_stale=True
- `lane_change_needed=False` AND `original_lane_clear` 충분 → unlock

### 3.13 Marker / Visualization

#### `_status_frame_id()` ([L1399](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1399))

#### `_record_locked_obstacle_history(obstacle, now_ns)` ([L1404](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1404))

지나간 locked obstacle 위치 기록 (history list).

#### `_publish_locked_obstacle_markers(stamp)` ([L1426-1605](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1426))

locked obstacle 의 fixed/dynamic box marker + history marker MarkerArray 발행.

#### `_marker_point(x, y, z=0.03)`, `_apply_marker_lifetime(marker, sec)` (헬퍼)

#### `_sd_to_xy(path_cache, s, d)` ([L1619](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1619))

frenet (s, d) → world (x, y) 역변환.

#### `_car_blocking_reason(...)` ([L1631](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1631))

blocking 후보가 거부된 이유 기록 (디버깅).

#### `_publish_car_blocking_window_markers(stamp, now_ns)` ([L1647-1956](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1647))

car blocking window (s_min ~ blocking_s_max) 의 path 점 시각화. 거부된 후보도 옵션으로 표시.

### 3.14 Locked obstacle state 발행

#### `_publish_locked_obstacle_state(stamp)` ([L1957-2028](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1957))

`/planning/locked_obstacle_state` (`seame_msgs/ObstacleState`) 발행. global_planning 의 in-process patch 입력. track_id, s_obs, d_obs, x, y, length_est, width_est, blocking_candidate, locked_passed 등.

### 3.15 Detection event 발행 (mission triggers)

#### `_quantize_position(value)` ([L2029](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L2029))

`detection_event_pos_quant_m` 격자 좌표.

#### `_publish_roi_events(result, now_ns, pose)` ([L2035](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L2035))

evaluate_detections 의 event_candidates 를 quantize → cooldown 거른 후 `/obstacle_roi/event_xy` (String JSON) 발행.

### 3.16 Detection callback (main)

#### `_detections_cb(msg: Detection3DArray)` ([L2099-2413](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L2099))

매 yolo detection 수신 시 호출. ~315 LoC. **이 함수가 frame 단위 처리의 중심**.

순서:
1. `now_ns = clock.now()`, `_last_det_ns = now_ns`
2. **Zone 갱신** (timer 의 stale 값 race 방지): `_path_lane_change_zone_status` → `state.set_path_lane_change_zone`
3. detections list + pose sync (`_resolve_pose_for_stamp` ; 실패 시 self.pf_pose fallback)
4. lookahead reference 시도 (use_control_lookahead_reference=true 시; 보통 None)
5. `path = _get_blocking_reference_path()`. None 이면 warn + reset + return
6. `pose_for_path` None 이면 warn + reset + return
7. **`evaluate_detections(detections, path, pose_for_path, cfg, last_car_seg, CUSTOM_CLASS_NAMES, collect_debug)`** 호출
   - 반환: `EvaluationResult` (lane_change_hit, stop_sign_hit, traffic_light_hit, crosswalk_hit, park_hit, highway_*, path_obstacle_hit, car_s, last_car_seg, crosswalk_release_s, crosswalk_points, event_candidates, debug)
8. progress path / progress_car_s / progress_ego_seg 결정 (use_path_roi=true 시 near_path 사용)
9. progress regression 검사: 후퇴 > `progress_regression_reset_m` 면 full reproj
10. **`_extract_vehicle_obstacles`** (legacy) 또는 **`_tracked_blocking_vehicle`** (Phase 1) 호출 → `_latest_car_obstacles`, `_latest_blocking_vehicle` 갱신
11. **`state.apply_hits(hits, now_ns, cfg, ...)`** — count/flag 갱신 (state_tracker.py 의 main entry)
12. **`_apply_obstacle_trigger(now_ns)`** — lock state machine
13. detection event publish (`_publish_roi_events`)
14. parking sign oneshot 처리 (confirm count → publish 1회 latched)
15. car_blocking_window debug 갱신
16. (timer 가 아닌 detection callback 에서도 `_publish_locked_obstacle_state` + 마커 발행)

### 3.17 Timer publish

#### `_publish_state()` ([L2414-2453](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L2414))

20 Hz timer.

순서:
1. `apply_detection_timeout` — detection 미수신 시 mission state reset
2. `apply_lane_change_hold` — lane_change_needed 의 hold/decay
3. `apply_crosswalk_progress` — crosswalk active 의 release_s 진행
4. `_apply_obstacle_trigger`
5. **Zone 갱신**: `_path_lane_change_zone_status` → `state.set_path_lane_change_zone`
6. `_publish_locked_obstacle_markers`, `_publish_car_blocking_window_markers`, `_publish_locked_obstacle_state`
7. **`build_longitudinal_decision`** + **`build_lateral_decision`** + **`select_mission_code`**
8. `LongitudinalCommand` 메시지 빌드 (command, reason, target_speed, lane_change, mission_code) → `longitudinal_cmd_pub.publish`
9. (옵션) debug 토픽 publish

#### `_publish_parking_sign_oneshot(now_ns)` ([L2454](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L2454))

state.parking_detected 가 `parking_sign_confirm_frames` 만큼 연속 시 `/parking/sign` Bool=True 1회 발행. latched QoS 이라 늦게 부팅한 미션 노드도 받음.

### 3.18 `main(args=None)` ([L2483](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L2483))

표준 rclpy 부팅 + spin + shutdown.

---

## 4. config.py — 파라미터 정의 + 로드

### 4.1 `ObstacleRoiFilterConfig` (frozen dataclass)

[`config.py:9`](src/perception_2/scripts/obstacle_roi_filter/config.py#L9). 위 §1 표 그대로 모든 파라미터 default 정의. List 타입 (`lane_change_class_ids` 등) 은 `field(default_factory=lambda: [...])`.

### 4.2 `_normalize_int_list(value)` ([config.py:185](src/perception_2/scripts/obstacle_roi_filter/config.py#L185))

yaml 의 list/string/single 어떤 형태든 `List[int]` 으로 정규화. 예: `"12 13"` → `[12, 13]`, `[12]` → `[12]`.

### 4.3 `defaults_dict()`, `declare_params(node)`, `load_config(node)`

declare → ROS param 시스템에 모든 키 등록 (yaml override 가능). load → frozen Config 인스턴스 생성. `validate_config(cfg)` 가 검증.

### 4.4 `validate_config(cfg)` ([config.py:424](src/perception_2/scripts/obstacle_roi_filter/config.py#L424))

invariant 검사 (lane_width > 0, s_min < s_max, car_stop_s_max <= car_blocking_s_max 등). 위반 시 `ValueError`.

---

## 5. state_tracker.py — 의사결정 상태머신

### 5.1 상수

§2.3 참고.

### 5.2 `FilterState`

§2.2 참고.

### 5.3 `StateTracker.__init__()` / `_clear_detection_flags()`

빈 FilterState 생성 + flag reset 헬퍼.

### 5.4 `reset_on_no_path()` ([state_tracker.py:123](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L123))

path 사라지면 모든 count + flag reset, locked obstacle clear.

### 5.5 `set_traffic_light_color(color)` ([L142](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L142))

state.traffic_light_color 업데이트.

### 5.6 `set_path_lane_change_zone(in_zone, valid)` ([L145](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L145))

zone Bool 결과 + freshness 를 state 에 반영.

#### `set_path_highway_zone(in_highway_zone, valid)` (2026-04-30 추가)

highway zone Bool 결과 + freshness 를 state 에 반영. `path_in_highway_zone`, `path_highway_zone_valid` 두 필드만 갱신 (rising/falling edge 감지용 `_highway_zone_was_active` 는 `apply_hits` 끝에서만 갱신해 한 frame 안의 race 를 막는다).

### 5.7 `clear_locked_obstacle()` ([L152](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L152))

locked_* 필드 모두 0/False reset.

### 5.8 `_lane_change_trigger_ready()` ([L178](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L178))

```python
return bool(st.path_state_zone_valid and st.path_in_lane_change_zone)
```

→ Zone Bool 이 fresh 이고 zone 안일 때만 True. lane_change_needed 의 게이트.

### 5.9 `set_locked_obstacle(...)` ([L182](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L182))

vehicle obstacle 의 정보 (track_id, s_obs, d_obs, x, y, length, width, yaw, ego_s) 를 state.locked_* 에 기록. lock 시작 ns + ego_s 도 같이.

### 5.10 `apply_hits(hits, now_ns, cfg, *, car_s, crosswalk_release_s, vehicle_blocking_active)` ([L226-366](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L226))

`evaluate_detections` 결과 + vehicle blocking flag 를 받아 매 frame 상태 갱신:

1. `front_blocking_count` 갱신 (active 면 ++, inactive 면 0 또는 hold)
2. `blocking_count_hold_sec` hold 로직: 직전 confirmed 후 short miss 흡수
3. `blocking_confirmed = front_blocking_count >= car_blocking_confirm_frames`
4. mission detection flags 갱신 (pedestrian_on_path, stop_sign_detected, ...)
5. `lane_change_count`, `stop_count`, `crosswalk_count` 갱신
6. **`lane_change_needed = blocking_confirmed AND _lane_change_trigger_ready()`** — zone 안에서만 true
7. `path_obstacle_active = path_obstacle_hit` (보행자) — 즉시 STOP
8. `stop_required = stop_sign_count_confirmed OR traffic_light_stop OR path_obstacle_active`
9. `stop_active_until_ns` 셋업 (stop_hold_sec) + cooldown
10. path_obstacle 시 `pedestrian_hold_sec` 동안 STOP 보장
11. crosswalk_active 셋업 + crosswalk_release_s 갱신 (직진 max)
12. lane_change_true_start_ns 추적 (latch)
13. **Highway mode 전환** (2026-04-30 변경): 표지판 hit OR zone rising/falling edge:
    ```python
    zone_active = st.path_highway_zone_valid and st.path_in_highway_zone
    zone_rising  = zone_active and not st._highway_zone_was_active
    zone_falling = (not zone_active) and st._highway_zone_was_active

    # ON: 표지판 OR zone 진입 edge (idempotent)
    if hits.highway_enter_hit or zone_rising:
        if not st.highway_mode:
            st.highway_mode = True
            self._set_mission_event(3, now_ns, cfg)
    # OFF: 표지판 OR zone 이탈 edge
    if hits.highway_exit_hit or zone_falling:
        if st.highway_mode:
            st.highway_mode = False
            self._set_mission_event(4, now_ns, cfg)
    st._highway_zone_was_active = zone_active   # 마지막에 갱신 (edge 정의)
    ```

    핵심:
    - **OR 결합**: 4 가지 케이스 모두 커버 (enter 표지판/exit 표지판/둘 다 미감지/zone 미설정).
    - **Edge 기반**: zone 안에 머무는 동안 매 tick 재진입 안 함. mission_event 중복 방지.
    - **Idempotent guard** (`if not st.highway_mode`): 표지판과 zone 이 같은 frame 에 동시 발화해도 mission_event 가 한 번만 publish.
    - **Valid 가드**: `path_highway_zone_valid=False` (Bool stale/미설정) → `zone_active=False` → 표지판 단독 동작 (기존 동작과 100% 동일). `highway_node_ranges: ""` 인 경우 `/in_highway_zone` 이 항상 false 라 fallback 비활성.
    - **Backward compat**: yaml 의 `highway_node_ranges` 와 `highway_zone_bool_topic` 둘 중 하나만 비어 있어도 자연스럽게 fallback off.

### 5.11 `apply_detection_timeout(now_ns, last_det_ns, cfg)` ([L367](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L367))

detection 이 `detections_timeout_sec` 동안 안 오면 count + flag reset (mission state 보존).

### 5.12 `apply_lane_change_hold(now_ns, cfg)` ([L387](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L387))

lane_change_needed 가 false 가 됐어도 `lane_change_max_hold_sec` 동안 latched.

### 5.13 `apply_crosswalk_progress(now_ns)` ([L408](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L408))

crosswalk_active 의 release_s 가 차량 car_s 를 지났으면 deactivate.

### 5.14 `_set_mission_event(code, now_ns, cfg)` ([L431](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L431))

mission event code latch (`mission_event_hold_sec`).

### 5.15 `_locked_obstacle_stop_active(cfg)` ([L437-456](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L437))

zone 밖에서 locked obstacle 이 **`car_stop_s_max_m` 안쪽일 때만** STOP. 게이트 순서:

1. `blocking_vehicle_stop_outside_zone_enabled` 미활성 → False
2. `_lane_change_trigger_ready()` 가 True (zone 안 + valid) → False (lane_change 분기에 양보)
3. `locked_obstacle_active OR blocking_confirmed` 미충족 → False (감지 자체 없음)
4. **`locked_stop_candidate` 가 False → False** (=blocking window 안에 있어도 stop window 밖이면 cruise)
5. 모두 통과 → True (STOP)

**2026-04-28 변경 전후 비교**:

| 시점 | 마지막 return | 거동 |
|------|--------------|------|
| 변경 전 | `return locked_obstacle_active or blocking_confirmed` | blocking window(`car_blocking_s_max_m`) 안에 들어오자마자 STOP. 1.2m에서 정지 |
| 변경 후 | `return bool(locked_stop_candidate)` (위 게이트 모두 통과 후) | stop window(`car_stop_s_max_m`) 안에 들어와야 STOP. 0.6m(lab)에서 정지 |

`locked_stop_candidate`는 [obstacle_roi_filter.py L1381](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1381)에서 매 detection frame마다 best vehicle의 `stop_candidate`(L1159, `s_center - ego_s ≤ car_stop_s_max_m`)로 갱신되며, detection miss 시 `obstacle_hold_sec` 동안 마지막 값 유지.

**주의 — hysteresis 부재**: 0.6m 경계에서 차량이 진동하면 `stop_candidate`가 프레임마다 깜박여 STOP↔CRUISE 토글 가능. 1차 적용 후 실차에서 진동 관찰 시 enter/exit 분리 또는 hold 추가가 필요. 자세한 검증 계획은 [`Research/STOP_CANDIDATE_REWIRE_PLAN.md`](../STOP_CANDIDATE_REWIRE_PLAN.md) §5.1, §6.3 참조.

### 5.16 `current_stop_active(now_ns, cfg)` ([L456](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L456))

전체 STOP 조건 OR 합산 (path_obstacle, traffic_light, stop_sign hold, locked outside zone).

### 5.17 `build_longitudinal_decision(now_ns, cfg)` ([L465](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L465))

종방향 명령 산출 (우선순위 순):
1. `path_obstacle_active` → STOP / PEDESTRIAN
2. `traffic_light_stop_active` → STOP / TRAFFIC_LIGHT
3. `now < _stop_active_until_ns` → STOP / `_stop_hold_reason`
4. `_locked_obstacle_stop_active` → STOP / NONE (**zone 밖 + stop window(`car_stop_s_max_m`) 안쪽 차**. 2026-04-28 이전엔 blocking window(1.2m)만 보고 STOP했음)
5. `crosswalk_active` → CHANGE / CROSSWALK / `crosswalk_target_speed`
6. `highway_mode` → CHANGE / HIGHWAY_PROFILE / `highway_target_speed`
7. else → CRUISE / NONE / `cruise_target_speed`

### 5.18 `build_lateral_decision(cfg)` ([L522](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L522))

횡방향 명령:
1. `lane_change_needed` → LANE_CHANGE / OBSTACLE
2. `_locked_obstacle_stop_active` → KEEP_LANE
3. else → KEEP_LANE

코멘트 강조: lane_change_needed 가 zone-trigger-ready 게이트를 이미 통과한 경우만 true 라 안전.

### 5.19 `select_mission_code(now_ns, cfg)` ([L544](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L544))

mission code 정수 (1=stop, 2=lane_change, 5=cruise change, 0=neutral, 3=highway_enter, 4=highway_exit).

### 5.20 `crosswalk_release_s()` ([L558](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L558))

state._crosswalk_release_s.

---

## 6. evaluator.py — Detection ROI 평가

### 6.1 `DetectionEventCandidate` ([evaluator.py:20](src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L20))

class_id, x, y, score 의 가벼운 표현.

### 6.2 `EvaluationResult` ([L27](src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L27))

`evaluate_detections` 의 반환:
- bool: lane_change_hit, stop_sign_hit, traffic_light_hit, crosswalk_hit, park_hit, highway_enter_hit, highway_exit_hit, path_obstacle_hit
- float: car_s, crosswalk_release_s
- last_car_seg
- crosswalk_points: List[Tuple]
- event_candidates: List[DetectionEventCandidate]
- debug: List[Dict]

### 6.3 `_lane_roi_hit(...)` ([L44](src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L44))

내부 헬퍼. (s_p, d_p) 가 lane_change_class 또는 path_stop_class 의 ROI rect 안인지 판단. 결과: in_cur, in_left, in_right, lane_hit, path_stop_hit.

### 6.4 `evaluate_detections(detections, path_cache, pf_pose, cfg, last_car_seg, class_names, *, collect_debug)` ([L84-326](src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L84))

frame 당 1회 호출. ~240 LoC.

순서:
1. `use_path_roi=true` 면 차량 frenet projection (`project_vehicle_to_path`) → s_car, car_seg
2. ROI bounds 계산 (`s_start_base = s_car + s_min`, `s_end_base = s_car + s_max`, `half_w_base = lane_width/2 + roi_margin`)
3. detection loop:
   - `extract_class_id_and_score`
   - base_link xyz 좌표 추출
   - rect hit 검사 (`in_sign_rect`, `in_lights_rect`, `in_park_sign_rect`, `in_crosswalk_sign_rect`, `in_base_link_roi`)
   - `needs_lane_roi = class in lane_change_class OR path_stop_class`
   - `needs_crosswalk_projection = (use_path_roi and class in crosswalk and crosswalk_sign_rect_hit)`
   - 필요 시 `project_detection_to_path` → (s_p, d_p)
   - lane_roi_hit / path_stop_hit / crosswalk_hit / lights_hit / stop_sign_hit / park_hit / highway_enter/exit_hit 결정
   - hit 인 경우 `event_candidates` 에 추가
4. `crosswalk_points` 누적 (crosswalk box 들의 (x,y))
5. `EvaluationResult` 반환

class 별 우선순위:
- lane_change (car) — path-frenet ROI
- path_stop (보행자) — path-frenet ROI (path_stop_s_max 사용)
- stop sign / highway / park / crosswalk — base_link rect
- traffic light — base_link rect (lights_roi)

---

## 7. path_utils.py — Path 캐시 + frenet projection

### 7.1 PathCache 빌드

#### `_parse_double_token(text)`, `_split_tokens(line)`, `_lower_copy(text)` (CSV 파서 헬퍼)

#### `_build_segment_cache(pts)` ([L34](src/perception_2/scripts/obstacle_roi_filter/path_utils.py#L34))

각 segment 의 `dx, dy, length, hat_x, hat_y` 미리 계산.

#### `build_path_cache(msg, resample_ds)` ([L73](src/perception_2/scripts/obstacle_roi_filter/path_utils.py#L73))

`nav_msgs::Path` → resample → segment cache → arc length s 시퀀스 → PathCache.

#### `build_path_cache_from_csv(file, resample_ds, frame_id)` ([L91](src/perception_2/scripts/obstacle_roi_filter/path_utils.py#L91))

CSV → PathCache (static blocking reference 용).

#### `build_near_path_cache(global_path_cache, ego_s, backtrack, forward, resample_ds, min_span)` ([L163](src/perception_2/scripts/obstacle_roi_filter/path_utils.py#L163))

global_path 의 [ego_s - back, ego_s + forward] 영역만 잘라 새 PathCache.

#### `resample_points(pts, ds)`, `compute_s(pts)` (헬퍼)

### 7.2 BL ↔ Map transform

#### `quat_to_yaw(q)`, `make_bl_to_map_transform(pf_pose)`, `apply_bl_to_map_transform(transform, x, y)`, `transform_to_path_frame(...)` ([L279-315](src/perception_2/scripts/obstacle_roi_filter/path_utils.py#L279))

base_link 좌표의 detection 을 map 좌표로 변환 (pf_pose 의 R + t 사용).

### 7.3 Frenet projection

#### `project_point_to_sd(path_cache, x_map, y_map, last_seg=None, max_distance=None, search_window=None, ...)` ([L316-438](src/perception_2/scripts/obstacle_roi_filter/path_utils.py#L316))

map (x, y) → frenet (s, d, seg_idx). prev_seg 부근 (search_window) 검색 후 fallback global. d 의 sign 은 path normal 기준 (좌측 +).

#### `sample_point_tangent_at_s(path_cache, s)` ([L439](src/perception_2/scripts/obstacle_roi_filter/path_utils.py#L439))

s 에서 (x, y, tangent_yaw) 추출.

#### `offset_point_with_normal(...)` ([L494](src/perception_2/scripts/obstacle_roi_filter/path_utils.py#L494))

s 기준 점을 d 만큼 normal 방향으로 이동.

---

## 8. projection.py — Path projection wrapper

### 8.1 `project_vehicle_to_path(path_cache, pf_pose, cfg, last_car_seg)` ([projection.py:12](src/perception_2/scripts/obstacle_roi_filter/projection.py#L12))

차량 pose → frenet (s, seg_idx). path_utils.project_point_to_sd 호출 + path_order 보존.

### 8.2 `project_detection_to_path(path_cache, pf_pose, cfg, car_seg, x, y)` ([L46](src/perception_2/scripts/obstacle_roi_filter/projection.py#L46))

base_link 좌표의 detection → map → frenet (s, d, seg). cfg.car_max_projection_distance_m 등 검사.

### 8.3 `estimate_crosswalk_release_s(...)` ([L77](src/perception_2/scripts/obstacle_roi_filter/projection.py#L77))

크로스워크 표지 위치에서 차량이 통과 완료할 release s 계산. crosswalk_release_margin 적용.

### 8.4 `estimate_crosswalk_release_s_from_points(crosswalk_points, ...)` ([L111](src/perception_2/scripts/obstacle_roi_filter/projection.py#L111))

여러 crosswalk box 의 평균/최대 s 기반 release.

---

## 9. vehicle_logic.py — 차량 obstacle 표현

### 9.1 `VehicleObstacle` ([L11](src/perception_2/scripts/obstacle_roi_filter/vehicle_logic.py#L11))

dataclass:
- track_id, s_obs, d_obs, x, y, z
- length_est, width_est, yaw
- bl_x, bl_y (base_link)
- score, range
- lane_band_overlap (m)
- in_current_lane, blocking_confirmed_frames
- last_seen_ns

### 9.2 `intervals_overlap`, `interval_overlap_length` ([L42, L53](src/perception_2/scripts/obstacle_roi_filter/vehicle_logic.py#L42))

1D interval overlap 계산.

### 9.3 `overlaps_lane_band(d_obs, half_width, vehicle_width, hysteresis)` ([L66](src/perception_2/scripts/obstacle_roi_filter/vehicle_logic.py#L66))

차량 box 의 d 범위 [d-w/2, d+w/2] 가 lane band [-half, +half] 와 겹치는지 + 겹친 길이 반환.

### 9.4 `point_in_lane_band(d_obs, half_width)` ([L84](src/perception_2/scripts/obstacle_roi_filter/vehicle_logic.py#L84))

단일 점이 lane band 안인지.

### 9.5 `tangent_yaw_from_segment(path_cache, seg_idx)` ([L94](src/perception_2/scripts/obstacle_roi_filter/vehicle_logic.py#L94))

해당 segment 의 tangent yaw [rad].

---

## 10. roi_checks.py — base_link rect 검사

매우 작은 헬퍼 모음 (27 LoC).

| 함수 | rect |
|------|------|
| `in_sign_rect(x, y, cfg)` | `[0, sign_roi_x_m] × [-sign_roi_y_m, sign_roi_y_m]` |
| `in_park_sign_rect` | `park_sign_roi_x/y_m` |
| `in_crosswalk_sign_rect` | `crosswalk_sign_roi_x/y_m` |
| `in_lights_rect` | `lights_roi_x_m × ±sign_roi_y_m` |
| `in_base_link_roi` | `[bl_x_min, bl_x_max] × ±bl_y_half` |

base_link 좌표계 (x = forward).

---

## 11. detection_utils.py — class_id 추출

### `extract_class_id_and_score(det)` ([detection_utils.py:8](src/perception_2/scripts/obstacle_roi_filter/detection_utils.py#L8))

`Detection3D.results` 에서 hypothesis.class_id (int) + score 추출. 실패 시 None.

vision_msgs 의 `class_id` 가 string 타입이라 int 변환 필요.

---

## 12. traffic_light_selector.py — 별도 노드

sim.launch.py 가 obstacle_roi_filter 와 함께 실행하는 노드. 기능:
- `/traffic_color` (Int32MultiArray, 여러 신호등) 구독
- `/global_pose` 로 차량 위치 받아 가장 가까운 신호등 1개 선택
- `/traffic_color_nearest` (Int32) 발행

obstacle_roi_filter 의 `_traffic_color_cb` 가 이걸 구독.

`TrafficLightSelector(Node)` 클래스 ([traffic_light_selector.py:22](src/perception_2/scripts/obstacle_roi_filter/traffic_light_selector.py#L22)). 약 178 LoC. sim.launch.py 가 직접 ros 파라미터로 주입 (yaml 없음):

```python
parameters=[{
  'raw_traffic_topic': '/traffic_color',
  'nearest_color_topic': '/traffic_color_nearest',
  'pf_pose_topic': '/global_pose',
  'use_sim_time': use_sim_time,
}]
```

---

## 13. 동작 시퀀스

### 13.1 detection callback frame (one tick of 10~30Hz yolo)

```
1. /yolo/detections 도착 (Detection3DArray)
2. _detections_cb:
   ├─ now_ns, _last_det_ns 갱신
   ├─ Zone 갱신: _path_lane_change_zone_status → state.set_path_lane_change_zone
   ├─ pose sync: _resolve_pose_for_stamp(msg.header.stamp) → pose_for_path
   ├─ lookahead reference (보통 None)
   ├─ path = _get_blocking_reference_path() (PathCache)
   ├─ evaluate_detections() 호출:
   │   ├─ project_vehicle_to_path → s_car, car_seg
   │   ├─ for each det:
   │   │   ├─ class_id 추출
   │   │   ├─ rect hit 검사 (base_link)
   │   │   ├─ if needs_lane_roi: project_detection_to_path → (s_p, d_p)
   │   │   ├─ lane_roi_hit / path_stop_hit / ...
   │   │   └─ event_candidates 추가
   │   └─ EvaluationResult 반환
   ├─ progress path/seg 계산 (near_path)
   ├─ _extract_vehicle_obstacles → _latest_car_obstacles, _latest_blocking_vehicle
   ├─ state.apply_hits(hits, now_ns, cfg, vehicle_blocking_active=...)
   │   ├─ front_blocking_count 갱신
   │   ├─ blocking_confirmed
   │   ├─ lane_change_needed = blocking_confirmed AND zone_trigger_ready
   │   ├─ stop_required = stop_sign OR traffic_light OR pedestrian
   │   └─ stop_active_until_ns 셋업
   ├─ _apply_obstacle_trigger:
   │   ├─ lane_change_needed 시: lock 후보 선정
   │   ├─ locked stale → state.locked_obstacle_stale=True
   │   └─ original_lane_clear 충분 → unlock
   ├─ _publish_roi_events (event quantize + cooldown)
   ├─ _publish_parking_sign_oneshot
   └─ debug 발행
```

### 13.2 timer publish (20 Hz)

```
1. _publish_state:
   ├─ apply_detection_timeout (timeout 시 reset)
   ├─ apply_lane_change_hold (latch decay)
   ├─ apply_crosswalk_progress (release_s 진행)
   ├─ _apply_obstacle_trigger (재호출)
   ├─ Zone 갱신
   ├─ _publish_locked_obstacle_markers
   ├─ _publish_car_blocking_window_markers
   ├─ _publish_locked_obstacle_state → /planning/locked_obstacle_state
   ├─ build_longitudinal_decision → cmd, reason, target_speed
   ├─ build_lateral_decision → lane_change_cmd
   ├─ select_mission_code
   └─ longitudinal_cmd_pub.publish(LongitudinalCommand{
        command, reason, target_speed,
        lane_change=(lat_decision.command == LANE_CHANGE),
        mission_code
      })
```

### 13.3 차 정지 → 추월 시퀀스 (zone 안)

```
t=0:   차량 100m 이상 떨어진 곳, 정상 cruise (state: lane_change_needed=False)
t=1s:  /yolo/detections 에 car (class_id=12) 등장, s_obs=1.5m
       → evaluate_detections lane_change_hit=true
       → _extract_vehicle_obstacles → blocking 후보
       → in_zone=true (path_progress_tracker 가 매 pose 마다 갱신 중)
       → _path_lane_change_zone_status valid=true
       → state.lane_change_trigger_ready() = true
       → front_blocking_count=1, blocking_confirmed=true
       → state.lane_change_needed = true
       → _apply_obstacle_trigger: lock 후보 선정 → set_locked_obstacle
       → _publish_locked_obstacle_state(/planning/locked_obstacle_state, track_id, s_obs, d_obs, blocking_candidate=true)
t=1s+ε: global_planning.on_locked_obstacle 수신 → in_lane_change_zone_=true 게이트 통과 →
        build_local_patch_from_locked → patch_path_active=true → /control_path 갱신
        (control 측 size_changed=false, last_nearest_idx 유지, lane change 추월 시작)
t=3s:  차량이 옆 차선에서 obstacle 옆 통과
       → _apply_obstacle_trigger: original_lane_clear count 증가
       → 충분히 clear → state.lane_change_needed = false
       → _start_car_blocking_suppression(8s)
t=3s+: state._stop_active_until_ns 종료, build_longitudinal_decision = CRUISE
       → /planning/locked_obstacle_state 의 locked_passed=true 또는 클리어
       → global_planning.update_active_patch_state 의 patch_completed → clear_active_patch
       → /control_path 가 다시 selected_path_ 발행 (size 동일이라 reseed 없음)
```

### 13.3b 차 정지 시퀀스 (zone 밖, 2026-04-28 거동)

```
t=0:   ego cruise. zone 밖. 정면 차량 없음.
t=1s:  /yolo/detections에 정지 차 등장. ego→car 거리 = 1.5m
       → ⑥ blocking window(car_blocking_s_max_m=1.2 lab) fail → 모든 후속 게이트 미실행
       → locked_obstacle_active=False → CRUISE 유지
t=2s:  ego가 접근. ego→car 거리 = 1.0m
       → ⑥ pass → blocking_candidate=True, locked_obstacle_active=True
       → ⑩ stop window(car_stop_s_max_m=0.6 lab) **fail** (0.6 < 1.0)
       → stop_candidate=False, locked_stop_candidate=False
       → _locked_obstacle_stop_active() = False (게이트 4번에서 차단)
       → build_longitudinal_decision = CRUISE (변화점, 이전엔 STOP)
       → /planning/locked_obstacle_state 발행은 됨 (blocking_candidate=True, stop_candidate=False)
       → global_planning는 zone 밖이라 patch 생성 안 함 (global_planning.cpp:2818 게이트)
t=3s:  ego가 더 접근. ego→car 거리 = 0.5m
       → ⑩ stop window pass → stop_candidate=True, locked_stop_candidate=True
       → _locked_obstacle_stop_active() = True
       → build_longitudinal_decision = STOP / NONE
       → ego 정지
t=N:   상황에 따라 (a) 차량 빠지면 hold 만료 후 CRUISE, (b) zone에 진입하면 §13.3 시퀀스로 lane_change
```

핵심: 1.5 → 1.0 → 0.5m로 접근하는 구간 중 **0.6 ~ 1.2m 사이는 cruise 유지**. 이전엔 1.2m 진입 즉시 STOP이었음. 너무 멀리서 정지하는 문제가 해결됐다.

### 13.4 횡단보도 + 보행자 시퀀스

```
1. crosswalk sign detection (class_id=5) → crosswalk_sign_rect_hit
   → state.crosswalk_count 증가 → crosswalk_required → crosswalk_active=true
   → _crosswalk_release_s 계산 (sign 위치 + margin)
2. crosswalk 영역 안에 보행자 (path_stop_class=11) detection
   → path_obstacle_hit → state.path_obstacle_active=true
   → state._stop_active_until_ns += pedestrian_hold_sec (2s)
   → build_longitudinal_decision = STOP/PEDESTRIAN
3. 보행자 사라짐 + 차량 진행 → car_s > _crosswalk_release_s
   → apply_crosswalk_progress → crosswalk_active=false
   → STOP hold 끝 (now_ns >= _stop_active_until_ns) → CRUISE 복귀
```

### 13.5 Stop sign 시퀀스

```
1. stop sign detection (class_id=2) → in_sign_rect → stop_sign_hit
2. state.stop_count 증가 → stop_count >= stop_confirm_frames(1) → stop_required
3. apply_hits: _stop_active_until_ns += stop_hold_sec (3s), _stop_ignore_until_ns += stop_cooldown_sec (4s)
4. STOP 3초 유지 후 CRUISE 복귀, 이후 4초간 같은 stop sign 재트리거 안 됨 (cooldown)
```

---

## 14. 디버깅 가이드

### 14.1 자주 보는 로그

| 로그 | 의미 |
|------|------|
| `ObstacleRoiFilter started (modular). control_path_topic=...` | 부팅 진단 |
| `Zone SSOT enabled: subscribing to /in_lane_change_zone` | Bool topic 구독 활성 |
| `Detections ignored: no blocking reference path` | path 미수신 (global_planning launch 확인) |
| `Detections ignored: missing pose for path projection` | pf_localizer 미실행 |
| `Detections ignored: failed to project ego/detections onto path` | path-frenet projection 실패 (path 와 차량 거리가 너무 멈) |
| `Pose sync miss for detection stamp; using latest global_pose` | pose buffer 와 detection stamp 간격 > pose_sync_tolerance_sec |
| `Tracking feature flag ON. subscribing to /perception/tracked_objects` | Phase 1 tracker 활성 |
| `Failed to load blocking_reference_path_file=...` | static path csv 로드 실패 |

### 14.2 핵심 토픽 진단

```bash
# 입력 토픽 hz
ros2 topic hz /yolo/detections          # ~10~30 Hz
ros2 topic hz /control_path             # ~2 Hz
ros2 topic hz /global_pose              # ~30 Hz
ros2 topic hz /in_lane_change_zone      # ~30 Hz

# 출력 토픽
ros2 topic hz /longitudinal_cmd         # 20 Hz (publish_rate_hz)
ros2 topic echo /planning/locked_obstacle_state
ros2 topic echo /parking/sign --once    # latched
```

### 14.3 흔한 버그 시나리오

1. **차 앞에 차량 있는데 정지 안 함**
   - zone **안**: state.lane_change_needed=true 라 STOP 안 걸림 (lane_change 추월이 정상 동작). 옆 차선이 비었는지 확인.
   - zone **밖, 거리 0.6 ~ 1.2m**: 의도된 거동. `car_stop_s_max_m`(lab=0.6) 안에 들어와야 STOP. 더 일찍 정지하고 싶으면 yaml에서 `car_stop_s_max_m` ↑.
   - zone **밖, 거리 ≤ 0.6m인데 안 정지**: ① `blocking_vehicle_stop_outside_zone_enabled=true` 인지 확인. ② `/planning/locked_obstacle_state` echo로 `stop_candidate` 필드 확인. ③ `front_blocking_count >= car_blocking_confirm_frames` 충족 여부.

2. **patch 안 만들어짐** → `/in_lane_change_zone` echo 가 false 거나 stale → global_planning 의 `lane_change_node_ranges` yaml 확인. 또는 obstacle_roi_filter 가 lock 후보 선정 안 함 → `car_blocking_confirm_frames` (1) 충족 여부, `_lane_change_trigger_ready` 의 valid 여부.

3. **path projection 실패 반복** → `_extract_vehicle_obstacles` 가 `car_max_projection_distance_m`(0.5) 또는 `car_max_range_m`(1.7) 게이트 차단. detection 의 d 거리가 너무 크거나 차에서 너무 멀음. yaml 튜닝.

4. **stop sign 무시됨** → stop_confirm_frames 가 너무 큼 또는 cooldown 안에 있음. `_stop_ignore_until_ns` 확인.

5. **parking sign oneshot 1회 후 다시 안 뜸** — `parking_sign_rearm_on_miss=false` 가 정상 동작. true 로 두면 매 confirm 마다 재발행.

6. **crosswalk 무한 STOP** → release_s 계산 실패. `crosswalk_fallback_distance_m` (1.5) 으로 fallback 동작. 안 되면 path projection 점검.

7. **lane_change 후 즉시 또 lane_change** → `blocking_suppress_after_lane_change_sec`(8s) 가 짧음. 또는 lane_change_max_hold_sec 짧음.

8. **detection 끊김 → STOP 풀림** → `blocking_count_hold_sec`(0.4s) 안에 detection 재수신 시 count 보존. `obstacle_hold_sec`(4s) 도 함께.

9. **0.6m 경계에서 STOP↔CRUISE 토글 (2026-04-28 patch 후 가능성 있는 회귀)** → ego→car 거리가 `car_stop_s_max_m` 경계를 왔다갔다 할 때 `stop_candidate`가 매 프레임 깜박일 수 있음. 진단: `/longitudinal_cmd` echo로 30초간 STOP/CRUISE 전환 횟수 카운트. 5회/분 초과 시 hysteresis 후속 patch 필요. 단기 회피: `car_stop_s_max_m` 약간 ↑ 해 경계를 차량이 정상 머무는 거리 밖으로 밀어냄.

### 14.4 의사결정 체크리스트 (lane_change_needed 가 true 여야 하는데 false 일 때)

```
✓ /yolo/detections 가 car class (id=12) 포함하는가?
✓ score >= car_min_score(0.6) 인가?
✓ base_link x > car_min_forward_x_m(0.05) AND s_obs > car_min_s_ahead_m(0.15) 인가?
✓ s_obs <= car_blocking_s_max_m(1.3 sim / 1.2 lab) 인가?
✓ d 거리 (path 에서 lateral) <= car_max_projection_distance_m(0.5) 인가?
✓ range <= car_max_range_m(1.7) 인가?
✓ lane band overlap 충분한가? (overlaps_lane_band)
✓ front_blocking_count >= car_blocking_confirm_frames(1) 인가?
✓ /in_lane_change_zone == true AND fresh 인가? (lane_change_zone_bool_timeout_sec=0.5)
✓ _car_blocking_suppress_until_ns 안에 있지 않은가? (이전 lane_change 후 8s)
```

### 14.5 의사결정 체크리스트 (zone 밖에서 STOP이 안 걸릴 때, 2026-04-28 추가)

```
✓ blocking_vehicle_stop_outside_zone_enabled == true 인가?
✓ /in_lane_change_zone == false 인가?
✓ /yolo/detections + car_min_score / projection / lane band 게이트 모두 통과 (§14.4 ①~⑦)?
✓ s_obs - ego_s <= car_stop_s_max_m (lab=0.6, sim=0.80) 인가? (이게 새로 추가된 게이트)
✓ /planning/locked_obstacle_state echo의 stop_candidate 필드가 true 인가?
✓ front_blocking_count >= car_blocking_confirm_frames OR locked_obstacle_active == true 인가?
✓ _lane_change_trigger_ready() 가 false 인가? (true면 lane_change에 양보해 STOP 풀림)
```

---

## 15. 결론

`obstacle_roi_filter` 는 perception 후처리 + 의사결정의 단일 포인트 노드. 핵심 디자인:

- **Detection ↔ Path frenet 좌표 매핑** 으로 차선 안/밖 판단 정확도 확보 (use_path_roi=true)
- **State machine 분리** (state_tracker.py) — count/flag/timing 을 한 곳에 집약, decision builder 가 우선순위 순서로 명령 산출
- **Zone SSOT** (`/in_lane_change_zone` Bool) 가 lane_change_needed 의 게이트 — global_planning 의 PathProgressTracker 와 coupled
- **Lock state machine** (`_apply_obstacle_trigger`) 가 patch 활성/clear 트리거 — global_planning 의 in-process patch 와 coupled
- **Pose buffer 동기화** (pose_sync_tolerance_sec) 로 detection 캡처 시각의 차량 위치 사용
- **Hold/cooldown 다층** — blocking_count_hold, pedestrian_hold, stop_hold, stop_cooldown, crosswalk_max_hold, lane_change_max_hold, blocking_suppress_after_lane_change 등
- **이중 거리 게이트 (2026-04-28 이후)** — `car_blocking_s_max_m`(=lane_change 트리거)와 `car_stop_s_max_m`(=zone 밖 STOP 트리거)이 의미적으로 분리. 이전엔 후자가 dead field였고 모두 전자가 결정했음. 이 변경으로 zone 밖에서 너무 멀리서 정지하는 문제가 해결.

파라미터는 단일 yaml (`obstacle_roi_filter_sim.yaml` / `obstacle_roi_filter.yaml`) 에 모두 집약. sim/lab 차이는 yaml 자체 분리.

## 16. 관련 문서

- [`Research/STOP_CANDIDATE_REWIRE_PLAN.md`](../STOP_CANDIDATE_REWIRE_PLAN.md) — 2026-04-28 stop_candidate 재배선 계획 + 실차 검증 체크리스트
- [`Research/code_review/global_planning_review.md`](global_planning_review.md) — `/planning/locked_obstacle_state` 소비자 측 리뷰
- [`Research/code_review/parking_roi_in_obstacle_roi_filter_plan.md`](parking_roi_in_obstacle_roi_filter_plan.md) — parking ROI 통합 계획
- 커밋 `bcb176d "add stop condition"` — 원래 stop_candidate window 분리를 도입한 커밋 (당시 소비자였던 `obstacle_path_patcher.py`는 이후 제거됨)
