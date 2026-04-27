# 토픽 흐름 정돈 / 반응속도 개선 분석

> 대상 launch (실제 운용, 3개):
> - [src/perception_2/launch/sim.launch.py](../src/perception_2/launch/sim.launch.py)
> - [launch/bfmc_global_follow.launch.py](../launch/bfmc_global_follow.launch.py)
> - [src/bfmc_parking_system/launch/bfmc_parking.launch.py](../src/bfmc_parking_system/launch/bfmc_parking.launch.py)
>
> 작성일: 2026-04-27 (parking launch 반영하여 갱신)
> 목적: 세 launch가 띄우는 노드 전체에서 **dead subscription / dead publish / 중복 발행 / 다중 hop latency / 의미 혼선** 을 전수 점검하고 정돈안을 제시.

---

## 1. 결론 한 줄

세 launch가 같이 도는 시스템에서 실제 낭비/혼선은 **5종류**:

1. **여전히 dead — 2건**: `/lane_change_started`, `/lane_return_completed` (3 launch 모두에 publisher 없음).
2. **dead 발행 1건 + idle 노드 1개**: `/track_path_edge_ids` 미소비, `tracking_node` 결과 미소비.
3. **중복 발행 2건**: `/longitudinal_cmd` (obstacle_roi_filter ↔ bfmc_parking_orchestrator), `/ackermann_cmd` (global_control_node ↔ bfmc_legacy2ackermann). **의도된 handoff** 이지만 명시적 mode 분리가 안 되어 있어 race 위험.
4. **edge_tracker 중계 hop**: pose → edge_tracker → consumer 1단 IPC. 흡수 시 latency hop 단축 + self-loop 해소.
5. **`/in_lane_change_zone` 와 `PathTrackingState.in_lane_change_zone` 이중 경로**: 같은 boolean이 두 토픽으로 흐름. (4)와 함께 정리 가능.

→ §7의 우선순위대로 patch하면 노드 -1, dead 항목 -3, 중복 publish race 보강, IPC hop -1단.

---

## 2. 실 운용 노드 — 14개

세 launch가 띄우는 노드 전부:

### bfmc_global_follow.launch.py (5)
| Node | Package | 역할 |
|---|---|---|
| `bfmc_map_making` | perception (Python) | OccupancyGrid `/map` |
| `lane_detection` (Ipm_lane_detector) | perception (C++) | IPM, lane points, centerline |
| `LanePFLocalizer` | perception (C++) | particle filter, `/global_pose` |
| `global_planning_node` | planning (C++) | path 생성/관리 + in-process patch |
| `global_control_node` | control (C++) | pure pursuit + ackermann |

### sim.launch.py (5)
| Node | Package | 역할 |
|---|---|---|
| `obj_detect` | perception_2 (C++) | TensorRT YOLO |
| `tracking_node` | perception_2 (C++) | Kalman tracker (CAR) |
| `edge_tracker` | planning_2 (Python) | path progress + zone |
| `obstacle_roi_filter` | perception_2 (Python) | ROI 결정, locked_obstacle 발행 |
| `traffic_light_selector` | perception_2 (Python) | 가장 가까운 신호등 색 선택 |

### bfmc_parking.launch.py (3)
| Node | Package | 역할 |
|---|---|---|
| `bfmc_parking_orchestrator` | bfmc_parking_system (Python) | 주차 절차 FSM |
| `bfmc_vehicle_detector` | bfmc_parking_system (Python) | depth-based 좌/우 차량 검출 |
| `bfmc_legacy2ackermann` | bfmc_parking_system (Python) | 주차 모드 시 cmd 변환 |

`tracking_node` 는 launch에 등록되어 있지만 **현재 obstacle_roi_filter의 `use_tracked_objects=false` 라 출력 미소비** — §4.2 참고.

---

## 3. 전체 토픽 맵 (3 launch 통합 운용 기준)

### 3.1 카메라 / 센서 (외부 source)

| Topic | Producer | Consumer | 비고 |
|---|---|---|---|
| `/d455f/d455f/color/image_raw/compressed` | RealSense | `obj_detect` (RGB) | |
| `/d455f/d455f/aligned_depth_to_color/image_raw` | RealSense | `obj_detect`, `bfmc_vehicle_detector` | 같은 depth를 두 노드가 각각 구독. 정상 (목적 다름). |
| `/d455f/d455f/color/camera_info` | RealSense | `obj_detect`, `bfmc_vehicle_detector` | 동일. |
| `/odometry/filtered` | (외부, robot_localization) | `LanePFLocalizer`, `global_planning`, `bfmc_parking_orchestrator` | |
| `/map` | `bfmc_map_making` | `LanePFLocalizer` | |

### 3.2 Pose

| Topic | Publisher | Subscriber | 비고 |
|---|---|---|---|
| `/global_pose` | `LanePFLocalizer` | `edge_tracker`, `obstacle_roi_filter`, `traffic_light_selector`, `global_planning`, `global_control_node`, `bfmc_parking_orchestrator` | **6 sub. SSOT.** 정상 fan-out. |
| `/global_pose_gps_raw` | `LanePFLocalizer` (GPS 시) | (none) | dead in current ops |
| `/global_pose_pf_raw` | `LanePFLocalizer` (debug 시) | (none) | debug only |
| `/global_pose_pf_path_filtered` | `LanePFLocalizer` (debug 시) | (none) | debug only |

### 3.3 Path

| Topic | Publisher | Subscriber | 비고 |
|---|---|---|---|
| `/global_path` | `global_planning` (transient_local) | `LanePFLocalizer` (remap→`/control_path`!), `obstacle_roi_filter` (fallback), `edge_tracker` | **이름과 사용처 불일치** (§5.1) |
| `/control_path` | `global_planning` (transient_local) | `LanePFLocalizer` (remap), `global_control_node`, `obstacle_roi_filter` | 실제 active path |
| `/track_path_node_ids` | `global_planning` | `edge_tracker` | **단일 consumer** |
| `/track_path_edge_ids` | `global_planning` | **(none)** | **DEAD PUB** |
| `/local_path` | (none in 3 launches) | `global_planning` | local mode 용 |

### 3.4 Lane / Detection

| Topic | Publisher | Subscriber | 비고 |
|---|---|---|---|
| `/lane_points_base` | `lane_detection` | `LanePFLocalizer` | |
| `/center_line_points` | `lane_detection` | `global_control_node` | |
| `/debug/bev_image` | `lane_detection` (debug) | RViz | |
| `/yolo/detections` | `obj_detect` | `tracking_node`, `obstacle_roi_filter` | |
| `/perception/tracked_objects` | `tracking_node` | (`obstacle_roi_filter`만, `use_tracked_objects=true` 일 때) | **현재 flag OFF → idle work** (§4.2) |
| `/vehicle_detection` | `bfmc_vehicle_detector` | `bfmc_parking_orchestrator` | parking-only |

### 3.5 Tracking / Zone

| Topic | Publisher | Subscriber | 비고 |
|---|---|---|---|
| `/path_tracking_state` | `edge_tracker` | `obstacle_roi_filter` | path_index, dist, s, zone 4필드 |
| `/in_lane_change_zone` | `edge_tracker` | `obstacle_roi_filter`, `global_planning` | **`PathTrackingState.in_lane_change_zone` 와 정보 중복** (§4.3) |

### 3.6 Traffic

| Topic | Publisher | Subscriber | 비고 |
|---|---|---|---|
| `/traffic_color` | (외부 또는 obj_detect 분기) | `traffic_light_selector` | |
| `/traffic_color_nearest` | `traffic_light_selector` | `obstacle_roi_filter` | |

### 3.7 Decision / Mode (parking ↔ planning ↔ control 의 핵심 인터페이스)

| Topic | Publisher | Subscriber | 비고 |
|---|---|---|---|
| `/parking/sign` | `obstacle_roi_filter` (transient_local) | `bfmc_parking_orchestrator` | 진입 trigger (oneshot latched) |
| `/parking/mode_enter` | `bfmc_parking_orchestrator` | `global_planning`, `global_control_node` | **active. parking 시작 시 mode 전환** |
| `/parking/mode_exit` | `bfmc_parking_orchestrator` | `global_planning`, `global_control_node` | **active. parking 종료 시 복귀** |
| `/parking/control_pause` | `bfmc_parking_orchestrator` | `global_control_node` | **active. global control 일시 정지** |
| `/parking/succeeded` | `bfmc_parking_orchestrator` | (none in 3 launches) | upstream 외부 mission 노드 용 — 현재는 dead |
| `/parking/legacy_command` | `bfmc_parking_orchestrator` | `bfmc_legacy2ackermann` | parking 내부 |
| `/lane_change_started` | (none in 3 launches) | `global_planning` | **DEAD SUB** |
| `/lane_return_completed` | (none in 3 launches) | `global_planning` | **DEAD SUB** |
| `/planning/locked_obstacle_state` | `obstacle_roi_filter` | `global_planning` | in-process patch |

### 3.8 Control / Actuator

| Topic | Publisher | Subscriber | 비고 |
|---|---|---|---|
| `/longitudinal_cmd` | **`obstacle_roi_filter` AND `bfmc_parking_orchestrator`** | `global_control_node` | **중복 발행** (§5.2) |
| `/longitudinal_cmd/parking` | (none in 3 launches) | `global_control_node` | **DEAD SUB** (parking이 `/longitudinal_cmd`로 publish, `/parking` suffix는 미사용) |
| `/ackermann_cmd` | **`global_control_node` AND `bfmc_legacy2ackermann`** | (외부 vehicle) | **중복 발행** (§5.2) |

---

## 4. dead / idle 항목 — 정리하기 쉬운 것부터

### 4.1 진짜 dead — publisher가 3 launch 어디에도 없음

| Topic | Subscriber | 처리 방안 |
|---|---|---|
| `/lane_change_started` | global_planning | local_path planner launch가 별도라 publisher 없음. **launch parameter 가드** |
| `/lane_return_completed` | global_planning | 동일 |
| `/longitudinal_cmd/parking` | global_control_node | bfmc_parking_orchestrator는 `/longitudinal_cmd` 로 발행 ([simple_parking_bfmc.yaml:10](../src/bfmc_parking_system/config/simple_parking_bfmc.yaml#L10)). `/parking` suffix 분기는 lab_parking_system 의 옛 인터페이스로 추정. **삭제 또는 가드** |
| `/parking/succeeded` | (구독자 없음) | 외부 mission 노드 용. publisher만 살려두고 OK |

→ `/parking/mode_enter`, `/parking/mode_exit`, `/parking/control_pause` 는 **이전 분석에서 잘못 dead로 분류한 것을 정정** — bfmc_parking 함께 띄우면 active.

### 4.2 idle work (실행되는데 결과를 아무도 안 씀)

#### `tracking_node` (perception_2)
- 출력: `/perception/tracked_objects`.
- 소비자: `obstacle_roi_filter` (단, `use_tracked_objects=true` 일 때만).
- 현재 [obstacle_roi_filter_sim.yaml](../src/perception_2/params/obstacle_roi_filter_sim.yaml) 에서 flag OFF.
- 하지만 sim.launch.py [L189](../src/perception_2/launch/sim.launch.py#L189) 에서 `LaunchDescription` 에 그대로 등록 — **launch 헤더의 주석은 "주석 해제 시 활성화" 라고 적혀 있는데 실제로는 활성화된 상태**.
- 결과: detection rate (~10~20Hz) 으로 Kalman filter가 도는데 출력 미소비.
- 비용: tensor copy + Kalman update. Jetson에서 무시 못 할 사이즈.

→ **launch parameter `enable_tracking` 으로 가드**, default false. 또는 LaunchDescription에서 빼고 flag 활성화 시점에 추가.

#### `/track_path_edge_ids` (global_planning publish)
- subscriber 0. 모든 launch 검색 결과 어디에도 안 씀.
- [global_planning.cpp:357-358](../src/planning/src/global_planning.cpp#L357) 의 `edge_ids_pub_` 와 `cached_edge_ids_` 멤버 정리 가능.
- 단, `cached_edge_ids_` 가 내부 다른 로직에서 read-only 로 쓰이는지 확인 후 결정.

### 4.3 정보 중복 — `/in_lane_change_zone` Bool 과 `PathTrackingState.in_lane_change_zone`

같은 boolean이 두 토픽으로 흐른다.

```
edge_tracker ─┬─► /in_lane_change_zone (Bool) ─────────────────────┐
              │                                                    ▼
              └─► /path_tracking_state.in_lane_change_zone ─► obstacle_roi_filter
                                                              ▲
                                                              └── (Bool 우선, PathTrackingState fallback)
```

[obstacle_roi_filter.py:412-432](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L412) 가 명시적 SSOT/fallback 로직. Bool 토픽이 정착했다면 fallback은 더 이상 가치 없음.

---

## 5. 구조적 문제 — 발행 충돌 / 의미 혼선

### 5.1 `/global_path` 와 `/control_path` 의미 혼선

- `/global_path` 의도: 전체 reference path (불변).
- `/control_path` 의도: 제어가 추종하는 active path (connector + cached + patch).
- **현실**: `LanePFLocalizer` 는 [poses[0]을 path_start로 사용](../launch/bfmc_global_follow.launch.py#L101) 하는데, `/global_path` 는 cached_path 원본이라 manual_start 가 적용 안 됨 → bfmc_global_follow.launch.py [L109](../launch/bfmc_global_follow.launch.py#L109) 에서 `/global_path` → `/control_path` topic remap 으로 우회.
- **결과**: lane_pf_localizer 가 자기 코드/YAML 에는 `/global_path` 라고 적혀 있지만 실제로는 `/control_path` 를 받음.

근본 원인: lane_pf_localizer 가 [path topic을 ROS 파라미터로 override 받지 않음](../launch/bfmc_global_follow.launch.py#L105) (LanePF.yaml 하드코딩).

→ **수정 방향**: lane_pf_localizer가 path topic을 ROS 파라미터화 → remap 제거, `/control_path` 직접 구독. 동작 동일, 의미 일치.

### 5.2 `/longitudinal_cmd` 와 `/ackermann_cmd` 중복 발행

#### `/longitudinal_cmd`
```
obstacle_roi_filter        ─/longitudinal_cmd─►  global_control_node
bfmc_parking_orchestrator  ─/longitudinal_cmd─►  global_control_node
                                                  (둘 중 마지막 도착 메시지 사용)
```

- ROS2 에서는 동일 토픽 다중 publisher 자체는 합법.
- 문제: **race**. parking이 `/parking/control_pause=true` 를 publish해서 global_control이 paused 상태여도, obstacle_roi_filter는 계속 publish함. 만약 unpause 직후 obstacle_roi_filter의 stale 메시지가 처리되면 parking 의도와 다른 속도가 한 frame 적용될 수 있음.
- 현재는 control_pause로 갈음하지만 **명시적 mode 분리가 없어** 다른 사람이 코드를 봤을 때 어느 source가 active인지 알기 어려움.

#### `/ackermann_cmd`
```
global_control_node    ─/ackermann_cmd─►  vehicle
bfmc_legacy2ackermann  ─/ackermann_cmd─►  vehicle
                         (둘 중 마지막 도착 메시지가 적용)
```

- 마찬가지. parking 모드에서는 bfmc_legacy2ackermann 이 주체, normal 모드에서는 global_control_node 가 주체.
- **handoff 동기화는 `/parking/control_pause` 에 의존** — global_control 이 cmd publish 를 멈추면 legacy2ackermann 이 자연스럽게 takeover.
- 문제는 동일: race 가능성, 명시성 부족.

#### 더 깔끔한 패턴 (선택 사항)

옵션 A — **mux 노드 도입**: `cmd_mux` 가 mode signal에 따라 두 source 중 하나만 forwarding. 코드 양 +, 명시성 ++.

옵션 B — **suffix 분리**: parking은 `/longitudinal_cmd/parking`, `/ackermann_cmd/parking` 으로 publish, global_control_node 가 mode에 따라 어느 sub을 listen 할지 결정. 현재 `/longitudinal_cmd/parking` 구독은 이미 코드에 있음([global_control_node.cpp:89](../src/control/src/global_control_node.cpp#L89), [topic name](../src/control/include/control/global_control_node.hpp#L162) 기본 `/longitudinal_cmd/parking`) — **이미 의도된 분리인데 parking config 가 그걸 안 쓰고 `/longitudinal_cmd` 로 발행하는 것**으로 보인다. ackermann_cmd 도 동일하게 분리하면 깔끔.

옵션 C — **현 상태 유지 + 명시적 문서화**: control_pause 에 의한 handoff 가 충분히 안정적이면 유지. CLAUDE.md 원칙(작은 patch 우선) 측면에서 가장 안전.

→ **권장: 옵션 B**. `/longitudinal_cmd/parking` 구독 인터페이스가 이미 존재하므로 parking config 만 수정하면 됨. dead sub 도 살아남.

### 5.3 edge_tracker self-loop (이전 분석 그대로 유효)

```
global_planning publishes /track_path_node_ids ─► edge_tracker ─► /in_lane_change_zone ─► global_planning
   (자기가 publish한 데이터의 파생물을 자기가 다시 구독)
```

DDS 2 hop. global_planning 직접 계산 시 0 hop. patch 활성/비활성 결정 latency 에 직접 영향.

상세: [EDGE_TRACKER_VS_GLOBAL_PLANNING_INTEGRATION.md](EDGE_TRACKER_VS_GLOBAL_PLANNING_INTEGRATION.md) 참고.

---

## 6. 다중 hop latency chain 정리

| Chain | 현재 hop | 흡수 후 | 차이 |
|---|---|---|---|
| pose → global_planning 자기 zone | 2 (LanePF→edge_tracker→global_planning) | 1 (LanePF→global_planning) | -1 hop, ~1~5ms |
| pose → obstacle_roi_filter path 정보 | 2 (LanePF→edge_tracker→ROI filter) | 1 (LanePF→ROI filter, global_planning이 직접 publish) | -1 hop |
| `/parking/sign` → mode_enter handoff | 3 (ROI filter→orchestrator→mode_enter→global_planning/control) | 동일 | 변화 없음 (parking FSM 구조상 필요) |
| YOLO detection → ROI 결정 | 1 (obj_detect→ROI filter) | 동일 | 정상 |

**가장 큰 단일 latency 이득은 edge_tracker 흡수.**

---

## 7. 정돈안 — 우선순위 순

### Priority 1 — dead/idle 정리 (latency 영향 없음, 안전 향상)

#### 7.1 진짜 dead 인 4개 sub 가드
- `/lane_change_started`, `/lane_return_completed` (global_planning) — `enable_lane_change_external_sub` parameter 추가, default false. local_planner launch 가 생기면 true.
- `/longitudinal_cmd/parking` (global_control_node) — §5.2 옵션 B 채택 시 parking config 수정으로 활성화. 채택 안 하면 가드.
- 위 사항은 **launch parameter 로 가드** 가 안전(코드 보존, 다른 launch 와의 호환).

#### 7.2 dead pub 1건 정리
- `/track_path_edge_ids` publisher 제거 (global_planning). `cached_edge_ids_` 멤버는 read-only 사용처 확인 후 결정.

#### 7.3 idle 노드 가드
- sim.launch.py의 `tracking_node` 를 launch parameter `enable_tracking` 으로 가드 (default false). flag 활성화 시점에 같이 켬.

**기대 효과**: latency 변화 없음. tracking_node CPU 회수 (Jetson에서 의미 있음). 코드/launch 가독성 +.

### Priority 2 — `/longitudinal_cmd`, `/ackermann_cmd` 중복 발행 정리 (§5.2 옵션 B)

#### 7.4 parking longitudinal cmd 분리
- bfmc_parking_orchestrator 의 [longitudinal_cmd_topic 을 `/longitudinal_cmd/parking` 으로 변경](../src/bfmc_parking_system/config/simple_parking_bfmc.yaml#L10).
- global_control_node 가 parking 모드에서는 `/longitudinal_cmd/parking` 만 listen, 평소에는 `/longitudinal_cmd` 만 listen 하도록 mode 분기.
- 결과: 같은 토픽에 두 publisher 가 race 하는 상황 제거.

#### 7.5 ackermann cmd 분리 (선택)
- bfmc_legacy2ackermann 의 output_topic 을 `/ackermann_cmd/parking` 으로 변경.
- 외부 vehicle interface 가 mode 신호에 따라 둘 중 하나만 forward 하거나, **mux 노드 한 개 추가**.
- 위험: vehicle interface 변경이 필요할 수 있음. 영향 범위 평가 후 결정.

7.5는 영향 범위가 커서 7.4 만 우선 적용해도 race 의 가장 위험한 부분(longitudinal cmd) 은 정리됨.

### Priority 3 — edge_tracker 흡수 (latency, 노드 -1, hop -1)

[EDGE_TRACKER_VS_GLOBAL_PLANNING_INTEGRATION.md §9.5](EDGE_TRACKER_VS_GLOBAL_PLANNING_INTEGRATION.md) 그대로:

1. ROS bag 분석 — 휴리스틱(jump_max, prev_index window 등) 의 실제 trigger 시나리오 파악.
2. `PathProgressTracker` 헬퍼를 global_planning 안에 도입 (멤버 클래스 또는 별도 헤더).
3. shadow mode — edge_tracker 살린 채 global_planning 이 별도 토픽으로 동시 publish, bag 비교.
4. cutover — edge_tracker.py 제거, `/track_path_node_ids` 내부화, `/track_path_edge_ids` 제거.

**효과**: 노드 -1, latency hop -1단, self-loop 해소, source-of-truth 단일화.

### Priority 4 — `/in_lane_change_zone` 단일화 (§4.3)

- Priority 3 cutover 후, `PathTrackingState.in_lane_change_zone` 필드 deprecate.
- `obstacle_roi_filter` 의 fallback 로직([L412-432](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L412)) 제거.
- `/in_lane_change_zone` Bool 토픽만 SSOT.

### Priority 5 — `/global_path` remap 정리 (§5.1)

- LanePF YAML 에서 path topic 을 ROS 파라미터로 받도록 수정.
- bfmc_global_follow.launch.py [L109](../launch/bfmc_global_follow.launch.py#L109) 의 remap 제거.
- 파라미터로 `/control_path` 직접 지정.

→ 의미 일치, 동작 동일.

### Priority 6 (옵션) — debug publish 가드 확대

- `/global_pose_pf_raw`, `/global_pose_pf_path_filtered`, `/global_pose_gps_raw`, `/debug/bev_image` 등은 `use_rviz=true` 또는 별도 `publish_debug=true` 일 때만 활성화.
- 일부는 이미 있는 [`publish_visual_debug_topics`](../launch/bfmc_global_follow.launch.py#L99) 같은 파라미터 적용 범위 확대.
- 운영 시 publish 비용 절감 (BEV image 가 큼).

---

## 8. 단계별 PR 제안

| 단계 | 내용 | 위험도 | 검증 |
|---|---|---|---|
| **PR-1** | Priority 1: dead sub launch parameter 가드 + tracking_node 가드 + dead pub 제거 | 매우 낮음 | 3 launch 띄워서 동작 동일 확인 |
| **PR-2** | Priority 2.1: parking longitudinal_cmd 토픽 분리 (`/longitudinal_cmd/parking`) | 낮음 | parking 시퀀스 시작/종료 시 cmd race 없는지 확인 |
| **PR-3** | Priority 3: PathProgressTracker 도입 + shadow mode | 중 | bag 비교, lane_change 회귀 |
| **PR-4** | Priority 3 cutover: edge_tracker.py 제거 + `/track_path_node_ids` 내부화 | 중 | lab 주행 검증 |
| **PR-5** | Priority 4: zone 신호 단일화 (`PathTrackingState.in_lane_change_zone` deprecate) | 낮음 | obstacle_roi_filter 동작 동일 |
| **PR-6** | Priority 5: lane_pf_localizer path topic 파라미터화 + remap 제거 | 낮음 | manual_start 시나리오 동작 동일 |
| **PR-7** | Priority 6: debug publish 가드 확대 | 낮음 | use_rviz=false 시 토픽 부재 확인 |
| **PR-8** (optional) | Priority 2.2: ackermann_cmd 분리 또는 mux 도입 | 중 | parking handoff 검증 |

---

## 9. Before / After 토픽 흐름 다이어그램

### Before (현재)

```
┌─ bfmc_global_follow ─────────────────────────────────────────────────┐
│  bfmc_map_making ─/map─► LanePFLocalizer                              │
│  lane_detection ─/lane_points_base─► LanePFLocalizer                  │
│                ─/center_line_points─► global_control                  │
│  LanePFLocalizer ─/global_pose─► (6 subs)                             │
│  global_planning ─/global_path (transient)─► LanePFLocalizer (REMAP!) │
│                  ─/control_path─► global_control, obstacle_roi_filter │
│                  ─/track_path_node_ids─► edge_tracker (단일 consumer) │
│                  ─/track_path_edge_ids─► (NOBODY) ← DEAD              │
│                  ◄─ /lane_change_started, /lane_return_completed ◄ (NOBODY) ← DEAD x2
│  global_control ─/ackermann_cmd─► vehicle                             │
│                                                                       │
└──────────────────────────────────────────────────────────────────────┘

┌─ sim.launch ─────────────────────────────────────────────────────────┐
│  obj_detect ─/yolo/detections─► tracking_node, obstacle_roi_filter   │
│  tracking_node ─/perception/tracked_objects─► (FLAG OFF, 미소비) ← IDLE WORK
│  edge_tracker ◄─ /global_path, /track_path_node_ids, /global_pose    │
│                ─/path_tracking_state─► obstacle_roi_filter           │
│                ─/in_lane_change_zone─┬─► obstacle_roi_filter         │
│                                      └─► global_planning ◄ self-loop! │
│  obstacle_roi_filter ─/longitudinal_cmd ─► global_control (CONFLICT!)│
│                       ─/planning/locked_obstacle_state─► global_planning
│                       ─/parking/sign (transient_local)─► parking orch  │
│  traffic_light_selector ─/traffic_color_nearest─► obstacle_roi_filter│
└──────────────────────────────────────────────────────────────────────┘

┌─ bfmc_parking ───────────────────────────────────────────────────────┐
│  bfmc_vehicle_detector ─/vehicle_detection─► orchestrator            │
│  bfmc_parking_orchestrator                                            │
│      ◄ /parking/sign, /global_pose, /odom, /vehicle_detection         │
│      ─/longitudinal_cmd ─► global_control (CONFLICT with ROI filter!)│
│      ─/parking/control_pause ─► global_control                       │
│      ─/parking/mode_enter ─► global_planning, global_control         │
│      ─/parking/mode_exit ─► global_planning, global_control          │
│      ─/parking/legacy_command ─► bfmc_legacy2ackermann                │
│  bfmc_legacy2ackermann ─/ackermann_cmd ─► vehicle (CONFLICT with global_control!)
└──────────────────────────────────────────────────────────────────────┘
```

### After (PR-1 ~ PR-7 적용 후)

```
[Pose / Path]
  LanePFLocalizer ─/global_pose─► (5 subs after edge_tracker 제거)
  global_planning ─/control_path─► LanePFLocalizer, global_control, obstacle_roi_filter
                  ─/path_tracking_state─► obstacle_roi_filter      ← edge_tracker 흡수
                  ─/in_lane_change_zone─► obstacle_roi_filter      ← edge_tracker 흡수
  (/global_path 내부 reference. transient_local 유지하되 외부 consumer 줄어듬)

[Detection / Tracking]
  obj_detect ─/yolo/detections─► obstacle_roi_filter
  (tracking_node — flag 활성화 시에만 launch에 등록)

[Decision]
  obstacle_roi_filter ─/longitudinal_cmd─► global_control          ← CONFLICT 해소
                       ─/planning/locked_obstacle_state─► global_planning
                       ─/parking/sign (transient_local)─► orchestrator

[Parking handoff]
  bfmc_parking_orchestrator ─/longitudinal_cmd/parking─► global_control  ← CONFLICT 해소
                              ─/parking/mode_enter / mode_exit / control_pause─► (existing)
                              ─/parking/legacy_command─► bfmc_legacy2ackermann
  bfmc_legacy2ackermann ─/ackermann_cmd─► vehicle  (mode 분기 또는 mux로 race 제거)

[Cleanup]
  - edge_tracker.py: 제거
  - /track_path_node_ids: 내부화 (publish 제거)
  - /track_path_edge_ids: publish 제거
  - /lane_change_started / /lane_return_completed sub: launch parameter 가드
  - tracking_node: launch parameter 가드
  - lane_pf_localizer remap: 제거 (path topic 파라미터화)
```

→ 노드 -1 (`edge_tracker`, optional `tracking_node`), Topic -3 (`/track_path_node_ids`, `/track_path_edge_ids`, `PathTrackingState.in_lane_change_zone` 필드), Dead/conflict 항목 -7, Self-loop 0, Latency hop -1단.

---

## 10. 정직한 caveat

- **measurement first**: "DDS 1 hop ≈ 1~5ms" 는 추정. PR-3 들어가기 전 `ros2 topic delay` / logger timestamping 으로 실측 → 이득 정량화. 작으면 우선순위 재조정.
- **edge_tracker 휴리스틱 보존**: prev_index hysteresis / jump_max / CHANGING-mode forward-only / reacquire_dist_threshold 가 실 주행 ROS bag 에서 trigger 되는지 확인 후 정말 필요한 보호만 포팅. 검증 없이 단순화하면 lane_change 회귀.
- **handoff race 정직 평가**: `/longitudinal_cmd` 와 `/ackermann_cmd` 의 중복 발행은 현재 `/parking/control_pause` 로 보호됨. 실 주행에서 race 가 관측됐는지부터 확인. 관측 안 됐으면 §7.5 (ackermann 분리) 는 over-engineering.
- **CLAUDE.md 원칙 준수**: 큰 리팩토링보다 작은 patch. 위 단계는 모두 PR 단위로 쪼개져 있으며 회귀 검증 가능. PR-1, 2, 6, 7 은 거의 무위험 — 이것부터.
- **3 launch 동시 운용 검증 필수**: 이 문서의 모든 분석은 sim+bfmc_global_follow+bfmc_parking 세 launch 동시 운용 가정. 단독 운용 시 dead 분류가 달라질 수 있음.
