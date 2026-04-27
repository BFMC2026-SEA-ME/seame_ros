# 2-launch 운용 최적화 — 지연 / CPU / 중복 구독 정리

> **Scope**: 다음 2개 launch 가 **동시에** 도는 상태만 분석. 다른 launch (parking 등) 미고려.
> - [src/perception_2/launch/sim.launch.py](../src/perception_2/launch/sim.launch.py)
> - [launch/bfmc_global_follow.launch.py](../launch/bfmc_global_follow.launch.py)
>
> **사용자 관점**: Jetson Orin Nano 8GB. 지연 줄이기 + CPU 줄이기 + 중복/불필요 구독 제거.
> **작성일**: 2026-04-27

---

## 0. TL;DR

이 2-launch 운용에서 즉시 잡을 수 있는 낭비는 다음 5개 (**위쪽일수록 효과 크고 위험 작음**):

| # | 항목 | 효과 | 위험 | 작업량 |
|---|---|---|---|---|
| 1 | **`tracking_node` 비활성화** (use_tracked_objects=false 인데 launch에 등록되어 idle 운행) | **CPU 회수 큼** (Kalman 매 detection frame) | 매우 낮음 | launch 파일 1줄 |
| 2 | **`use_control_lookahead_reference: false`** — publisher 없는데 subscribe 중 | **CPU 회수 작음 + dead sub 제거** | 매우 낮음 | yaml 1줄 |
| 3 | **`/track_path_edge_ids` publish 제거** — consumer 0 | **dead pub 제거** (CPU 미미) | 매우 낮음 | cpp ~5줄 |
| 4 | **`/in_lane_change_zone` 와 `PathTrackingState.in_lane_change_zone` 단일화** | callback dispatch -1 + race 제거 | 낮음 | yaml + py 정리 |
| 5 | **edge_tracker 흡수 → global_planning** | **노드 -1 (Python 프로세스), DDS hop -1단, self-loop 해소** | 중 (회귀 검증 필요) | cpp ~150줄 + shadow mode |

1~3 은 **거의 무위험 1일 작업**. 5 가 가장 큰 단일 이득이지만 신중한 검증 필요.

---

## 1. 실 운용 노드 (2-launch 한정) — 10개

### bfmc_global_follow.launch.py 가 띄우는 5개
| Node | 언어 | CPU 비중 | 실시간 callback rate |
|---|---|---|---|
| `bfmc_map_making` | Python | 거의 0 (한 번 publish) | event-driven |
| `lane_detection` (Ipm_lane_detector) | C++ | **중-상** | 카메라 rate |
| `LanePFLocalizer` | C++ | **상** (PF) | 센서 rate |
| `global_planning_node` | C++ | 중 (replan 시 burst) | pose rate + 2Hz timer |
| `global_control_node` | C++ | 중 (PP) | pose rate |

### sim.launch.py 가 띄우는 5개 + (option) 1개
| Node | 언어 | CPU 비중 | 실시간 callback rate |
|---|---|---|---|
| `obj_detect` | C++ + TensorRT | **상** (GPU + CPU 후처리) | 카메라 rate |
| `tracking_node` | C++ (Kalman) | **중** | detection rate |
| `edge_tracker` | Python | 낮음 | pose rate |
| `obstacle_roi_filter` | Python | **상** (Python interpreter + 많은 sub) | 20Hz timer + sub callback |
| `traffic_light_selector` | Python | 낮음 | 2Hz timer |

→ 노드 10개 중 **CPU 비중 큰 노드는 `obj_detect`, `LanePFLocalizer`, `lane_detection`, `obstacle_roi_filter`, `tracking_node`**. 이 중 `tracking_node` 는 결과 미소비 → 우선순위 1.

---

## 2. 토픽 맵 — pub/sub fan 정확히

### 2.1 `/global_pose` (핵심 fan-out, 5 subscriber)

```
LanePFLocalizer (publisher, ~센서 rate)
  ├─► global_planning_node     (start_pose_sub_)
  ├─► global_control_node      (pose_sub_)
  ├─► edge_tracker             (windowed nearest-search)
  ├─► obstacle_roi_filter      (pf_pose_buffer)
  └─► traffic_light_selector   (가장 가까운 신호등 색 계산)
```

→ **이게 redundancy 인가?** No. 5개 노드 모두 다른 목적으로 pose 사용. SSOT 패턴 정상. **다만 `edge_tracker` 가 흡수되면 -1 (4 subscriber).**

### 2.2 `/global_path` (transient_local) — pub/sub 의미 혼선

| 노드 | 역할 | 비고 |
|---|---|---|
| `global_planning` (pub) | reference path 발행 | transient_local |
| `LanePFLocalizer` (sub, **REMAP→`/control_path`**) | path_start 추출 | YAML 하드코딩 우회 |
| `obstacle_roi_filter` (sub, fallback only) | blocking ref 보조 | 현재 yaml 에서 미사용 (blocking_reference_path_topic=`/control_path`) |
| `edge_tracker` (sub) | path index/zone 계산 | `/control_path` 가 아닌 이유: track_path_node_ids 와 size align ([sim_lane_change.yaml:10](../src/planning_2/config/sim_lane_change.yaml#L10)) |

→ 사실상 `edge_tracker` 만 `/global_path` 를 진짜 사용. 흡수 시 `/global_path` 의 외부 consumer 는 **lane_pf_localizer 만 (remap 으로)** 남음.

### 2.3 `/control_path` (transient_local) — 진짜 active path

```
global_planning (pub) ─► LanePFLocalizer (remap), global_control_node, obstacle_roi_filter
```

3개 consumer 모두 정당. 정상 fan-out.

### 2.4 `/track_path_node_ids` — 단일 consumer

```
global_planning (pub) ─► edge_tracker (only)
```

→ edge_tracker 흡수 시 **이 토픽 자체가 사라질 수 있음** (global_planning 내부 `cached_node_ids_` 만으로 충분).

### 2.5 `/track_path_edge_ids` — DEAD PUB

```
global_planning (pub) ─► (NOBODY)
```

→ **즉시 제거 가능.** [global_planning.cpp:357-358](../src/planning/src/global_planning.cpp#L357) 의 `edge_ids_pub_` 와 관련 멤버.

### 2.6 `/path_tracking_state` 와 `/in_lane_change_zone` — 정보 중복

```
edge_tracker (pub)
  ├─► /path_tracking_state (path_index, dist, s_on_path, in_lane_change_zone) ─► obstacle_roi_filter
  └─► /in_lane_change_zone (Bool) ─┬─► obstacle_roi_filter  (zone 만 별도 SSOT)
                                    └─► global_planning      (self-loop!)
```

→ `obstacle_roi_filter` 는 zone 정보를 **두 토픽에서 동시 수신**. [obstacle_roi_filter.py:412-432](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L412) 의 명시적 fallback 로직 (Bool 우선, PathTrackingState fallback). 두 callback 이 서로 다른 시점에 발화 → CPU 미미 + race 가능.

### 2.7 카메라 — 정상 fan-out

```
RealSense
  ├─/d455f/.../color/image_raw/compressed ─► obj_detect
  ├─/d455f/.../aligned_depth_to_color/image_raw ─► obj_detect
  └─/d455f/.../color/camera_info ─► obj_detect, lane_detection (CamInfo)
```

→ obj_detect 만 (2-launch 에서) depth 를 받음. parking launch 가 추가되면 vehicle_detector 도 같은 depth 를 받지만, **이 분석에서는 무관**.

### 2.8 Decision / Command flow

```
obj_detect /yolo/detections ─┬─► tracking_node ─► /perception/tracked_objects (FLAG OFF → 미소비)
                              └─► obstacle_roi_filter ─► /longitudinal_cmd ─► global_control_node
                                                       ─► /planning/locked_obstacle_state ─► global_planning
global_control_node ─► /ackermann_cmd ─► (외부 vehicle)
```

→ 2-launch 운용에서는 `/longitudinal_cmd`, `/ackermann_cmd` **단일 publisher**. 이전 분석의 "중복 publish race" 는 parking 운용 시 문제. 2-launch 만으로는 race 없음.

---

## 3. 진짜 dead 인 항목 (2-launch 한정)

publisher 가 두 launch 어디에도 없는데 subscribe 중:

| Subscriber | Topic | 이유 |
|---|---|---|
| `global_planning` | `/lane_change_started` | local_planner launch 미실행 |
| `global_planning` | `/lane_return_completed` | 동일 |
| `global_planning` | `/parking/mode_enter` | parking launch 미실행 |
| `global_planning` | `/parking/mode_exit` | 동일 |
| `global_planning` | `/local_path` | local_planner launch 미실행 |
| `global_control_node` | `/parking/mode_enter` | 동일 |
| `global_control_node` | `/parking/mode_exit` | 동일 |
| `global_control_node` | `/parking/control_pause` | 동일 |
| `global_control_node` | `/longitudinal_cmd/parking` | 동일 |
| `obstacle_roi_filter` | `/control/lookahead_state` (`use_control_lookahead_reference: true`) | global_control 이 publish 안 함 |

**모두 합 10개 dead subscription.**

### 3.1 dead sub 의 실제 비용

- **publisher 가 없는 subscription 의 callback 은 호출되지 않음** → 직접적 CPU 비용 0.
- 단, ROS2 (rclcpp/rclpy) 가 subscription 객체를 들고 있는 비용:
  - QoS 슬롯, executor 등록 (작음)
  - DDS discovery 시 매번 "이 토픽 찾고 있어요" 라는 신호 송출 (작음)
- 더 큰 비용: **코드 가독성 저하 + 다른 launch 끼면 우연히 활성화 위험** (특히 lane_change/parking — mode 전환이 일어남).

→ **CPU/latency 이득은 작지만 안전성/가독성 측면에서 정리 가치 있음.**

### 3.2 `/control/lookahead_state` 만 다른 케이스

[obstacle_roi_filter.py:402-432](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L402) 가 `_control_lookahead_state_cb` 와 `_path_lane_change_zone_status` 등에서 lookahead_state timeout 체크를 함 → **publisher 없으면 timeout 분기로 빠짐**. 즉 callback 자체는 없지만 매 publish_rate timer 실행 시 timeout 비교 연산이 추가로 돈다.

→ `use_control_lookahead_reference: false` 로 두면 subscription 자체를 안 만들고 timeout 체크도 우회 → 매 frame 작은 if 분기 절감.

---

## 4. CPU 측면 — 가장 큰 낭비 = `tracking_node`

[sim.launch.py:189](../src/perception_2/launch/sim.launch.py#L189) 가 `tracking_node` 를 LaunchDescription 에 등록. 헤더 주석은 "use_tracked_objects=true 전환 시 주석 해제" 라고 적혀 있는데 **이미 활성**.

### 4.1 무엇이 도는가
- `tracking_node` (`tracking_node.cpp`) 는 `/yolo/detections` (Detection3DArray) 를 구독.
- 안에서 CAR 클래스만 필터링 후 world-space Kalman tracker 갱신.
- 결과 → `/perception/tracked_objects` 발행.

### 4.2 누가 쓰는가
- `obstacle_roi_filter` 가 `use_tracked_objects=true` 일 때만 구독.
- [obstacle_roi_filter_sim.yaml:172](../src/perception_2/params/obstacle_roi_filter_sim.yaml#L172) 에서 `use_tracked_objects: false`.
- → **결과를 아무도 안 듣는다.**

### 4.3 절감량

`tracking_node` 의 매 detection frame 비용:
- ROS msg deserialize (수 KB)
- 클래스 필터 + Kalman predict/update (작음 단독으로는, 누적으로는 카메라 rate 만큼)
- 결과 publish (DDS overhead)
- C++ 노드라 단독 비용은 obstacle_roi_filter Python 보다 작지만 **결과가 안 쓰임 → 100% 낭비**.

→ **launch 파일에서 빼는 게 즉시 무위험 회수.**

### 4.4 처리 방안

옵션 A — `tracking_node` 를 LaunchDescription 에서 빼기 (주석으로 다시 묶기). 헤더 주석 의도와 일치.

옵션 B — launch parameter `enable_tracking` 추가, default false, 활성화 시 자동으로 `obstacle_roi_filter` 의 `use_tracked_objects` 도 true 로 전환.

→ **옵션 A 권장** (작은 patch). 옵션 B 는 추후 tracking 사용 결정 시.

---

## 5. CPU 측면 — `obstacle_roi_filter` 내부 정리

obstacle_roi_filter 는 가장 무거운 Python 노드. 줄일 수 있는 것:

### 5.1 `use_control_lookahead_reference` 비활성화

- 현재 yaml: `use_control_lookahead_reference: true`, `control_lookahead_state_topic: /control/lookahead_state`.
- `/control/lookahead_state` publisher 없음 → 메시지 0개.
- 하지만 timer (`publish_rate_hz: 20Hz`) 마다 timeout 비교가 dead path로 돈다.
- **`use_control_lookahead_reference: false`** 로 두면 구독 자체 skip.

→ yaml 1줄 수정. 0 위험.

### 5.2 Zone 신호 단일화 (PathTrackingState.in_lane_change_zone deprecate)

- 현재 obstacle_roi_filter 가 두 callback 을 동시에 갖고 있음:
  - `_path_state_cb` (PathTrackingState, zone 포함)
  - `_lane_change_zone_bool_cb` (Bool)
- 둘 다 매 pose update 마다 dispatch. CPU 자체는 작지만 race 위험.
- 흡수(§7.5) 후 `PathTrackingState` 에서 zone 필드 제거 → callback 단일화.

### 5.3 publish_rate timer 분리 검토 (옵션, 큰 변경)

- obstacle_roi_filter 는 20Hz timer (`publish_rate_hz`) 에서 결정 publish.
- 그런데 detection callback 은 카메라 rate (~30Hz), pose callback 은 더 빠름. → timer 와 callback 의 정합성을 위해 buffer 들 (`_pose_buffer` 등) 이 있음.
- **만약 detection-driven** 으로 바꾸면 latency↓, 하지만 publish jitter↑. 현재 구조 유지가 안전.

---

## 6. CPU 측면 — `edge_tracker` 흡수의 실제 의미

### 6.1 단독 비용
- 309줄 Python 노드 1개. pose rate windowed search.
- Python interpreter overhead + GIL + ROS msg deserialize.
- 단독 CPU 는 작음 (실측 필요, 추정 1~3% Jetson on idle).

### 6.2 부가 비용
- DDS publisher 2개 (`/path_tracking_state`, `/in_lane_change_zone`) 의 매 publish 시 직렬화 + 전송.
- subscriber (global_planning, obstacle_roi_filter) 의 매 callback 시 역직렬화.

### 6.3 흡수 후
- Python 프로세스 -1 → **단순 메모리 회수 + interpreter overhead 제거**.
- pose → zone 결정의 DDS hop -1단 (`global_planning` 자기 소비 한정).
- pose → ROI 결정의 path 정보 hop -1단.
- self-loop 해소.

→ CPU 이득은 측정 필요. latency 이득은 명확.

### 6.4 흡수 cost
- C++ 포팅 ~150줄 (windowed nearest + s_on_path 누적 + zone 판정 + 휴리스틱 보호).
- 가장 큰 cost = **회귀 검증** (lane_change 응답성).

상세는 [EDGE_TRACKER_VS_GLOBAL_PLANNING_INTEGRATION.md](EDGE_TRACKER_VS_GLOBAL_PLANNING_INTEGRATION.md) §9.5 의 shadow mode 절차.

---

## 7. 다중 hop 경로 정리

각 신호가 pose 한 프레임에서 최종 소비처까지 몇 hop 거치는지:

| Chain | 현재 | 흡수 후 |
|---|---|---|
| `/global_pose` → global_planning 자기 zone | **2 hop** (pose → edge_tracker → /in_lane_change_zone → global_planning) | **1 hop** (pose → global_planning 직접) |
| `/global_pose` → obstacle_roi_filter path 정보 | **2 hop** (pose → edge_tracker → /path_tracking_state → ROI filter) | **1 hop** (pose → global_planning → /path_tracking_state → ROI filter) |
| `/yolo/detections` → ROI 결정 | 1 hop | 동일 |
| `/yolo/detections` → tracking | 1 hop (안 쓰임) | (제거) |
| `/global_pose` → global_control | 1 hop | 동일 |

→ **edge_tracker 가 만든 2단 chain 두 개**가 가장 큰 latency 손실. 흡수가 가장 큰 단일 이득.

---

## 8. 우선순위 patch 순서

### PR-1 — Quick wins (1일, 거의 무위험)

**P1.1** `tracking_node` 비활성화
- [sim.launch.py:189](../src/perception_2/launch/sim.launch.py#L189) 에서 `tracking_node` 를 LaunchDescription 등록 제거 (또는 주석 처리).
- 헤더 주석의 "use_tracked_objects=true 전환 시 주석 해제" 의도와 일치.

**P1.2** `use_control_lookahead_reference: false`
- [obstacle_roi_filter_sim.yaml:57](../src/perception_2/params/obstacle_roi_filter_sim.yaml#L57) 한 줄 변경.
- `/control/lookahead_state` publisher 가 생기는 시점에 다시 true.

**P1.3** dead pub 제거
- [global_planning.cpp:357-358](../src/planning/src/global_planning.cpp#L357) 의 `edge_ids_pub_` 제거.
- 관련 `cached_edge_ids_` 멤버는 다른 read-only 사용처 있는지 확인 후 결정.

**P1.4** dead parking/lane_change sub 가드 (옵션)
- launch parameter `enable_external_mode_subs` 추가, default false.
- parking/local_planner launch 와 같이 띄울 때만 true.
- **선택**: 가독성 위주의 변경. 즉시 latency/CPU 이득 없음.

**효과**:
- `tracking_node` CPU 회수 (가장 큰 즉시 이득)
- obstacle_roi_filter 매 frame `_control_lookahead_state_cb` timeout 분기 제거
- 코드 정리

**검증**: 두 launch 띄워서 lane_change / 장애물 회피 동일 동작 확인.

### PR-2 — edge_tracker 흡수 (Priority 1: shadow mode)

**P2.1** `PathProgressTracker` C++ 헬퍼 도입
- global_planning.cpp 의 [`on_start_pose`](../src/planning/src/global_planning.cpp#L3054) 에서 호출.
- 입력: `cached_path_`, `cached_node_ids_`, 현재 pose, lane_change_active_, zone_node_ranges (parameter).
- 출력: PathTrackingState 메시지 + zone Bool.

**P2.2** Shadow mode publish
- 새 토픽 (`/path_tracking_state_v2`, `/in_lane_change_zone_v2`) 으로 동시 publish.
- edge_tracker 살아있는 채로 둘 다 bag 기록.

**P2.3** Bag 비교
- path_index 시퀀스 동일성, in_lane_change_zone timing 동일성, s_on_path 수치 동등성 확인.
- 차이 시 휴리스틱(jump_max, prev_index window, CHANGING-mode forward-only) 보강.

**검증 항목**:
- lane_change zone 진입/이탈 timing
- jump_max clamp 동작 (pose 가 튀었을 때 path index 가 동일하게 clamp)
- ROI 시작 index 동등성
- s_on_path 수치 동등 (clamp 경계 영향)

### PR-3 — edge_tracker cutover

**P3.1** 토픽 이름 정식 전환
- v2 → 정식 이름 (`/path_tracking_state`, `/in_lane_change_zone`).
- consumer 측 yaml 변경 없이 그대로.

**P3.2** edge_tracker.py 제거
- sim.launch.py 에서 `edge_tracker` 등록 제거.
- `planning_2/scripts/edge_tracker.py` 파일 삭제.
- `planning_2/config/sim_lane_change.yaml` 의 `edge_tracker` 섹션 삭제 (또는 global_planning parameter 로 이전).

**P3.3** dead 토픽 제거
- `/track_path_node_ids` publisher 제거 → 내부 `cached_node_ids_` 만 사용.
- `/track_path_edge_ids` 는 PR-1.3 에서 이미 제거.

**효과**:
- 노드 -1 (Python 프로세스)
- 토픽 -2 (`/track_path_node_ids`, edge_tracker 의 두 publish 의 source)
- DDS hop -1단 (zone, path 정보 모두)
- self-loop 해소
- source-of-truth 단일화

### PR-4 — Zone 신호 단일화 (PathTrackingState 정리)

**P4.1** `PathTrackingState.in_lane_change_zone` 필드 deprecate
- global_planning 이 publish 시 zone 필드를 채우되, obstacle_roi_filter 가 더 이상 fallback 으로 사용 안 함.

**P4.2** obstacle_roi_filter fallback 로직 제거
- [obstacle_roi_filter.py:412-432](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L412) 의 `_path_lane_change_zone_status` 단순화 → Bool 토픽만 사용.

**효과**:
- obstacle_roi_filter callback 단일화
- race 가능성 제거
- 코드 단순화

### PR-5 — `lane_pf_localizer` remap 제거 (의미 정리)

**P5.1** LanePF YAML 의 path topic 을 ROS 파라미터로 override 가능하게 수정.

**P5.2** [bfmc_global_follow.launch.py:109](../launch/bfmc_global_follow.launch.py#L109) 의 remap 제거, 파라미터로 `/control_path` 직접 지정.

→ **CPU/latency 영향 없음.** 가독성/유지보수성 개선.

### PR-6 (옵션) — Debug publish 가드

- `/global_pose_pf_raw`, `/global_pose_pf_path_filtered`, `/global_pose_gps_raw`, `/debug/bev_image`, `/locked_obstacle_markers` 등은 `use_rviz=true` 또는 `publish_debug=true` 일 때만 발행.
- BEV image 등 큰 메시지의 직렬화 비용 절감.

---

## 9. 구체적 효과 추정

| PR | 노드 -1 | 토픽 dead 제거 | DDS hop -1 | CPU 추정 | 위험도 |
|---|---|---|---|---|---|
| PR-1 | 0 (옵션 1: tracking_node 빠짐) | -1 (`/track_path_edge_ids`) | 0 | **+ 큰 이득** (tracking_node 제거 시) | 매우 낮음 |
| PR-2 | 0 (shadow only) | 0 | 0 | 0 (덧셈, 검증용) | 낮음 |
| PR-3 | -1 (edge_tracker) | -1~2 (`/track_path_node_ids` + 옵션) | -1 (zone, path 정보) | 작음 (Python 노드 1개) | 중 (회귀 검증 통과 후) |
| PR-4 | 0 | 0 (필드 deprecate) | 0 | 매우 작음 | 낮음 |
| PR-5 | 0 | 0 | 0 | 0 | 낮음 |
| PR-6 | 0 | 0 | 0 | 작음 (debug msg 직렬화) | 낮음 |

**최대 누적 효과 (PR-1+3 만 적용해도)**:
- 노드 -2 (`tracking_node`, `edge_tracker`)
- 토픽 -2 (`/track_path_edge_ids`, `/track_path_node_ids`)
- DDS hop -1단
- Self-loop 해소
- CPU: tracking_node Kalman + edge_tracker Python interpreter 회수

---

## 10. 측정 우선 (CLAUDE.md 원칙)

이 문서의 추정치는 **실측 안 함**. PR 들어가기 전 다음을 측정하면 우선순위 재평가에 도움:

```bash
# 각 토픽의 평균 latency
ros2 topic delay /path_tracking_state
ros2 topic delay /in_lane_change_zone
ros2 topic delay /global_pose

# 노드별 CPU
top -p $(pgrep -d',' -f 'tracking_node|edge_tracker|obstacle_roi_filter|global_planning|global_control_node|LanePFLocalizer|obj_detect|ipm_lane_detection_cpp')

# 또는 ros2 wrapper
htop -p $(pgrep -d',' -f 'tracking_node|edge_tracker|obstacle_roi_filter')
```

특히:
1. **tracking_node 의 실제 CPU%**: 이 분석은 "어쨌든 결과 안 쓰임 → 100% 낭비" 라는 논리. 실측치가 작으면 PR-1.1 우선순위는 그대로지만 효과는 추정보다 작을 수 있음.
2. **edge_tracker latency**: pose 발행 시점 ↔ /path_tracking_state 도달 시점 차이. 1ms 미만이면 PR-3 의 latency 이득이 마케팅 수준일 수 있음.
3. **lane_change 응답성**: edge_tracker 흡수 전후로 zone 진입/이탈 reaction time 변화. ROS bag 비교가 핵심 검증.

---

## 11. 정리 — 사용자 관점 권장 순서

1. **즉시 (오늘)**: PR-1 (`tracking_node` 빼기 + lookahead false + dead pub 제거). **무위험 + tracking_node 즉시 회수**.
2. **단기 (1주)**: 측정 (§10). 효과 정량화 후 PR-2/3 진행 여부 결정.
3. **중기 (2~3주)**: PR-2 shadow mode → PR-3 cutover. 회귀 검증 통과 후.
4. **마무리**: PR-4 (zone 단일화), PR-5 (remap 정리), PR-6 (debug 가드).

각 PR 은 독립적이고 retraceable. 어느 단계든 회귀 발견 시 직전 PR revert 가능.
