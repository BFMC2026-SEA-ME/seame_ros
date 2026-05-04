---
title: global_planning.cpp 코드 리뷰 — 함수별/파라미터별 상세 분석
target_file: src/planning/src/global_planning.cpp
launch_file: launch/bfmc_global_follow.launch.py
date: 2026-04-27
last_updated: 2026-04-30
status: bfmc_global_follow.launch.py 기준
---

# global_planning.cpp 코드 리뷰

## 변경 이력

| 일자 | 변경 | 영향 섹션 |
|------|------|----------|
| 2026-04-27 | 최초 작성 | 전체 |
| 2026-04-30 | **Highway zone fallback 추가** — `PathProgressTracker` 가 `lane_change_node_ranges` + `highway_node_ranges` 두 zone 동시 추적. `on_pose` 반환을 `pair<bool,bool>` → `ZoneResult{in_lane_change_zone, in_highway_zone, valid}` 로 변경. `node_in_any_range` 를 ranges 인자 받는 static 일반화. `/in_highway_zone` (Bool) publisher 추가. yaml `highway_node_ranges` 신규 파라미터 (sim: `"444 462 483 501 464 482 502 520"`, lab: `"48 60"`). 빈 문자열일 때는 항상 false라 기존 동작 100% 유지. 상세 계획: [`highway_zone_plan.md`](highway_zone_plan.md). | §0, §0.2, §1.2, §2.2, §3.4, §3.9, §4.2, §4.10, §5.1 |
| 2026-05-01 | **Local mode 일괄 제거** (commit `1e6fdef` "delete local_mode"). `PlanningMode::Local` enum 항목 삭제 → 모드는 `Default / ClickNode / Parking` 3개만. 다음이 모두 코드에서 제거됨: `/local_path` 구독자 (`local_path_sub_`, `on_local_path`, `set_active_path_from_local`), `/lane_change_started` / `/lane_return_completed` 구독자 (`lane_change_started_sub_`, `lane_return_completed_sub_`, `on_lane_change_started`, `on_lane_return_completed`), 멤버 변수 `local_path_cache_` / `local_edge_ids_` / `local_node_ids_` / `local_path_valid_` / `lane_change_active_` / `local_active_` / `global_resume_min_index_` / `pre_lane_change_mode_` / `enable_lane_change_switch_`, yaml 파라미터 `planning_local_path_topic` / `planning_lane_change_started_topic` / `planning_lane_return_completed_topic` / `planning_enable_lane_change_switch`. 차선 변경은 이제 obstacle_roi_filter ↔ global_planning in-process patch (`/planning/locked_obstacle_state` 단일 채널) 로만 처리. 상세: [`local_path_removal_plan.md`](local_path_removal_plan.md). | §0, §0.2, §1.1, §3.2, §3.4, §3.8, §3.9, §4.2, §4.7, §4.10, §6.1, §6.3 |
| 2026-05-04 | **TUNNEL / FOG / RAMP zone 추가 (pose 기반 event publisher)** — `PathProgressTracker::Config` 에 `tunnel_node_ranges`, `fog_node_ranges`, `ramp_node_ranges` 3개 추가. `ZoneResult` 에 `in_tunnel_zone`, `in_fog_zone`, `in_ramp_zone` 3개 필드 추가. `on_pose()` 멤버십 검사 3줄 추가. `/in_tunnel_zone`, `/in_fog_zone`, `/in_ramp_zone` (Bool) publisher 3개 신규. yaml declare 는 `load_zone_ranges` 람다로 묶어 lane_change/highway 와 동일 포맷. 빈 문자열 default 라 기존 동작 100% 유지. 책임 경계: 판정=global_planning (node_id 멤버십), 발행=obstacle_roi_filter (rising edge 시 `/obstacle_roi/event_xy` 에 String 1회). 상세 계획: [`pose_zone_event_plan.md`](pose_zone_event_plan.md). | §0, §0.2, §1.2, §2.2, §3.4, §4.2 |
| 2026-05-04 | **TUNNEL / FOG / RAMP zone 추가 (pose 기반 event publisher)** — `PathProgressTracker::Config` 에 `tunnel_node_ranges`, `fog_node_ranges`, `ramp_node_ranges` 3개 추가. `ZoneResult` 에 `in_tunnel_zone`, `in_fog_zone`, `in_ramp_zone` 3개 필드 추가. `on_pose()` 멤버십 검사 3줄 추가. `/in_tunnel_zone`, `/in_fog_zone`, `/in_ramp_zone` (Bool) publisher 3개 신규. yaml declare 는 `load_zone_ranges` 람다로 묶어 lane_change/highway 와 동일 포맷. 빈 문자열 default 라 기존 동작 100% 유지. 책임 경계: 판정=global_planning (node_id 멤버십), 발행=obstacle_roi_filter (rising edge 시 `/obstacle_roi/event_xy` 에 String 1회). 상세 계획: [`pose_zone_event_plan.md`](pose_zone_event_plan.md). | §0, §0.2, §1.2, §2.2, §3.4, §4.2 |

## 0. 개요

`global_planning_node` 는 BFMC 자율주행 스택의 path 계획 + 발행의 중심 노드. 단일 C++ 클래스 `GlobalPlanningNode` (3700+ LoC) 안에 다음 책임을 집약:

1. **그래프 + Path 로드** — GraphML 또는 precomputed CSV 에서 path 로드, smoothing 적용
2. **A* 경로 계획** — click_node 모드에서 시작/목표 노드 사이 path 탐색
3. **Default mode connector** — 차량 manual/GPS 시작 위치를 cached_path_ 시작점에 연결하는 입경로 (entry connector) 자동 생성
4. **Path 발행** — `/global_path` (CSV 원본, 불변), `/control_path` (제어용, patch 반영)
5. **In-process patch** — 차량 앞 장애물 (`/planning/locked_obstacle_state`) 받아 selected_path_ 위에 lateral shift window 생성/관리
6. **PathProgressTracker (zone)** — 매 pose 마다 cached_path_ 안 nearest index 계산해 5 zone (lane_change/highway/tunnel/fog/ramp) 멤버십을 `/zone_states` (`seame_msgs/ZoneStates` — 5 bool + Header) 단일 메시지로 동시 발행 (edge_tracker 흡수, ~30Hz). highway zone 은 표지판 감지 실패 시에도 path 진행으로 highway_mode 자동 ON/OFF 시키는 fallback (2026-04-30 추가). tunnel/fog/ramp 는 obstacle_roi_filter 가 구독해 rising edge 시 `/obstacle_roi/event_xy` 에 String event 1회 발행 (2026-05-04 추가). 2026-05-04 후속: 기존 5 Bool 토픽 → `/zone_states` 1개로 통합 (atomicity + 가독성).
7. **모드 전환** — Default / ClickNode / Parking 3개 모드 + parking 이벤트 토픽 (`Local` 모드는 2026-05-01 제거 — 차선 변경은 in-process patch 로 처리)

### 0.1 launch 파일 (bfmc_global_follow.launch.py) 에서 주입되는 파라미터 source

global_planning_node 는 3 개 파라미터 source 를 받음:

| Source | 위치 | 내용 |
|--------|------|------|
| **`config_bfmc.yaml`** | `src/Params/config_bfmc.yaml` (top-level keys) | global_planning + global_control 공용 설정. yaml `load_config()` 가 `config_file` 파라미터로 받은 경로에서 직접 파싱 |
| **`obstacle_path_patcher.yaml`** | `src/Params/obstacle_path_patcher.yaml` (`/**:` ros__parameters) | in-process patch 파라미터 (이전 patcher 노드 yaml 이식) |
| **`sim_lane_change.yaml` / `lab_lane_change.yaml`** | `src/Params/{sim,lab}_lane_change.yaml` (`global_planning_node:` ros__parameters) | PathProgressTracker zone 파라미터 + `lane_change_node_ranges` + `highway_node_ranges`. launch arg `lane_change_params_file` 로 sim↔lab 전환. yaml 명칭은 lane_change 시절 그대로 유지 (highway zone 도 같은 트래커 + 같은 파일에 모음) |

### 0.2 토픽 그래프

```
[Subscribers]                             [Publishers]
/global_pose ──┐                          ├── /global_path (cached_path_, 불변)
/odometry/filtered                         ├── /control_path (selected_path_ or patch)
/gps (use_gps=true 시)                    ├── /zone_states (seame_msgs/ZoneStates, ~30Hz)
/global_planning/goal_node_id              │     5 bool: in_lane_change/highway/
/parking/mode_enter, /parking/mode_exit    │            tunnel/fog/ramp_zone + Header
/planning/locked_obstacle_state ───────┐  ├── /global_planning/start_goal (latched String)
        └► (in-process patch 생성       │  └── /global_planning/start_goal_markers (옵션)
            → /control_path 갱신)        │

[2026-05-04 통합] /in_lane_change_zone, /in_highway_zone, /in_tunnel_zone,
                  /in_fog_zone, /in_ramp_zone (5 std_msgs/Bool) → /zone_states
                  (seame_msgs/ZoneStates) 1개. atomicity + 가독성 이득.
[2026-05-01 제거] /local_path, /lane_change_started, /lane_return_completed
                  Local 모드 폐기 — 차선 변경은 /planning/locked_obstacle_state 로 단일화
```

### 0.3 외부 의존

- **GraphML**: `src/map/bfmc/track2.graphml` (click_node 모드)
- **Precomputed path CSV**: `src/map/bfmc/precomputed_path_91.csv` (default 모드)
- **Parking path CSV**: 옵션
- **TF**: `map → odom` 정적 변환 발행 (publish_map_odom_tf=true 시)

---

## 1. 파라미터 카테고리

### 1.1 ROS launch 파라미터 (선언 in 생성자, default 코드 내장)

| Parameter | Type | Default | 의미 |
|-----------|------|---------|------|
| `config_file` | string | `"src/Params/config.yaml"` | yaml 경로. launch 가 `config_bfmc.yaml` 으로 override |
| `planning_mode` | string | `"default"` | `default` / `click_node` / `local` / `parking` |
| `use_gps` | bool | false | GPS 사용 여부 |
| `gps_topic` | string | `/gps` | GPS topic 이름 |
| `planning_manual_start_enabled` | bool | false | manual_start_x/y 사용 여부 |
| `planning_manual_start_x` | double | 0.0 | default 모드 manual 시작 x [m] |
| `planning_manual_start_y` | double | 0.0 | default 모드 manual 시작 y [m] |
| `planning_default_start_match_dist_m` | double | 0.30 | manual/GPS 시작이 path_start 와 이 거리 안이면 즉시 cached_path_ 따라감 |
| `planning_default_connector_merge_dist_m` | double | 0.35 | 차량이 path_start 까지 이 거리 안에 들어왔을 때 connector "merge confirmed" |
| `planning_default_connector_trim_search_dist_m` | double | 2.0 | connector 빌드 시 cached_path_ 시작 부근 nearest 검색 prefix 거리 |
| `publish_map_odom_tf` | bool | true | map→odom 정적 TF 발행 여부 |
| `map_odom_use_path_yaw` | bool | true | TF yaw 를 path_start 의 heading 으로 |
| `map_odom_x_offset` / `_y_offset` / `_yaw_offset` | double | 0.0 | TF 추가 오프셋 (수동 캘리브) |
| `publish_start_goal_markers` | bool | true | RViz 용 start/goal marker 발행 |

### 1.2 PathProgressTracker (zone) 파라미터 — **`sim_lane_change.yaml`** 또는 **`lab_lane_change.yaml`** 의 `global_planning_node:` 블록

| Parameter | Default | 의미 |
|-----------|---------|------|
| `zone_window_size` | 80 | windowed nearest search 반경 (prev_index ± window) |
| `zone_jump_max` | 80 | 인접 frame 간 인덱스 점프 최대값 (clamp) |
| `zone_reacquire_dist_threshold` | 1.0 m | nearest 거리가 이보다 크면 global search 로 재탐색 |
| `lane_change_node_ranges` | `""` | "151 163 165 176 ..." 형식의 pair 시퀀스. cached_node_ids[idx] 가 어느 [start,end] 안에 있으면 in_lane_change_zone=true. 빈 문자열이면 zone 항상 false (warn 로그) |
| `highway_node_ranges` (2026-04-30 추가) | `""` | 동일 포맷의 highway 구간 pair 시퀀스. cached_node_ids[idx] 멤버십 → in_highway_zone=true. 빈 문자열이면 zone 항상 false (info 로그). 현재 sim 기본값: `"444 462 483 501 464 482 502 520"`, lab 기본값: `"48 60"` |
| `tunnel_node_ranges` (2026-05-04 추가) | `""` | 동일 포맷. cached_node_ids[idx] 멤버십 → in_tunnel_zone=true. 빈 값이면 항상 false (info 로그). 빈 값일 때 obstacle_roi_filter 의 TUNNEL event 도 자동 비활성. sim 기본값: `"155 160 169 173"`, lab 기본값: 빈 값 (실측 후 채울 것) |
| `fog_node_ranges`    (2026-05-04 추가) | `""` | 동일 포맷. in_fog_zone 산출. sim 기본값: `"115 116 127 128"` |
| `ramp_node_ranges`   (2026-05-04 추가) | `""` | 동일 포맷. in_ramp_zone 산출. sim 기본값: `"430 435 412 417"` |

### 1.3 Patch 파라미터 — **`obstacle_path_patcher.yaml`** 의 `/**:` 블록

| Parameter | Default | 단위 | 의미 |
|-----------|---------|------|------|
| `patch_target_offset_m` | 0.41 | m | patch shift 의 최대 폭 (lateral) |
| `patch_entry_ramp_m` | 0.6 | m | patch 시작 부분 ramp (smootherstep) 길이 |
| `patch_return_ramp_m` | 0.6 | m | patch 끝 부분 복귀 ramp 길이 |
| `patch_front_clear_m` | 0.8 | m | 장애물 앞에 추가 clearance |
| `patch_rear_clear_m` | 0.25 | m | 장애물 뒤에 추가 clearance |
| `patch_ego_length_m` | 0.37 | m | 차량 길이 (반영해서 clearance 계산) |
| `patch_default_obstacle_length_m` | 0.40 | m | 장애물 length 정보 없을 때 기본값 |
| `patch_min_obstacle_ahead_m` | 0.12 | m | 장애물이 차량보다 이만큼 앞에 있어야 patch 활성화 |
| `patch_max_obstacle_ahead_m` | 1.750 | m | 장애물이 너무 멀면 patch 안 만듦 |
| `patch_min_window_m` | 0.80 | m | patch window 의 최소 arc length |
| `patch_backtrack_allow_m` | 0.00 | m | 장애물이 차량 뒤에 있어도 이만큼 까진 허용 |
| `patch_extra_leadin_m` | 0.50 | m | patch 시작점을 차량 쪽으로 추가로 당기는 거리 (lookahead 빠른 반응용) |
| `patch_obstacle_timeout_sec` | 0.60 | s | locked_obstacle 갱신 타임아웃 |
| `patch_min_hold_sec` | 8.0 | s | patch 활성화 후 최소 유지 시간 (early clear 방지) |
| `patch_max_lifetime_sec` | 12.0 | s | patch 강제 만료 시간 |
| `patch_lock_loss_hold_sec` | 1.0 | s | locked_obstacle 끊긴 후 lock_lost 진단 ts |
| `patch_clear_confirm_sec` | 0.8 | s | patch clear 확정 대기 시간 (debounce) |
| `patch_completion_margin_m` | 0.20 | m | 차량이 patch_end_s 를 이만큼 지나면 자동 완료 |
| `patch_force_left_for_blocking` | true | — | blocking_candidate 일 때 항상 좌측 회피 강제 |
| `stop_outside_zone_enabled` | true | — | zone 밖 장애물에 대해선 patch 안 만듦 (대신 obstacle_roi_filter STOP) |

### 1.4 Yaml `config_bfmc.yaml` 에서 `load_config()` 가 읽는 키 (global_planning 부분만)

| Key (planning_*) | Type | Default | 의미 |
|------------------|------|---------|------|
| `planning_start_node_id` | string | `"1"` | click_node 모드 기본 start node (default: `"263"`) |
| `planning_goal_node_id` | string | `"47"` | 기본 goal node (default yaml: `"244"`) |
| `planning_graphml_path` | string | — | GraphML 파일 경로 |
| `planning_default_path_file` | string | — | default mode CSV 경로 |
| `planning_parking_path_file` | string | — | parking mode CSV |
| `planning_default_path_frame` | string | `map` | precomputed path 의 frame_id |
| `planning_start_pose_topic` | string | `/global_pose` | external start pose source (PF) |
| `planning_gps_topic` | string | `/gps` | GPS topic |
| `planning_goal_topic` | string | `/global_planning/goal_node_id` | click_node 의 외부 goal 입력 |
| `planning_parking_mode_enter_topic` / `_exit_topic` | string | `/parking/mode_enter` / `_exit` | parking mode 전환 |
| `planning_replan_rate_hz` | double | 0.0 | 0 이면 이벤트 기반, > 0 이면 주기적 replan |
| ~~`planning_local_path_topic`~~ | — | — | **제거됨 (2026-05-01)** — Local 모드 폐기 |
| ~~`planning_lane_change_started_topic`~~ | — | — | **제거됨 (2026-05-01)** |
| ~~`planning_lane_return_completed_topic`~~ | — | — | **제거됨 (2026-05-01)** |
| ~~`planning_enable_lane_change_switch`~~ | — | — | **제거됨 (2026-05-01)** |
| `planning_path_file_apply_smoothing` | bool | false | precomputed CSV 도 smoothing 다시 적용? |
| `planning_smoothing_iterations` | int | 1 | smoothing 반복 횟수 |
| `planning_smoothing_method` | string | `bspline` | `none` / `chaikin` / `cubic` / `catmull` / `bspline` |
| `planning_spline_sample_ds` | double | 0.01 | spline 재샘플링 간격 [m] |
| `planning_spline_alpha` | double | 0.5 | Catmull-Rom alpha (0.5 = centripetal) |
| `planning_map_frame` | string | `map` | TF map frame id |
| `planning_odom_frame` | string | `odom` | TF odom frame id |
| `planning_odom_topic` | string | `/odometry/filtered` | odometry topic |
| `planning_max_turn_deg` | double | 120 | A* 에서 인접 edge 사이 회전 한계 (degree) |
| `planning_forbid_backtrack` | bool | true | A* backtrack 금지 |
| `planning_turn_penalty` | double | 0.0 | A* 회전 cost 가중치 |

코드 패턴: `load_string`, `load_bool`, `load_int`, `load_double` 람다가 fallback 키 (`planning_X` 또는 `X` 둘 다) 를 시도. legacy yaml 호환.

---

## 2. 클래스 구조

### 2.1 작은 struct/enum

| 이름 | 위치 | 용도 |
|------|------|------|
| `NodeXY` | [L51](src/planning/src/global_planning.cpp#L51) | 그래프 노드 좌표 `{x, y}` |
| `Edge` | [L56](src/planning/src/global_planning.cpp#L56) | 그래프 인접 edge `{to, w}` |
| `EdgeKey` | [L61](src/planning/src/global_planning.cpp#L61) | (src, dst) pair, edge_id 매핑용 |
| `EdgeKeyHash` | [L69](src/planning/src/global_planning.cpp#L69) | unordered_map 해시 |
| `PlanningMode` (enum) | (다른 헤더) | `Default` / `ClickNode` / `Local` / `Parking` |

### 2.2 PathProgressTracker (별도 클래스, [L317-424](src/planning/src/global_planning.cpp#L317-L424))

edge_tracker.py 의 KEEP_LANE 알고리즘을 1:1 이식. `cached_path_` 위에서 차량 nearest index 추적 + node_id 멤버십으로 zone 판정.

```cpp
class PathProgressTracker {
  struct Config {
    int    window_size{80};
    int    jump_max{80};
    double reacquire_dist_threshold{1.0};
    std::vector<std::pair<int, int>> lane_change_node_ranges;
    std::vector<std::pair<int, int>> highway_node_ranges;     // 2026-04-30 추가
    std::vector<std::pair<int, int>> tunnel_node_ranges;      // 2026-05-04 추가
    std::vector<std::pair<int, int>> fog_node_ranges;         // 2026-05-04 추가
    std::vector<std::pair<int, int>> ramp_node_ranges;        // 2026-05-04 추가
  };
  struct ZoneResult {                                          // 2026-04-30 추가
    bool in_lane_change_zone{false};
    bool in_highway_zone{false};
    bool in_tunnel_zone{false};                                // 2026-05-04 추가
    bool in_fog_zone{false};                                   // 2026-05-04 추가
    bool in_ramp_zone{false};                                  // 2026-05-04 추가
    bool valid{false};
  };
  void set_config(const Config& cfg);
  void set_path(const std::vector<Point>& pts, const std::vector<int>& node_ids);
  bool empty() const;
  ZoneResult on_pose(double x, double y);                      // 반환 타입 변경
private:
  std::pair<int, double> find_nearest_index(double x, double y) const;
  std::pair<int, double> global_search(double x, double y) const;
  std::pair<int, double> window_search(double x, double y, int start, int end) const;
  static bool node_in_any_range(                               // ranges 인자 받는 일반화
    int node_id,
    const std::vector<std::pair<int, int>>& ranges);
  Config cfg_;
  std::vector<Point> points_;
  std::vector<int> node_ids_;
  std::optional<int> prev_index_;
};
```

알고리즘:
1. `find_nearest_index`: prev_index 가 있으면 ±window_size 윈도우 검색, 없으면 global_search
2. nearest 거리가 `reacquire_dist_threshold` 초과 시 global_search 로 재탐색
3. `prev_index` 와 차이가 `jump_max` 초과 시 clamp
4. `cached_node_ids_[idx]` 의 node_id 를 5개 ranges 에 각각 멤버십 체크 (동일 `node_in_any_range` 헬퍼 재사용):
   - `lane_change_node_ranges` 안 → `in_lane_change_zone=true`
   - `highway_node_ranges` 안 → `in_highway_zone=true`
   - `tunnel_node_ranges` 안 → `in_tunnel_zone=true` (2026-05-04 추가)
   - `fog_node_ranges` 안 → `in_fog_zone=true` (2026-05-04 추가)
   - `ramp_node_ranges` 안 → `in_ramp_zone=true` (2026-05-04 추가)
5. `ZoneResult{in_lc, in_hw, in_tunnel, in_fog, in_ramp, valid=true}` 반환. on_pose 호출부 (on_start_pose) 가 5개 zone 을 `seame_msgs/ZoneStates` 단일 메시지로 묶어 `/zone_states` 1회 발행 (2026-05-04 통합). tunnel/fog/ramp 는 obstacle_roi_filter 가 메시지 콜백 안에서 rising edge 검출 → `/obstacle_roi/event_xy` String 1회. lane_change/highway 는 obstacle_roi_filter 의 의사결정 게이트로 사용 — 같은 메시지에서 필드만 다르게 읽음

### 2.3 GlobalPlanningNode (메인 클래스, [L429-3540](src/planning/src/global_planning.cpp#L429))

생성자 + ~50개 멤버 함수 + ~80개 멤버 변수.

---

## 3. 멤버 변수 카테고리

### 3.1 Graph (불변, 로드 후 read-only)
- `nodes_` — `node_id → NodeXY` 맵 (그래프 노드)
- `adj_` — `node_id → vector<Edge>` (인접 edge)
- `edge_id_map_` — `(src, dst) → edge_id` (edge id ↔ pair 변환)

### 3.2 Path 캐시 (state)
- **`cached_path_`** — CSV 또는 GraphML A* 결과의 원본 path. **불변** 가정 (replan 시에만 갱신). `/global_path` 로 발행.
- `cached_edge_ids_`, `cached_node_ids_` — cached_path_ 와 같은 size, 각 점이 속한 edge/node id
- **`selected_path_`** — 실제 따라가는 path. connector + cached merge 결과 또는 cached 만. `/control_path` (또는 patch_path_cache_) 로 발행. (**2026-05-01**: local_path 케이스 제거)
- `selected_edge_ids_`, `selected_node_ids_` — selected_path_ 와 size 일치
- **`connector_offset_idx_`** — selected_path_ 안에서 cached_path_ 시작 인덱스. **옵션 B* 안전망**: connector 절단 후에도 selected_path_ 는 통째 유지하되, patch nearest search 가 connector 영역 (0..connector_offset_idx_-1) 으로 점프 안 하도록 lower bound 로 사용
- ~~`local_path_cache_`, `local_edge_ids_`, `local_node_ids_`~~ — **제거됨 (2026-05-01)** Local 모드 폐기로 멤버 변수 자체 삭제
- ~~`local_path_valid_`, `lane_change_active_`, `local_active_`, `global_resume_min_index_`~~ — **제거됨 (2026-05-01)** local mode state machine 자체 삭제

### 3.3 Patch state ([L3568-3605](src/planning/src/global_planning.cpp#L3568))
- `patch_path_cache_` — patch 적용된 path (selected_path_ 의 lateral shift 사본)
- `patch_path_active_` — patch 활성 여부
- `patch_track_id_` — 현재 patch 의 obstacle track id
- `patch_end_s_` — patch window 의 끝 arc length (완료 판정용)
- `patch_base_path_uid_` — patch 빌드 시점의 selected_path_ uid (path 변경 감지용)
- `patch_applied_stamp_` / `patch_last_lock_valid_stamp_` — lifecycle 타임스탬프
- `patch_clear_pending_` / `patch_clear_candidate_stamp_` / `patch_clear_reason_` — debounced clear
- `prev_patched_range_` — 이전 patch window 의 (start_idx, end_idx) (재빌드 시 원복용)

### 3.4 Locked obstacle + zone state
- `latest_locked_obstacle_` — 가장 최근 받은 ObstacleState
- `last_locked_obstacle_stamp_` — 수신 시각
- `in_lane_change_zone_` — PathProgressTracker 가 매 pose 마다 갱신. `patch_stop_outside_zone_enabled_` 게이트로 patch 활성 조건
- `in_highway_zone_` (2026-04-30 추가) — PathProgressTracker 가 매 pose 마다 갱신. node 가 `highway_node_ranges` 안일 때 true. `/in_highway_zone` Bool 토픽으로 외부 노드 (obstacle_roi_filter) 가 사용해 highway_mode 자동 ON/OFF (표지판 fallback)
- `in_tunnel_zone_` / `in_fog_zone_` / `in_ramp_zone_` (2026-05-04 추가) — PathProgressTracker 가 매 pose 마다 갱신. 각각 `tunnel_node_ranges` / `fog_node_ranges` / `ramp_node_ranges` 멤버십. obstacle_roi_filter 가 `/in_*_zone` Bool 을 구독해 rising edge 시 `/obstacle_roi/event_xy` 에 `"TUNNEL,x,y"` / `"FOG,x,y"` / `"RAMP,x,y"` String 을 1회 발행 (현재 pose 의 (x,y) 박음). 본 노드 내부 동작에는 영향 없음 (publish-only 신호)

### 3.5 PathProgressTracker
- `path_progress_tracker_` — 위 클래스 인스턴스
- `path_progress_tracker_uid_` — set_path 호출 게이트 (cached_path_ uid 변경 감지)

### 3.6 Mode + connector state ([L3650-3656](src/planning/src/global_planning.cpp#L3650))
- `default_connector_resolved_` — connector 빌드 시도가 끝났는지 (성공 / 실패 모두)
- `default_connector_active_` — connector 가 selected_path_ 에 들어가 있고 차량이 통과 전
- `default_connector_activation_stamp_` / `_valid_` — connector 시작 시각 (early-merge 방지)
- `default_connector_fresh_pose_updates_` — connector 활성 후 새 pose 받은 횟수
- `default_connector_min_active_s_` (0.30s), `default_connector_min_fresh_pose_updates_` (2) — merge confirm 게이트
- `default_path_start_node_id_` — cached_path 시작 부근 nearest node id

### 3.7 Map TF state ([L3623-3638](src/planning/src/global_planning.cpp#L3623))
- `map_tf_initialized_`, `map_tf_x_/y_/yaw_/c_/s_` — odom→map 변환 (cos/sin 캐시)
- `map_odom_published_` — static TF 한 번만 발행
- `map_odom_*_offset_` — 사용자 캘리브 오프셋

### 3.8 Mission state
- `pre_parking_mode_` — parking 모드 전환 시 복귀용 이전 모드 저장 (`pre_lane_change_mode_` 는 2026-05-01 제거)
- `latest_start_pose_`, `latest_gps_start_pose_`, `latest_odom_` — pose source 들
- `has_external_start_pose_` — `/global_pose` 가 한 번이라도 왔는지 (없으면 odom→map 변환으로 fallback)
- ~~`enable_lane_change_switch_`~~ — **제거됨 (2026-05-01)**

### 3.9 ROS handles
- `path_pub_`, `control_path_pub_`, `zone_states_pub_` (2026-05-04 통합 — 기존 `in_lane_change_zone_pub_`, `in_highway_zone_pub_`, `in_tunnel_zone_pub_`, `in_fog_zone_pub_`, `in_ramp_zone_pub_` 5개 Bool publisher 가 `seame_msgs::msg::ZoneStates` 단일 publisher 로 통합됨), `start_goal_pub_`, `start_goal_marker_pub_`
- `start_pose_sub_`, `gps_pose_sub_`, `goal_sub_`, `parking_mode_enter_sub_`, `parking_mode_exit_sub_`, `odom_sub_`, `locked_obstacle_sub_`
- ~~`local_path_sub_`, `lane_change_started_sub_`, `lane_return_completed_sub_`~~ — **제거됨 (2026-05-01)** Local 모드 폐기
- `static_tf_broadcaster_`
- `timer_` (2 Hz `on_timer`), `retry_timer_` (1 Hz, 그래프 로드 재시도), `replan_timer_` (옵션, 주기적 replan)

---

## 4. 함수 카테고리별 분석

### 4.1 자유 함수 (utility, 익명/static)

| 함수 | 위치 | 내용 |
|------|------|------|
| `dist2d(x1,y1,x2,y2)` | [L78](src/planning/src/global_planning.cpp#L78) | 2D Euclidean |
| `angle_between(v1, v2)` | [L86](src/planning/src/global_planning.cpp#L86) | 두 벡터 사이 각도 [rad] |
| `chaikin_smooth(pts, iters)` | [L98](src/planning/src/global_planning.cpp#L98) | Chaikin corner-cutting smoothing |
| `catmull_rom_spline(pts, sample_ds, alpha)` | [L123](src/planning/src/global_planning.cpp#L123) | Catmull-Rom 보간 (alpha=0.5 = centripetal) |
| `bspline_smooth(pts, sample_ds)` | [L190](src/planning/src/global_planning.cpp#L190) | B-spline 보간 (3차) |
| `local_name`, `first_child_by_local`, `children_by_local` | [L243-269](src/planning/src/global_planning.cpp#L243) | XML namespace 무시 헬퍼 (GraphML 파서) |
| `resolve_graphml_path_default()` | [L271](src/planning/src/global_planning.cpp#L271) | 환경변수/기본 경로 fallback |
| `resolve_repo_relative_path(config_path, raw_path)` | [L285](src/planning/src/global_planning.cpp#L285) | 상대경로 해결 (config_file 위치 기준) |

### 4.2 부팅/초기화

#### `GlobalPlanningNode::GlobalPlanningNode()` ([L432-665](src/planning/src/global_planning.cpp#L432))

생성자에서 다음 순서:
1. `config_file` 파라미터 선언 → `load_config()` 호출 (yaml 파싱)
2. graphml_path_ fallback (yaml 미지정 시 환경변수)
3. ROS launch 파라미터 (planning_mode, manual_start_*, map_odom_*) declare
4. `static_tf_broadcaster_` 초기화 (publish_map_odom_tf=true 시)
5. **Publisher** 생성:
   - `/global_path` (transient_local + reliable, KeepLast(1))
   - `/control_path` (동일)
   - `/zone_states` (`seame_msgs/ZoneStates`, KeepLast(10)) — 2026-05-04 통합. 5 bool 필드 + Header. publish 시 `header.stamp = pose msg.header.stamp` 사용 → atomicity (한 시점 5 zone 일관성) + 단일 timestamp
   - `/global_planning/start_goal` (transient_local + reliable, latched String)
   - `/global_planning/start_goal_markers` (옵션)
6. **Subscriber** 생성:
   - start_pose, gps (옵션), goal, parking_mode_*, odom
   - `/planning/locked_obstacle_state` (KeepLast(20), reliable) — in-process patch 입력
   - ~~local_path, lane_change_started, lane_return_completed~~ — 2026-05-01 제거 (Local 모드 폐기)
7. **PathProgressTracker config** 로드: `zone_window_size`, `zone_jump_max`, `zone_reacquire_dist_threshold`, `lane_change_node_ranges`, `highway_node_ranges` (2026-04-30 추가), `tunnel_node_ranges` / `fog_node_ranges` / `ramp_node_ranges` (2026-05-04 추가). `parse_node_ranges()` 헬퍼는 모든 파라미터에 동일 사용. tunnel/fog/ramp 는 `load_zone_ranges` 람다로 묶어 처리 (declare + parse + log). 빈 문자열일 때 lane_change 는 WARN, 나머지는 INFO 로그 (highway/tunnel/fog/ramp 는 미설정이 정상 케이스 — 트랙별 실측 전 default)
8. **Patch 파라미터** 로드 (위 §1.3 표 그대로)
9. **Timer** 생성:
   - `timer_` — 2 Hz `on_timer` (PUBLISH_RATE_HZ=2.0)
   - `retry_timer_` — 1 Hz 그래프 재로드
   - `replan_timer_` — `planning_replan_rate_hz > 0` 시
10. **모드 결정** + 첫 path 로드:
    - `planning_mode_ = parse_planning_mode(planning_mode_str_)`
    - ClickNode → `load_graphml_safe()`
    - 그 외 → `load_default_path_safe(path_file_for_mode(mode))`
11. `prepare_default_mode_entry_resolution()` 호출 (Default mode 시 connector 빌드 시작)

#### `set_runtime_planning_mode(m)` ([L677](src/planning/src/global_planning.cpp#L677))

런타임 모드 전환. ROS param 도 동기화 (`set_parameter(rclcpp::Parameter("planning_mode", str))`).

### 4.3 Configuration / 설정 로드

#### `load_config()` ([L684-777](src/planning/src/global_planning.cpp#L684))

`config_file_` 의 yaml 을 직접 파싱해 멤버 변수에 채움. `load_string` / `load_bool` / `load_int` / `load_double` 람다가 `planning_X` 와 `X` 두 키를 시도 (legacy 호환). 실패 시 RCLCPP_WARN, default 유지.

`graphml_path_`, `default_path_file_`, `parking_path_file_` 는 `resolve_repo_relative_path` 로 절대경로 변환.

### 4.4 GraphML / Default path 로드

#### `load_graphml_safe(path)` ([L782](src/planning/src/global_planning.cpp#L782))

tinyxml2 로 GraphML 파싱 → `nodes_`, `adj_`, `edge_id_map_` 채움. namespace 무시 (`local_name` 헬퍼). 파일 부재/파싱 에러 시 false 반환 (never throw). 성공 시 `graph_loaded_=true`.

생성자 + on_retry_timer 에서 호출.

#### `load_graph_index_only_safe(path)` ([L997](src/planning/src/global_planning.cpp#L997))

GraphML 의 노드만 (edge 무시) 로드. precomputed CSV 모드에서 노드 ID → 좌표 매핑만 필요할 때.

#### `infer_raw_ids_from_graph(raw_pts, ...)` ([L1113](src/planning/src/global_planning.cpp#L1113))

CSV 의 raw 점들을 그래프 노드와 매칭해 node_id 시퀀스 추정.

#### `load_default_path_safe(path)` ([L1374](src/planning/src/global_planning.cpp#L1374))

precomputed CSV → `cached_path_` + `cached_node_ids_` + `cached_edge_ids_` 생성. yaml 의 `path_file_apply_smoothing` 이 true 면 추가 smoothing 적용.

### 4.5 A* Path 빌드 (click_node 모드)

#### `astar_safe(start, goal, out_path)` ([L1166](src/planning/src/global_planning.cpp#L1166))

표준 A* with optional `forbid_backtrack` + `max_turn_deg` + `turn_penalty`. 실패 시 false.

#### `parse_planning_mode(s)` ([L1617](src/planning/src/global_planning.cpp#L1617))

문자열 → PlanningMode enum.

#### `find_edge_id(src, dst)` ([L1677](src/planning/src/global_planning.cpp#L1677))

`edge_id_map_` 조회 헬퍼.

#### `build_dense_ids_from_path(node_ids, ...)` ([L1685](src/planning/src/global_planning.cpp#L1685))

A* 결과 (sparse 노드 시퀀스) → cached_path_ resampling 결과의 점마다 edge_id/node_id 부여 (dense).

#### `build_path_message_from_nodes(...)` ([L1837](src/planning/src/global_planning.cpp#L1837))

노드 시퀀스 + smoothing 옵션으로 nav_msgs::Path 빌드. smoothing_method 에 따라 chaikin/cubic/catmull/bspline 호출.

#### `build_path_cached_safe(start, goal)` ([L2238](src/planning/src/global_planning.cpp#L2238))

ClickNode 모드의 main entry. A* → smoothing → cached_path_ 갱신 → `last_planned_start_/goal_` 기록. 실패 시 false.

### 4.6 Default mode entry / connector

#### `resolve_default_path_start_node_id()` ([L1811](src/planning/src/global_planning.cpp#L1811))

cached_path_ 시작점 근처에서 그래프 노드 ID 찾기 (default_path_start_node_id_).

#### `clear_selected_path()` ([L1900-1910](src/planning/src/global_planning.cpp#L1900))

selected_path_ 비우기 + connector flag/uid 모두 reset. 옵션 B*: `connector_offset_idx_=0` 도 reset.

#### `resolve_default_entry_start_pose(out_pose)` ([L1912](src/planning/src/global_planning.cpp#L1912))

connector 시작 pose 결정:
- `use_gps_=true` 면 `latest_gps_start_pose_`
- `manual_start_enabled_=true` 면 `make_pose_xy(manual_start_x, manual_start_y)`
- 둘 다 아니면 false

#### `resolve_default_entry_monitor_pose(out_pose)` ([L1930](src/planning/src/global_planning.cpp#L1930))

connector merge 확인용 pose. GPS 면 GPS, 아니면 `latest_start_pose_` (`/global_pose`).

#### `combine_entry_path_with_default(start_pose, connector_path)` ([L1948-2055](src/planning/src/global_planning.cpp#L1948))

`[start_pose linear segment] + [connector_path] + [cached_path_]` 을 하나의 `selected_path_` 로 merge. 중복 점 제거 (1e-6 threshold) + RESAMPLE_DS 간격 보장.

**옵션 B* 추가 작업**: merge 후 connector 길이 계산해 `connector_offset_idx_` 에 저장:
```cpp
connector_offset_idx_ = (selected_path_.poses.size() > cached_path_.poses.size())
                          ? (selected_path_.poses.size() - cached_path_.poses.size())
                          : 0;
```

#### `try_build_default_entry_connector(start_pose)` ([L2056](src/planning/src/global_planning.cpp#L2056))

A* 로 manual/GPS start → cached_path_ 시작 부근 nearest node 까지 connector path 빌드. 실패 시 cached_path_ 만 사용.

#### `maybe_finish_default_entry_connector()` ([L2156-2200](src/planning/src/global_planning.cpp#L2156))

차량 pose 가 path_start_ 와 충분히 가까워지면 connector 사용 종료 처리. 게이트:
- `default_connector_active_=true` AND `path_start_valid_=true`
- connector 활성 후 `default_connector_min_active_s_` (0.30s) 경과
- `default_connector_min_fresh_pose_updates_` (2) 만큼 새 pose 수신
- monitor_pose 와 path_start_ 거리 < `default_connector_merge_dist_m_` (0.35m)

**옵션 B* 적용**: 게이트 통과 시 `set_active_path_from_global()` 을 **호출하지 않음**. 플래그 (`default_connector_active_=false`, `_activation_stamp_valid_=false`, `_fresh_pose_updates_=0`) 만 갱신. `selected_path_` 는 그대로 [connector + cached] 유지 → control 측 `size_changed=false` → reseed 안 일어나 lookahead 끊김 0.

`connector_offset_idx_` 는 유지 (patch nearest search 의 lower bound 로 계속 사용).

#### `prepare_default_mode_entry_resolution()` ([L2201-2236](src/planning/src/global_planning.cpp#L2201))

Default mode entry resolution 의 main entry. flag reset → start_pose 확보 → `try_build_default_entry_connector()` 호출. resolve_default_entry_start_pose 가 실패 (use_gps && GPS 미수신, 또는 manual 비활성) 면:
- use_gps: `clear_selected_path()` + GPS 대기 로그
- 아니면 `set_active_path_from_global()` (manual 없으면 cached_path_ 통째 사용)

`connector_offset_idx_=0` reset.

#### `find_nearest_node_id(x, y)` ([L2289](src/planning/src/global_planning.cpp#L2289))

graph 의 모든 nodes 중 (x,y) 에 가장 가까운 node id.

#### `resolve_default_connector_start(...)` ([L2343](src/planning/src/global_planning.cpp#L2343))

connector A* 의 시작 / 끝 노드 결정.

#### `replan_from_current_pose(force)` ([L2430](src/planning/src/global_planning.cpp#L2430))

ClickNode 모드의 주기적 replan. `last_planned_*` 와 비교해 변화 없으면 skip (force=true 면 강제).

### 4.7 Path 선택 / 전환

#### `set_active_path_from_global()` ([L2461-2473](src/planning/src/global_planning.cpp#L2461))

`selected_path_ = cached_path_` (통째 교체). connector flag 모두 false. **옵션 B* 추가**: `connector_offset_idx_=0` reset.

호출처: `prepare_default_mode_entry_resolution` (manual 없을 때), `on_timer` (selected_path_ empty 시), 모드 전환 코드, click_node A* 결과 적용 후.

#### `nearest_path_index_from_pose(path, pose, min_index, out_idx)` ([L2474](src/planning/src/global_planning.cpp#L2474))

linear search nearest. `min_index` 이상에서만 검색 (forward-only 또는 connector 제외).

#### `nearest_path_index_from_pose_prefix(path, pose, prefix_dist_m, out_idx)` ([L2499](src/planning/src/global_planning.cpp#L2499))

path 의 처음부터 누적 arc length `prefix_dist_m` 까지만 검색.

#### `set_active_path_global_trimmed_from_pose()` ([L2539-2576](src/planning/src/global_planning.cpp#L2539))

차량 pose 기준 cached_path_ 의 nearest 인덱스부터 끝까지 잘라 selected_path_ 로 사용. (특수 mode 진입 시).

#### ~~`set_active_path_from_local()`~~

**제거됨 (2026-05-01, commit `1e6fdef`)** — Local 모드 폐기와 함께 삭제. 차선 변경은 이제 `/planning/locked_obstacle_state` 로부터 in-process patch (`build_local_patch_from_locked` → `patch_path_cache_`) 가 처리.

#### ~~`on_local_path(msg)`~~

**제거됨 (2026-05-01, commit `1e6fdef`)** — `/local_path` 구독 자체 삭제.

### 4.8 Pose / TF / 좌표 변환

#### `init_map_tf_if_needed(odom)` ([L1752](src/planning/src/global_planning.cpp#L1752))

map → odom static TF 한 번 발행. yaw 는 path_start 의 heading 기반 (옵션) + 사용자 offset 적용.

#### `make_pose_xy(x, y)` ([L1794](src/planning/src/global_planning.cpp#L1794))

PoseStamped 헬퍼 (frame_id=map, identity orientation).

#### `pose_point_distance(pose, point)` ([L1806](src/planning/src/global_planning.cpp#L1806))

PoseStamped vs NodeXY 의 2D 거리.

#### `on_odom(msg)` ([L3506-3538](src/planning/src/global_planning.cpp#L3506))

`/odometry/filtered` 수신 → `latest_odom_` 저장 → `init_map_tf_if_needed` 호출 → odom→map 변환. `has_external_start_pose_=false` 면 변환 결과를 `latest_start_pose_` 에 저장 (fallback).

### 4.9 In-process patch (lane change avoidance)

#### `publish_control_path_now()` ([L2607-2664](src/planning/src/global_planning.cpp#L2607))

`/control_path` 즉시 발행. on_timer 의 2 Hz 주기 대기 없이.
- planning_mode=Default 이고 connector 미해결이면 deferred (pf_localizer 가 첫 메시지를 path_start 로 latch 하기 때문)
- selected_path_ empty 면 `set_active_path_from_global()` 로 채움
- `patch_path_active_=true` 면 `patch_path_cache_` 발행, 아니면 `selected_path_` 발행
- 첫 발행 시 진단 로그 1회

#### `project_obstacle_to_path(base, s_list, obs, ego_idx, obs_idx)` ([L2736](src/planning/src/global_planning.cpp#L2736))

장애물 (`d_obs`, `s_obs`) 를 base path 의 인덱스에 투영.

#### `on_locked_obstacle(msg)` ([L2786-2842](src/planning/src/global_planning.cpp#L2786))

`/planning/locked_obstacle_state` 수신. lifecycle 진입 로직:
1. `track_id < 0` (비활성 신호) → **즉시 clear 안 함** (race 방지). lifecycle 은 `update_active_patch_state` 의 lock_lost + min_hold 가 처리.
2. 이미 `patch_path_active_=true` 면 `patch_last_lock_valid_stamp_` 만 refresh + return
3. `patch_stop_outside_zone_enabled_=true` AND `in_lane_change_zone_=false` 면 **patch 생성 skip** (zone 밖에서는 obstacle_roi_filter 가 STOP 으로 처리)
4. `build_local_patch_from_locked()` 호출 → 성공 시:
   - `patch_path_active_=true`, stamps 갱신, `patch_track_id_` 기록, `patch_clear_pending_=false`
   - `publish_control_path_now()` 즉시 호출

#### `build_local_patch_from_locked(obs)` ([L2844-2954](src/planning/src/global_planning.cpp#L2844))

핵심 patch 빌드 함수.

1. `base = selected_path_` ([L2845](src/planning/src/global_planning.cpp#L2845))
2. **옵션 B* 적용**: `patch_search_min = default_connector_active_ ? 0 : connector_offset_idx_`. nearest_path_index_from_pose 의 min_index 로 사용 → connector 영역 점프 차단
3. `s_list = build_arc_length_from_path(base)` 계산
4. `project_obstacle_to_path` 로 obs_idx, obs_s 결정
5. `s_ahead = obs_s - ego_s` 검사:
   - `< -patch_backtrack_allow_m_` (장애물이 너무 뒤) → 실패
   - `< patch_min_obs_ahead_m_` (너무 가까이 앞) → 실패
   - `> patch_max_obs_ahead_m_` (너무 멀리) → 실패
6. obs length: msg `length_est` 가 있으면 사용, 없으면 `patch_default_obs_len_m_`
7. **front/rear extension** 계산:
   - `front_ext = max(0.05, patch_front_clear_m_ + 0.5*obs_len + 0.5*patch_ego_length_m_)`
   - `rear_ext = max(0.05, patch_rear_clear_m_ + 0.5*obs_len + 0.5*patch_ego_length_m_)`
8. patch window:
   - `start_s = max(ego_s, obs_s - rear_ext - patch_extra_leadin_m_)`
   - `end_s = obs_s + front_ext`
9. start_idx, end_idx 계산 + min_window_m 보장
10. **shift 방향 결정**:
    - 기본: `obs.d_obs >= 0` 이면 -1 (장애물 우측 → 좌측 회피), 아니면 +1
    - `patch_force_left_for_blocking_=true` AND `obs.blocking_candidate=true` → 강제 +1 (좌측)
11. **patch_path_cache_ 준비**:
    - 새로 활성화 또는 size 변경 시 → `patch_path_cache_ = base` 통째 복사
    - 그 외 → 이전 patched range 만 base 로 복원 (재빌드)
12. **window 안에서 lateral shift 적용**:
    - smootherstep ramp: entry/return ramp 안에서 weight 0→1 또는 1→0
    - `patch_path_cache_.poses[i].position += target_offset * weight * normal_at_index`
13. `prev_patched_range_`, `patch_end_s_`, `patch_base_path_uid_` 갱신

#### `is_locked_obstacle_patchable(now_t)` ([L2956](src/planning/src/global_planning.cpp#L2956))

latest_locked_obstacle_ 이 patch 적용 가능한 상태인지 (track_id, stamp 신선도).

#### `update_active_patch_state()` ([L2975-3055](src/planning/src/global_planning.cpp#L2975))

매 on_timer (2 Hz) 호출. patch lifecycle 관리:
- `base_path_changed = (patch_base_path_uid_ != selected_path_uid_)` → patch invalidate
- 차량이 `patch_end_s_ + patch_completion_margin_m_` 지나면 `clear_active_patch("completed")`
- locked_obstacle 갱신 stamp 가 `patch_obstacle_timeout_sec_` 이상 stale 이고 `patch_lock_loss_hold_sec_` 경과 → `maybe_clear_with_confirm("lock_lost")`
- `patch_max_lifetime_sec_` 초과 → 강제 clear
- `patch_min_hold_sec_` 안에는 clear 안 함 (early termination 방지)

#### `maybe_clear_with_confirm(reason, ...)` ([L3056](src/planning/src/global_planning.cpp#L3056))

debounced clear: `patch_clear_pending_=true` 로 시작해 `patch_clear_confirm_sec_` 동안 동일 사유 유지되면 실제 clear.

#### `clear_active_patch(reason)` ([L3081](src/planning/src/global_planning.cpp#L3081))

`patch_path_active_=false`, `patch_path_cache_.poses.clear()`, 모든 patch 상태 reset, 다음 on_timer 에서 selected_path_ 가 control_path 로 발행.

### 4.10 외부 이벤트 콜백

#### ~~`on_lane_change_started(msg)`~~ / ~~`on_lane_return_completed(msg)`~~

**제거됨 (2026-05-01, commit `1e6fdef`)** — `/lane_change_started`, `/lane_return_completed` 구독 자체 삭제. 차선 변경 lifecycle 은 obstacle_roi_filter ↔ global_planning 의 `/planning/locked_obstacle_state` 단일 채널 + in-process patch 로 통합됨.

#### `on_parking_mode_enter(msg)` ([L3131](src/planning/src/global_planning.cpp#L3131))

parking 전환. `pre_parking_mode_` 백업 → `set_runtime_planning_mode(Parking)` → parking_path_file 로 cached_path_ 재로드.

#### `on_parking_mode_exit(msg)` ([L3154](src/planning/src/global_planning.cpp#L3154))

parking 종료. 이전 모드로 복귀.

#### `on_start_pose(msg)` ([L3223-3253](src/planning/src/global_planning.cpp#L3223))

`/global_pose` 수신. ~30Hz. 주요 작업:
1. `latest_start_pose_ = *msg`, `has_external_start_pose_=true`
2. Default mode + connector 활성 + 새 pose stamp > activation_stamp 면 `default_connector_fresh_pose_updates_++`
3. Default mode 시 connector resolution 진행:
   - `default_connector_resolved_=false` → `prepare_default_mode_entry_resolution()`
   - `maybe_finish_default_entry_connector()`
4. **Zone 계산 + 발행** (PathProgressTracker 흡수, 2026-04-30 highway zone 동시 발행):
   ```cpp
   if (!path_progress_tracker_.empty()) {
     const auto res = path_progress_tracker_.on_pose(
       msg->pose.position.x, msg->pose.position.y);
     in_lane_change_zone_ = res.in_lane_change_zone;
     in_highway_zone_     = res.in_highway_zone;

     std_msgs::msg::Bool zone_msg;
     zone_msg.data = res.in_lane_change_zone;
     in_lane_change_zone_pub_->publish(zone_msg);

     std_msgs::msg::Bool hw_msg;
     hw_msg.data = res.in_highway_zone;
     in_highway_zone_pub_->publish(hw_msg);
   }
   ```
   두 zone 은 같은 nearest path index 결과를 공유 — 검색은 한 번만 발생하고 멤버십 체크만 두 번. node_id ∈ ranges 검사이므로 cost 무시 가능.

#### `on_gps_pose(msg)` ([L3255](src/planning/src/global_planning.cpp#L3255))

GPS pose 수신. `latest_gps_start_pose_` 갱신. external start pose 도착 전엔 connector 재평가 가능 (`default_connector_resolved_=false` 로 reset).

#### `on_goal_msg(msg)` ([L3283](src/planning/src/global_planning.cpp#L3283))

`/global_planning/goal_node_id` 수신. ClickNode 모드에서 새 goal 로 replan.

#### `on_odom(msg)` ([L3506](src/planning/src/global_planning.cpp#L3506))

위 §4.8 참고.

### 4.11 Publishing / Timers

#### `publish_start_goal_info()` ([L3352](src/planning/src/global_planning.cpp#L3352))

`/global_planning/start_goal` (latched String) + 옵션 marker 발행. RViz 디버깅용.

#### `on_retry_timer()` ([L3403](src/planning/src/global_planning.cpp#L3403))

1 Hz. graph 미로드 시 `load_graphml_safe` / `load_default_path_safe` 재시도.

#### `on_replan_timer()` ([L3427](src/planning/src/global_planning.cpp#L3427))

`replan_rate_hz > 0` 시 활성. ClickNode 모드 주기적 replan (`replan_from_current_pose(force=false)`).

#### `on_timer()` ([L3438-3504](src/planning/src/global_planning.cpp#L3438))

main publish loop. 2 Hz.

순서:
1. graph 미로드 시 early return
2. Default mode 시 connector resolution (prepare → maybe_finish)
3. selected_path_ empty 면 `set_active_path_from_global()`
4. `selected_path_uid_` 갱신 (compute_path_uid)
5. `update_active_patch_state()` — patch lifecycle
6. **`/global_path` 발행** — `cached_path_` 직접 (불변, perception 의 안정 s-d 좌표계 보장)
7. **`publish_control_path_now()`** — selected 또는 patch 발행
8. **PathProgressTracker `set_path` 호출** — cached_path_ uid 변화 시:
   ```cpp
   if (!cached_node_ids_.empty() && cached_node_ids_.size() == cached_path_.poses.size()) {
     const uint64_t cached_uid = compute_path_uid(cached_path_);
     if (cached_uid != path_progress_tracker_uid_) {
       path_progress_tracker_uid_ = cached_uid;
       std::vector<Point> pts; pts.reserve(...);
       for (const auto& ps : cached_path_.poses) pts.push_back(ps.pose.position);
       path_progress_tracker_.set_path(pts, cached_node_ids_);
     }
   }
   ```

---

## 5. 동작 시퀀스

### 5.1 부팅 (Default mode + manual_start)

```
1. ctor: load_config (config_bfmc.yaml) + ROS params + lane_change yaml + patch yaml
2. ctor: load_default_path_safe(default_path_file_)  → cached_path_, cached_node_ids_, cached_edge_ids_
3. ctor: prepare_default_mode_entry_resolution()
   ├─ resolve_default_entry_start_pose() → manual_start (x,y)
   └─ try_build_default_entry_connector(manual_start)
      ├─ A* (manual_start_node → cached_path 시작 nearest_node)
      └─ combine_entry_path_with_default()
         ├─ selected_path_ = [start_seg + connector + cached]
         ├─ default_connector_active_=true
         └─ connector_offset_idx_ = M (connector 길이)
4. ctor: timer_, retry_timer_ start
5. (~500ms 후) on_timer 첫 호출:
   ├─ default_connector_resolved_=true (이미)
   ├─ maybe_finish_default_entry_connector() (차량 멀리 있어 게이트 통과 안 함)
   ├─ /global_path publish (cached_path_)
   ├─ publish_control_path_now() — connector 미해결이라 deferred? 아님, resolved=true 라 발행
   └─ path_progress_tracker_.set_path(cached_path_, cached_node_ids_)
6. /global_pose 첫 수신:
   ├─ on_start_pose: latest_start_pose_ = msg
   └─ path_progress_tracker_.on_pose() → /in_lane_change_zone + /in_highway_zone publish
7. 차량 이동 → /global_pose ~30Hz → 두 zone publish ~30Hz
8. 차량이 path_start 부근 도달:
   ├─ maybe_finish_default_entry_connector() 게이트 통과
   ├─ default_connector_active_=false (selected_path_ 그대로 유지)
   └─ "connector merge confirmed (size unchanged, connector_offset=M)" 로그
9. 정상 주행 — control_path size 불변, lookahead 끊김 없음
```

### 5.2 차량 앞 차 출현 → patch 생성 시퀀스

```
1. yolo → obstacle_roi_filter → /planning/locked_obstacle_state (track_id, s_obs, d_obs, blocking_candidate)
2. on_locked_obstacle(msg):
   ├─ track_id >= 0
   ├─ patch_path_active_=false
   ├─ in_lane_change_zone_=true (path_progress_tracker_ 가 매 pose 마다 갱신)
   └─ build_local_patch_from_locked(msg) 호출
3. build_local_patch_from_locked:
   ├─ base = selected_path_
   ├─ patch_search_min = connector_offset_idx_ (옵션 B* 안전망)
   ├─ nearest_path_index_from_pose → ego_idx (cached 영역 안)
   ├─ project_obstacle_to_path → obs_idx
   ├─ s_ahead 게이트 통과
   ├─ patch window [start_idx, end_idx] 결정
   ├─ shift_sign 결정 (force_left_for_blocking 또는 d_obs sign)
   ├─ patch_path_cache_ = base 복사
   ├─ window 안에 ramp shift 적용
   └─ patch_base_path_uid_ = selected_path_uid_
4. on_locked_obstacle 후속:
   ├─ patch_path_active_=true
   ├─ patch_track_id_=msg.track_id
   ├─ patch_applied_stamp_=now()
   └─ publish_control_path_now() — patch_path_cache_ 발행
5. on_timer 매 0.5s:
   └─ update_active_patch_state() — lock_lost / completed / max_lifetime 체크
6. 차량이 patch_end_s + patch_completion_margin_m 지남:
   ├─ clear_active_patch("completed")
   └─ 다음 on_timer 에서 selected_path_ 발행으로 복귀
```

### 5.3 ClickNode 모드 (replan)

```
사용자가 /global_planning/goal_node_id 발행
→ on_goal_msg
→ build_path_cached_safe(start, goal)
   ├─ astar_safe → node 시퀀스
   ├─ build_path_message_from_nodes → smoothing 적용 → cached_path_
   └─ cached_node_ids_, cached_edge_ids_ 갱신
→ set_active_path_from_global() (selected_path_ = cached_path_)
→ publish_start_goal_info()
→ on_timer 다음 사이클에 cached_uid 변경 감지 → path_progress_tracker_.set_path
```

---

## 6. 주의사항 + 디버깅 팁

### 6.1 cached_path_ vs selected_path_ vs patch_path_cache_

| 변수 | 변경 빈도 | 발행 |
|------|-----------|------|
| `cached_path_` | replan / mode 전환 시만 | `/global_path` (전체 perception 의 안정 s-d 좌표계) |
| `selected_path_` | connector merge / set_active_path_* (2026-05-01 from_local 제거) | `/control_path` (patch 비활성 시) |
| `patch_path_cache_` | on_locked_obstacle 시 빌드 | `/control_path` (patch 활성 시) |

**핵심 invariant**:
- `patch_path_cache_.size() == selected_path_.size()` (build_local_patch_from_locked 가 강제)
- `connector_offset_idx_ <= selected_path_.size() - cached_path_.size()` (connector 길이)

### 6.2 PathProgressTracker 의 cached_path_ 의존성

`path_progress_tracker_.set_path()` 는 `cached_path_` + `cached_node_ids_` 만 사용 (selected_path_, patch 무관). 따라서 **patch active 상태에서도 zone 판정은 원본 cached 기준**. control 측이 따라가는 path 와 zone 판정 path 가 다를 수 있지만 의도된 동작 (zone 은 길 자체의 속성, patch 는 회피 동작).

### 6.3 connector_offset_idx_ 의 lifecycle

| 호출 함수 | connector_offset_idx_ 동작 |
|-----------|---------------------------|
| `combine_entry_path_with_default` | M (connector 길이) 로 설정 |
| `maybe_finish_default_entry_connector` (게이트 통과) | **그대로 유지** (옵션 B*) |
| `set_active_path_from_global` | 0 reset |
| `set_active_path_global_trimmed_from_pose` | 0 reset |
| ~~`set_active_path_from_local`~~ | **제거됨 (2026-05-01)** |
| `prepare_default_mode_entry_resolution` | 0 reset (재진입) |
| `clear_selected_path` | 0 reset |

### 6.4 자주 보는 로그

| 로그 메시지 | 의미 |
|-------------|------|
| `Loaded GlobalPlanning config from <path>` | yaml 로드 성공 |
| `lane_change_node_ranges: [a,b] [c,d] ...` | zone 범위 적용됨 |
| `lane_change_node_ranges is empty — in_lane_change_zone will always be false` | yaml 미주입 — sim/lab_lane_change.yaml 확인 |
| `default mode: switched from connector path back to default path` | (옵션 B* 적용 전) connector 절단 |
| `default mode: connector merge confirmed (size unchanged, connector_offset=N)` | (옵션 B* 적용 후) 정상 |
| `publish_control_path_now: deferred — default_connector_resolved_=false` | connector 빌드 대기 중 |
| `control_path first publish: patch_active=0 selected_size=...` | 부팅 진단 (1회) |
| `patch activated (in-process): track_id=X poses=Y` | patch 빌드 성공 |
| `locked obstacle received but outside lane_change_zone; patch skipped` | zone 밖이라 patch 안 만듦 (의도된 동작) |
| `Subscribe: /planning/locked_obstacle_state ... Publish: /in_lane_change_zone (zone owner).` | 부팅 시 1회 |

### 6.5 흔한 버그 시나리오

1. **`/in_lane_change_zone` 가 항상 false** → yaml 의 `lane_change_node_ranges` 미주입. `WARN: lane_change_node_ranges is empty` 확인. `bfmc_global_follow.launch.py` 의 `lane_change_params_file` arg 또는 default 가 잘못된 경로를 가리킴.

2. **부팅 시 `/control_path` 발행 안 됨** → Default mode 인데 manual_start 미설정 + GPS 미수신. 로그 `publish_control_path_now: deferred — default_connector_resolved_=false` 1초 throttle.

3. **patch 활성화 안 됨** → `in_lane_change_zone_=false` 라 zone 게이트 차단. 로그 `locked obstacle received but outside lane_change_zone`.

4. **lane_change 구간에서 차량이 patch 후 path 안 따라감** (옵션 B* 적용 전) → connector 절단 시점의 size_changed 로 control reseed → loop closure 점프. **옵션 B* 적용 후 해결됨**.

5. **patch 가 빌드되자마자 clear** → `patch_min_hold_sec_` (8s) 가 짧거나, locked_obstacle 재수신 안 됨 → `update_active_patch_state` 의 lock_lost. obstacle_roi_filter 의 obstacle_hold_sec, locked_obstacle_timeout_sec 점검.

---

## 7. 결론

`global_planning_node` 는 단일 거대 클래스 (3700+ LoC) 로, BFMC 자율주행의 path 계획·발행·patch·zone 까지 모두 흡수한 컨트롤 허브.

설계 방침:
- **cached_path_ 는 불변, selected_path_ 는 mode 별 가변, patch_path_cache_ 는 size 동일 유지**
- 외부 perception 측 (obstacle_roi_filter) 이 안정된 s-d 좌표계 갖도록 `/global_path` 는 항상 cached_path_
- `/control_path` 는 실주행용 (patch 반영)
- in-process 처리로 IPC 줄이고 self-loop 제거 (PR-B + planning_2 폐기)
- 옵션 B* 로 connector 절단 시점의 size 일관성 보장 → control 측 reseed 글리치 0

파라미터는 3 source (config_bfmc.yaml + obstacle_path_patcher.yaml + lane_change.yaml) 로 분산되어 있지만 launch 가 일괄 주입.
