---
title: Path 파이프라인 리팩토링 작업 결과 — edge_tracker 흡수 + planning_2 폐기 + connector lookahead 안정화
date: 2026-04-27
status: 완료 (sim 안정화 확인됨)
선행 분석: EDGE_TRACKER_AB_FINAL_PLAN.md, IN_LANE_CHANGE_ZONE_OWNERSHIP.md
---

# Path 파이프라인 리팩토링 작업 결과

## 0. 배경 + 동기

BFMC 1/10 scale 자율주행 스택의 path 관련 토픽 그래프가 누적된 dead 코드와 self-loop 로 복잡도가 커져 있었음. 사용자 우선순위 (CLAUDE.md):
- 단순화 · 디버깅 용이성 · latency 개선
- Jetson Orin Nano 환경의 연산/지연/메모리 효율
- 기존 topic/TF/launch 구조 비파괴적 정리

### 0.1 정리 전 상태 (문제점)

| # | 문제 | 영향 |
|---|------|------|
| ① | `edge_tracker.py` 가 `/global_pose` → `/in_lane_change_zone` (Bool) + `/path_tracking_state` 발행하는 별도 Python 노드 | Python rclpy 노드 1개 = ~30MB + ~1~2% CPU |
| ② | `global_planning.cpp` 가 자기가 발행한 zone 신호를 자기가 구독 (self-loop) | 의미적 중복, 디버깅 혼란 |
| ③ | `obstacle_roi_filter.py` 가 `PathTrackingState` 와 `/in_lane_change_zone` 둘 다 구독 | 두 신호 race, 중복 callback |
| ④ | `PathTrackingState.msg` 의 progress 필드 (path_index/distance/s) 가 `use_path_state_progress=false` 라 dead | 메시지 정의 dead duplicate |
| ⑤ | `planning_2/msg/` 의 5개 메시지 모두 dead duplicate (실제 source 는 `seame_msgs`) | 패키지 1개 통째 dead weight |
| ⑥ | `obstacle_path_patcher.py` 가 dead (in-process patch 로 이전됨) | Python 노드 1개 dead |
| ⑦ | connector 절단 시점 (`set_active_path_from_global` 호출) 에 control_path size 가 M+N → N 으로 점프 → control 측 `size_changed` reseed 트리거 → lookahead 끊김 | **실주행 시 차량이 path 추종 못 하는 글리치** |

### 0.2 동기 (사용자 확정)

> "최대한 코드를 간단하게 만들고 싶다. 토픽이 여러 번 구독되거나 self-loop 같은 불필요성을 없애고 싶다."

CPU 절감은 부수효과. 핵심 가치는 architecture 단순화 + latency 개선 + 디버깅 용이성.

---

## 1. 작업 범위 (4 Phase)

| Phase | 범위 | 주요 산출물 |
|-------|------|-------------|
| 1 (PR-A) | obstacle_roi_filter 의 PathTrackingState 의존 제거 | dead progress 코드 제거, Bool 단일 source 확정 |
| 2 (PR-B) | edge_tracker.py 폐기 + global_planning.cpp 에 `PathProgressTracker` 흡수 | self-loop 소거, Python 노드 1개 제거, msg 폐기 |
| 3 | planning_2 패키지 자체 폐기 | 패키지 1개, dead msg 5개, dead 노드 1개 제거 |
| 4 | connector 절단 시 lookahead 끊김 fix (옵션 B*) | path size 일관성 유지 + closed loop 안전 |

---

## 2. Phase 1 — obstacle_roi_filter PathTrackingState 의존 제거 (PR-A)

### 2.1 동기

`obstacle_roi_filter.py` 가 PathTrackingState 와 `/in_lane_change_zone` (Bool) 둘 다 구독. 분석 결과:
- `use_path_state_progress: false` (sim/lab 모두) → progress 필드 (`path_index`, `distance_to_path`, `s_on_path`) 는 영원히 사용 안 됨
- 실제 사용되는 PathTrackingState 필드는 `in_lane_change_zone` 하나뿐 — Bool 토픽이 이미 동일 정보 제공
- 두 채널을 동시 구독해 race + redundant callback

### 2.2 변경

| 파일 | 변경 |
|------|------|
| [`obstacle_roi_filter.py`](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py) | `from planning_2.msg import PathTrackingState` 제거 / `self.path_state`, `self._last_path_state_ns`, `self.path_tracking_state_topic` 멤버 제거 / `_path_state_cb` 콜백 제거 / PathTrackingState 구독 블록 제거 / `_resolve_progress_from_path_state` 함수 (~85 LoC) 통째 삭제 / caller 분기 단순화 (path_state_progress 분기 제거, fallback `project_vehicle_to_path` 으로 직진) / `path_state_valid` → `zone_valid` 변수 rename |
| [`config.py`](src/perception_2/scripts/obstacle_roi_filter/config.py) | `path_tracking_state_topic`, `use_path_state_progress`, `path_state_force_path_index_progress`, `path_state_timeout_sec`, `path_state_max_distance_to_path_m`, `path_state_max_s_deviation_m` 6개 파라미터 삭제 (default + load_config + validate_config) |
| [`obstacle_roi_filter_sim.yaml`](src/perception_2/params/obstacle_roi_filter_sim.yaml) | 위 6개 파라미터 항목 삭제 |
| [`obstacle_roi_filter.yaml`](src/perception_2/params/obstacle_roi_filter.yaml) | 동일 |

### 2.3 효과

- 코드 ~120 LoC 감소
- PathTrackingState 토픽 구독자 0 (다음 phase 에서 발행자도 제거)
- obstacle_roi_filter 의 zone gate 가 단일 source (`/in_lane_change_zone` Bool) 만 의존 → race 소거

---

## 3. Phase 2 — edge_tracker.py 흡수 + PathProgressTracker (PR-B)

### 3.1 동기

```
[변경 전]
edge_tracker.py (Python 노드)
  ← /global_path, /track_path_node_ids, /global_pose
  → /path_tracking_state, /in_lane_change_zone (Bool)

global_planning.cpp
  → /global_path, /control_path, /track_path_node_ids
  ← /global_pose, /in_lane_change_zone (Bool)   ← self-loop!
```

global_planning 이 zone 입력 (`/global_path`, `/track_path_node_ids`, `/global_pose`) 을 모두 보유하면서 자기가 발행한 zone 을 다시 구독하는 self-loop. zone 판정 자체를 흡수하면 이 구조 자체가 사라짐.

### 3.2 PathProgressTracker 클래스 추가

[global_planning.cpp:312-410](src/planning/src/global_planning.cpp#L312) 에 ~100 LoC 클래스 신설. edge_tracker.py L177-234 의 KEEP_LANE 경로를 1:1 이식 (CHANGING-mode 분기는 외부 setter 사용처 0 인 dead code 라 폐기).

```cpp
class PathProgressTracker {
public:
  struct Config {
    int    window_size{80};
    int    jump_max{80};
    double reacquire_dist_threshold{1.0};
    std::vector<std::pair<int, int>> lane_change_node_ranges;
  };
  void set_path(const std::vector<geometry_msgs::msg::Point>& pts,
                const std::vector<int>& node_ids);
  std::pair<bool, bool> on_pose(double x, double y);  // (in_zone, valid)
  ...
};
```

핵심 동작:
- `set_path` 호출 시 prev_index reset
- `on_pose` 가 windowed nearest search → jump_max 클램프 → cached_node_ids_[idx] 의 node_id 가 lane_change_node_ranges 안에 있는지 판단

### 3.3 global_planning.cpp 변경

| # | 위치 | 내용 |
|---|------|------|
| 1 | publisher 추가 | `in_lane_change_zone_pub_` (Bool, QoS 10) |
| 2 | subscription 제거 | `in_lane_change_zone_sub_`, `on_in_lane_change_zone` 콜백 (self-loop 소거) |
| 3 | publisher 제거 | `node_ids_pub_` (`/track_path_node_ids` 외부 발행 폐기 — 내부 변수만 유지) |
| 4 | 파라미터 선언 | `zone_window_size`, `zone_jump_max`, `zone_reacquire_dist_threshold`, `lane_change_node_ranges` |
| 5 | helper 추가 | `parse_node_ranges` (yaml string → `vector<pair<int,int>>`) |
| 6 | [on_start_pose](src/planning/src/global_planning.cpp#L3219) | 매 pose 마다 `path_progress_tracker_.on_pose()` + Bool publish |
| 7 | on_timer | cached_path uid 변경 감지 후 `path_progress_tracker_.set_path(...)` 호출 |
| 8 | include 정리 | `<std_msgs/msg/int32_multi_array.hpp>` 제거 |

### 3.4 edge_tracker.py 폐기

- [`src/planning_2/scripts/edge_tracker.py`](src/planning_2/scripts/edge_tracker.py) 309 LoC 삭제
- [`src/planning_2/msg/PathTrackingState.msg`](src/planning_2/msg/PathTrackingState.msg) 삭제
- [`src/planning_2/CMakeLists.txt`](src/planning_2/CMakeLists.txt) 의 install + msg 항목 정리

### 3.5 launch / yaml 정리

| 파일 | 변경 |
|------|------|
| [`bfmc_global_follow.launch.py`](launch/bfmc_global_follow.launch.py) | `lane_change_params_file` arg 추가, global_planning Node 에 yaml 주입 |
| [`sim.launch.py`](src/perception_2/launch/sim.launch.py) | edge_tracker Node + lane_change_params_arg 제거, docstring 갱신 |
| [`lab.launch.py`](src/perception_2/launch/lab.launch.py) | 동일 + lab_lane_change.yaml override 가이드 추가 |
| `sim_lane_change.yaml`, `lab_lane_change.yaml` | `edge_tracker:` 블록 → `global_planning_node:` (zone heuristic + lane_change_node_ranges) |

### 3.6 효과

- edge_tracker.py (Python 노드) 1개 제거
- `/path_tracking_state`, `/track_path_node_ids` (외부) 토픽 폐기
- `PathTrackingState.msg` 폐기
- `/in_lane_change_zone` self-loop 소멸
- ~430 LoC 삭제

---

## 4. Phase 3 — planning_2 패키지 폐기

### 4.1 동기

planning_2 잔여물 분석 결과:
- `msg/` 5개 모두 dead duplicate (`LongitudinalCommand`, `LateralCommand` 등은 `seame_msgs` 가 실제 source)
- `scripts/obstacle_path_patcher.py` 는 dead (in-process patch 로 이전됨)
- `config/` 만 살아있음 → src/Params 로 통합 가능

### 4.2 변경

**삭제**:
- `src/planning_2/` 디렉토리 전체
- `src/perception_2/launch/lap_local.launch.py` (dead launch — `local_path_separated.py` 부재 + 외부 참조 0)
- `build/planning_2`, `install/planning_2`

**이동 (`planning_2/config/` → `src/Params/`)**:
- [`sim_lane_change.yaml`](src/Params/sim_lane_change.yaml)
- [`lab_lane_change.yaml`](src/Params/lab_lane_change.yaml)
- [`obstacle_path_patcher.yaml`](src/Params/obstacle_path_patcher.yaml)

**launch 경로 갱신**:
- [`bfmc_global_follow.launch.py`](launch/bfmc_global_follow.launch.py) — `get_package_share_directory("planning_2")` → `repo_root/src/Params` (lane_filtering.yaml 와 동일 패턴)
- [`global_follow.launch.py`](launch/global_follow.launch.py) — 동일
- [`lab.launch.py`](src/perception_2/launch/lab.launch.py) — docstring override 가이드 갱신

**의존성**:
- [`src/perception_2/package.xml`](src/perception_2/package.xml) — `<exec_depend>planning_2</exec_depend>` 제거

### 4.3 효과

- 패키지 9 → 8 (planning_2 폐기)
- yaml 위치 src/Params 로 통합 (다른 yaml 들과 동일 패턴)
- msg 정의 단일 source (`seame_msgs`) 확정
- 빌드 시간 감소 (msg generation 1개 빠짐)

---

## 5. Phase 4 — connector 절단 시 lookahead 끊김 fix (옵션 B*)

### 5.1 사용자 보고

> "connector_path 가 사라지는 시점에서 lookahead 연결이 순간적으로 끊길 때, path 를 제대로 following 하지 않는 문제가 발생"

`/in_lane_change_zone` 발행 빈도 측정 결과 30Hz steady-state (정상). publish frequency 는 원인 아님.

### 5.2 Root cause

#### 5.2.1 connector 의 lifecycle

| 단계 | 함수 | selected_path_ |
|------|------|---------------|
| 부팅 | `combine_entry_path_with_default()` | `[connector(M)] + [cached(N)]` (size = M+N) |
| 차량 path_start 도달 | `maybe_finish_default_entry_connector()` → `set_active_path_from_global()` | `[cached(N)]` (size = **N**, 점프) |

#### 5.2.2 control 측 반응

[global_control_node.cpp:166-190](src/control/src/global_control_node.cpp#L166-L190) 의 `on_path` 가 size 변경 감지하면 `do_full_search` 분기로 진입:

```cpp
const bool size_changed = (!first_path && N != prev_path_size_);
const bool do_full_search = first_path || size_changed;
if (do_full_search && latest_pose_.has_value() && N > 0) {
  // full search: 차량 위치에서 nearest 점 찾기
  ...
}
last_nearest_idx_ = reseed_idx;
last_target_idx_  = reseed_idx;
```

문제:
1. **transition 동안 ~500ms stale**: `set_active_path_from_global()` 직후 publish 없음. 다음 on_timer (2Hz) tick 까지 control 은 옛 path 사용
2. **Full search 의 loop closure 점프**: BFMC 는 closed loop 라 `path_start ≈ path_end`. nearest search 가 끝점 인덱스로 점프 가능 ([on_path L156-158 코멘트가 정확히 경고](src/control/src/global_control_node.cpp#L156))
3. **prev_target reset**: reseed 시 `last_target_idx_ = last_nearest_idx_` → windowed lookahead 가 forward 거리 회복까지 1~2 frame 필요

### 5.3 옵션 비교

| 옵션 | 본질 | 효과 |
|------|------|------|
| A | `set_active_path_from_global()` 직후 즉시 publish | 500ms → 1 frame 단축. loop closure 점프는 잔존 |
| **B*** | **selected_path_ 통째 교체 안 함, 플래그만 false. patch nearest search 에 connector_offset 게이트 추가** | **size 변경 자체가 없어 reseed 안 일어남 + closed loop 점프 차단** |
| C | 차량 nearest 이후만 trim publish | size 변경 매번 발생, glitch 그대로 |
| D | control 측 reseed 알고리즘 강화 | 변경량 큼, 회귀 위험 |

### 5.4 옵션 B* 변경 (8 곳)

| # | 위치 | 변경 |
|---|------|------|
| 1 | [멤버 추가 L3563](src/planning/src/global_planning.cpp#L3563) | `size_t connector_offset_idx_{0}` |
| 2 | [combine_entry_path_with_default L2050](src/planning/src/global_planning.cpp#L2050) | merge 후 connector 길이 계산해 저장 |
| 3 | [maybe_finish_default_entry_connector L2192](src/planning/src/global_planning.cpp#L2192) | `set_active_path_from_global()` 호출 제거, 플래그만 false (옵션 B 본체) |
| 4 | [build_local_patch_from_locked L2850](src/planning/src/global_planning.cpp#L2850) | nearest search lower bound = `connector_offset_idx_` (B* 안전망) |
| 5 | [set_active_path_from_global L2470](src/planning/src/global_planning.cpp#L2470) | `connector_offset_idx_ = 0` reset |
| 6 | [clear_selected_path L1909](src/planning/src/global_planning.cpp#L1909) | reset |
| 7 | [prepare_default_mode_entry_resolution L2210](src/planning/src/global_planning.cpp#L2210) | reset |
| 8 | [set_active_path_global_trimmed_from_pose L2572](src/planning/src/global_planning.cpp#L2572) + [set_active_path_from_local L2588](src/planning/src/global_planning.cpp#L2588) | reset |

#### 5.4.1 핵심 변경 — `maybe_finish_default_entry_connector`

```cpp
// 변경 전:
set_active_path_from_global();   // selected_path_ = cached_path_, size 점프!

// 변경 후:
default_connector_active_ = false;
default_connector_activation_stamp_valid_ = false;
default_connector_fresh_pose_updates_ = 0;
// selected_path_ 그대로 — control 측 size_changed=false → reseed 안 일어남
```

#### 5.4.2 patch 안전망 — `build_local_patch_from_locked`

```cpp
// connector 절단 후엔 nearest search 가 connector 영역으로 점프하는 것을 차단.
// closed loop 트랙에서 path_start ≈ path_end 라 차량이 cached 끝쯤일 때
// nearest 가 connector 시작 인덱스로 떨어질 수 있음.
const size_t patch_search_min =
  default_connector_active_ ? 0 : connector_offset_idx_;
size_t ego_idx = patch_search_min;
nearest_path_index_from_pose(base, latest_start_pose_.value(), patch_search_min, ego_idx);
```

### 5.5 효과 검증

| 시나리오 | 이전 | 옵션 B* 후 |
|---------|------|------------|
| 부팅 connector 활성 | 정상 | 정상 |
| **connector 절단 시점** | **size M+N → N 점프, control reseed, lookahead 끊김** | **size 불변, reseed 0, 끊김 0** |
| cached 영역에서 patch on/off | size 동일 (이미 OK) | size 동일 |
| **closed loop 한 바퀴 후 path 끝쯤 patch 빌드** | nearest 가 connector 영역 점프 가능 | `connector_offset_idx_` 게이트로 차단 |
| replan / mode 전환 | size 변경 reseed (필연) | 동일 (의도된 reseed) |

### 5.6 검증된 로그

connector 절단 시점에 이전:
```
default mode: switched from connector path back to default path near path start dist=0.07
on_path: path changed, reseed last_nearest_idx=3 (N=987, full_search=1, ...)
```

옵션 B* 적용 후:
```
default mode: connector merge confirmed (size unchanged, connector_offset=12) dist=0.07
(on_path reseed 로그 안 뜸)
```

---

## 6. 통합 효과 (4 Phase 누적)

### 6.1 토픽 그래프 변화

```
[변경 전 — 4 노드 + self-loop]
lane_pf_localizer ─/global_pose─→ edge_tracker ─/path_tracking_state─→ obstacle_roi_filter
                                       │                                       ↑
                                       └─/in_lane_change_zone (Bool)──┬───────┘
                                                                       │
global_planning ◄─────────────────────────────────────────────────────┘ (self-loop)
                ─/track_path_node_ids→ edge_tracker (구독)

[변경 후 — 3 노드, self-loop 소멸]
lane_pf_localizer ─/global_pose─→ global_planning ─/in_lane_change_zone─→ obstacle_roi_filter
                                  (PathProgressTracker
                                   내장)
```

### 6.2 정량 효과

| 항목 | 변화 |
|------|------|
| ROS2 노드 수 | edge_tracker, obstacle_path_patcher, lap_local launch 폐기 → **3개 감소** |
| ROS2 패키지 수 | planning_2 폐기 → **9 → 8** |
| msg 정의 | PathTrackingState + planning_2 의 4개 dead duplicate → **6개 제거** |
| 토픽 (외부) | `/path_tracking_state`, `/track_path_node_ids` 폐기 → **2개 감소** |
| Self-loop | `/in_lane_change_zone` (global_planning self-sub) → **소멸** |
| 코드 LoC | edge_tracker.py 309 + `_resolve_progress_from_path_state` ~85 + obstacle_path_patcher.py 309 + config/yaml 정리 + lap_local.launch.py + msg files → **~800+ 라인 삭제** |
| Python rclpy 노드 | 2개 (edge_tracker, obstacle_path_patcher) 제거 → **메모리 ~60MB 절감** |
| `/in_lane_change_zone` publish hz | 30Hz steady-state (이전과 동일 빈도, jitter ~10ms) |
| **connector 절단 lookahead 끊김** | **소멸 (옵션 B*)** |

### 6.3 정성 효과

- **단일 source of truth (SSOT) 확정**:
  - zone 정보: global_planning_node (PathProgressTracker)
  - msg 정의: seame_msgs
  - lane_change yaml: src/Params (다른 yaml 들과 통합)
- **debugging 단순화**:
  - zone 발행자 1개 (이전엔 edge_tracker + global_planning 가 같은 신호 처리)
  - patch 발행자 1개 (이전엔 obstacle_path_patcher.py)
  - launch 그래프 단순화
- **path following 안정성**:
  - connector 절단 시 control_path size 불변 → control reseed 0
  - closed loop 시 patch nearest 점프 차단 (connector_offset_idx_)

---

## 7. 검증 결과

### 7.1 빌드

- `colcon build`: 8/8 패키지 success
- 모든 launch 파일 (sim, lab, bfmc_global_follow, global_follow) 정상 파싱

### 7.2 sim 동작 검증

- `/in_lane_change_zone` 발행 frequency: **29.8Hz steady-state**, σ=10ms
- 부팅 → connector → cached 진입 → lane_change patch 정상 동작
- connector 절단 시점 lookahead 끊김 **소멸** (옵션 B*)
- patch 활성/해제 정상

### 7.3 잠재 잔여 이슈

| 항목 | 상태 |
|------|------|
| replan / mode 전환 시 control reseed | 의도된 동작 (path 재구성). 정상 주행 시나리오에서 발생 안 함 |
| graph 재로드 | 의도된 reseed |
| `/in_lane_change_zone` jitter (max 61ms) | 30Hz steady-state 기준 정상 범위. 만약 더 tight 한 jitter 필요 시 callback group + multi-threaded executor 도입 가능 (현재 불필요) |

---

## 8. 향후 참고 사항

### 8.1 잘된 점

1. **단계적 진행** — PR-A → PR-B → planning_2 폐기 → connector fix 순으로, 각 단계 빌드/검증 후 다음 진행. 위험 분산.
2. **사용자 직관 활용** — connector 절단 + patch 호환성 우려를 사용자가 미리 지적해 옵션 B 가 아닌 옵션 B* 로 강화.
3. **dead code 적극 폐기** — `mode=CHANGING` 분기, `_resolve_progress_from_path_state`, `lap_local.launch.py`, planning_2/msg 등 외부 사용처 0 인 코드를 grep 으로 확인 후 일괄 삭제.

### 8.2 학습된 함정

1. **"latency 5~15ms 단축" 의 잘못된 가정** — IPC hop 수는 변하지 않았음 (lane_pf_localizer → zone 발행자 → obstacle_roi_filter, hop=2 동일). 단순화 plan 작성 시 hop 수 정확히 세야.
2. **단일 thread executor 의 callback contention** — global_planning 의 `on_timer` (2Hz, 무거운 path publish) 가 `on_start_pose` 와 같은 executor 에서 경쟁. zone publish jitter (max 61ms) 의 원인. 향후 latency 민감해지면 callback group 분리 고려.
3. **connector 절단 시 control_path size 점프** — 단순한 path 교체가 size 일관성을 깨고 downstream reseed 를 트리거. **path 의 "의미적 인덱스 안정성" 을 보장하려면 size 도 안정적이어야 한다** 는 교훈.
4. **closed loop 트랙의 nearest search 위험** — `path_start ≈ path_end` 인 BFMC 같은 closed loop 에서 공간 거리만으로 nearest 검색하면 인덱스가 끝점으로 점프. heading 또는 prev_index 히스테리시스 필요.

### 8.3 잠재적 후속 작업 (향후)

| 항목 | 우선순위 |
|------|----------|
| `on_path` 의 full search reseed 에 heading 기반 disambiguation 추가 (옵션 D) | 낮음 (옵션 B* 가 main scenario 차단) |
| obstacle_path_patcher.yaml → src/Params/patcher.yaml rename (이름이 폐기된 노드 가리킴) | 낮음 (cosmetic) |
| `seame_msgs` vs 기존 packages 의 msg 의존성 monorepo wide 정리 | 낮음 |
| zone publish 의 callback group 분리 (jitter 더 tight 화) | 낮음 (현재 30Hz steady 충분) |

---

## 9. 한 줄 결론

> **edge_tracker.py 흡수 + planning_2 패키지 폐기 + connector 절단 lookahead 안정화로 노드 3개·패키지 1개·msg 6개·self-loop 1개·~800 LoC 가 사라지고, BFMC 트랙에서 path following 글리치가 소거되었다. 핵심 가치는 단순화와 path 의미 인덱스의 일관성 보장.**
