---
title: edge_tracker 제거 최종 실행 plan — 방향 A + B (단순화 우선 버전)
date: 2026-04-27
status: 실행 plan (사용자 승인 — 2 PR 일괄 cutover, shadow 생략)
선행 분석: IN_LANE_CHANGE_ZONE_OWNERSHIP.md
대체: EDGE_TRACKER_REMOVAL_PLAN.md (§1.5 PR-1.5 방향 뒤집힘 — Bool SSOT 유지, PathTrackingState 폐기)
---

# edge_tracker 제거 최종 실행 plan (방향 A + B, 단순화 우선)

## 0. 목표 한 줄 요약

> **edge_tracker.py 를 없애고, `/in_lane_change_zone` (Bool) 을 global_planning.cpp 가 직접 발행한다. obstacle_roi_filter 는 PathTrackingState 구독을 끊고 Bool 만 받는다.**

부수효과: self-loop 소거, IPC hop 1단 단축 (latency 5~15ms), Python 노드 1개 제거, PathTrackingState.msg 폐기, `/track_path_node_ids` 내부 변수화.

## 0.1 동기 (사용자 확정)

**최우선: 단순화 · 디버깅 용이성 · latency 개선.** 쓸데없는 코드 (mode CHANGING 분기, `use_path_state_progress` 분기, self-loop sub, redundant Bool 토픽) 가 누적된 것을 정리.

CPU 절감은 부수효과 (~1~3%, 메모리 ~30MB) 이며 본 plan 의 일차 동기 아님. CPU 가 동기였다면 yolo 모델 양자화나 obstacle_roi_filter 의 publish_rate 가 더 큰 효과.

## 0.2 확정된 죽은 코드 (제거 대상)

grep 으로 외부 사용처 0 확인됨 — 모두 삭제 대상:

| 죽은 코드 | 위치 | 처리 |
|----------|------|------|
| `mode == 'CHANGING'` 분기 | edge_tracker.py L206, L244 | 이식 안 함. KEEP_LANE 경로만 옮김. |
| `forward_only_window` 파라미터 | edge_tracker.py L24 | 같이 폐기. |
| `_resolve_progress_from_path_state` | obstacle_roi_filter.py L850 | 함수 자체 삭제. |
| `use_path_state_progress` | obstacle_roi_filter config/yaml | 파라미터 폐기. |
| `path_state_force_path_index_progress` | 동일 | 폐기. |
| `path_state_*` 일련 (timeout/max_distance/max_s_deviation) | 동일 | 폐기. |
| `/path_tracking_state` 토픽 | 전 시스템 | 외부 사용처 0 → 폐기. |
| `PathTrackingState.msg` | planning_2/msg | 폐기. |
| `in_lane_change_zone_sub_` (self-loop) | global_planning.cpp L403 | 멤버 변수 직접 사용으로 대체. |
| `path_state_zone_valid` 게이트 | state_tracker.py L180 | 단순화 (Bool 받자마자 valid=true 라 사실상 항상 true). 게이트 자체는 startup race 방지로 유지 가능. |

---

## 1. 현재 → 목표

### 1.1 현재 토픽 그래프

```
edge_tracker.py
  ← /global_path, /track_path_node_ids, /global_pose
  → /path_tracking_state, /in_lane_change_zone

global_planning.cpp
  → /global_path, /control_path, /track_path_node_ids
  ← /global_pose, /in_lane_change_zone     (self-loop)

obstacle_roi_filter.py
  ← /path_tracking_state, /in_lane_change_zone     (이중 구독, redundant)
```

### 1.2 목표 토픽 그래프

```
global_planning.cpp
  ← /global_pose
  → /global_path, /control_path, /in_lane_change_zone
  (내부: PathProgressTracker 클래스가 zone 판정. /track_path_node_ids 는 내부 변수)

obstacle_roi_filter.py
  ← /in_lane_change_zone     (Bool, single)
```

### 1.3 차이 항목

| 항목 | 현재 | 목표 |
|------|------|------|
| edge_tracker.py 노드 | 살아있음 | 제거 |
| `/path_tracking_state` 토픽 | 발행+구독 | 폐기 |
| `/track_path_node_ids` 토픽 | 발행+구독 | 내부 변수화 (외부 발행 stop) |
| `/in_lane_change_zone` 발행자 | edge_tracker | global_planning |
| `/in_lane_change_zone` self-loop | 있음 | 없음 (global_planning 내부 멤버 직접 사용) |
| obstacle_roi_filter PathTrackingState 코드 | 활성 | 제거 |
| `lane_change_node_ranges` yaml 위치 | `planning_2/config/{sim,lab}_lane_change.yaml` 의 `edge_tracker:` 섹션 | global_planning Node 의 `ros__parameters:` 섹션으로 이전 |

---

## 2. 영향 받는 파일 (전체 목록)

### 2.1 코드

| 파일 | 변경 | PR |
|------|------|-----|
| `src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py` | `_resolve_progress_from_path_state` 삭제, PathTrackingState 콜백/구독 제거 | A |
| `src/perception_2/scripts/obstacle_roi_filter/state_tracker.py` | progress 관련 보조 필드 정리, zone 게이트 유지 | A |
| `src/perception_2/scripts/obstacle_roi_filter/config.py` | `path_state_*` 파라미터 일괄 제거 | A |
| `src/planning/src/global_planning.cpp` | `PathProgressTracker` 신설, `/in_lane_change_zone` publisher, self-sub 제거, `lane_change_node_ranges` 파라미터, `/track_path_node_ids` 외부 발행 제거 | B |
| `src/planning_2/scripts/edge_tracker.py` | 삭제 | B |
| `src/planning_2/setup.py` 또는 CMakeLists.txt | edge_tracker entry 제거 | B |
| `src/planning_2/msg/PathTrackingState.msg` | 삭제 | B |
| `src/planning_2/CMakeLists.txt` | PathTrackingState msg 항목 제거 | B |

### 2.2 파라미터/launch

| 파일 | 변경 | PR |
|------|------|-----|
| `src/perception_2/params/obstacle_roi_filter_sim.yaml` | `path_state_*` 항목 삭제 | A |
| `src/perception_2/params/obstacle_roi_filter.yaml` | 동일 | A |
| `src/planning_2/config/sim_lane_change.yaml` | `edge_tracker:` 블록 삭제 → 같은 파일 안에 `global_planning:` 블록 추가 (옵션 A) | B |
| `src/planning_2/config/lab_lane_change.yaml` | 동일 | B |
| `launch/bfmc_global_follow.launch.py` | global_planning Node 에 `lane_change_node_ranges` 등 zone heuristic 파라미터 주입 | B |
| `src/perception_2/launch/sim.launch.py` | `edge_tracker` Node 블록 + `lane_change_params_arg` 제거 | B |
| `src/perception_2/launch/lab.launch.py` | 동일 | B |

---

## 3. PR 분할 (2 PR 일괄 cutover, shadow 생략)

단순화 우선 원칙. shadow mode (Phase 0~2) 는 생략 — 이식 대상 알고리즘이 ~30줄 (KEEP_LANE 만) 이고 review 만으로 정확성 보장 가능. 실차 lane-change 1회 주행으로 동작 확인.

### PR-A — obstacle_roi_filter 의 PathTrackingState 구독 제거 (방향 A)

**선행조건**: PR-1 (이미 완료) — Bool 이 SSOT, fallback 제거됨.

**의도**: obstacle_roi_filter 가 zone 정보를 Bool 로만 받는다. 다른 코드 경로 (edge_tracker 발행, global_planning 구독, /in_lane_change_zone 토픽) 는 변하지 않음. **위험도 낮음**.

#### 3.1.1 변경 (코드)

`obstacle_roi_filter.py`:
- `_path_tracking_state_cb` 메서드 삭제 (있다면). 현 코드에서는 없을 가능성 큼 — 확인 필요. 검색 키: `path_tracking_state`.
- `_resolve_progress_from_path_state` (L850 근방) 호출 경로 제거. 단, **`use_path_state_progress=true` 분기는 사용된 적 없으므로 분기와 함수 모두 삭제**. 호출자 (L2304~2329) 는 항상 fallback `project_vehicle_to_path` 로 진입하도록 변경.
- `_path_lane_change_zone_status` (L412) 는 그대로 유지 — 이미 Bool SSOT.
- `set_path_lane_change_zone(in_lane_change_zone, valid)` 호출은 그대로 유지 (Bool callback 결과를 state 로 전달).

`state_tracker.py`:
- `FilterState.path_in_lane_change_zone`, `path_state_zone_valid` 필드 유지 (Bool 결과를 담는 컨테이너 역할).
- `set_path_lane_change_zone` 시그니처 유지.
- `_lane_change_trigger_ready` (L180) 그대로 유지.
- 제거되는 건 `_resolve_progress_from_path_state` 가 채우던 progress 관련 보조 필드 (있다면).

`config.py`:
- 제거: `path_tracking_state_topic`, `use_path_state_progress`, `path_state_timeout_sec`, `path_state_max_distance_to_path_m`, `path_state_max_s_deviation_m`, `path_state_force_path_index_progress`.
- 유지: `lane_change_zone_bool_topic`, `lane_change_zone_bool_timeout_sec`.
- `validate_config` 의 path_state 관련 검증 분기 삭제.

`obstacle_roi_filter_sim.yaml`, `obstacle_roi_filter.yaml`:
- 위 제거된 파라미터 항목 삭제.

#### 3.1.2 검증

1. `colcon build --packages-select perception_2` 성공.
2. sim.launch + bfmc_global_follow 부팅 → `obstacle_roi_filter` 로그에 `Zone SSOT enabled: subscribing to /in_lane_change_zone` 출력.
3. `ros2 topic echo /in_lane_change_zone` 으로 토글 확인 (lane_change 구간 진입/이탈).
4. lane-change 시나리오 1회 주행 → `/planning/locked_obstacle_state` 정상 발생, lane_change patch 활성, 차량 추월 동작.
5. 비-lane_change 구간에서 차 앞에 정지 동작 확인 (zone=false 일 때 stop).

#### 3.1.3 롤백

git revert 1 커밋. PathTrackingState 토픽 자체는 edge_tracker 가 계속 발행 중이므로 obstacle_roi_filter 만 되돌려도 시스템 정상.

---

### PR-B — edge_tracker 제거 + global_planning 흡수 (방향 B 본체, 일괄 cutover)

**의도**: edge_tracker.py 삭제, global_planning.cpp 가 zone 판정 + Bool 발행, self-loop 제거, 죽은 토픽/메시지 일괄 정리. **shadow 단계 없이 한 번에**.

#### 3.2.1 신규 클래스 (KEEP_LANE 전용, ~30 LoC)

`src/planning/src/path_progress_tracker.hpp` (헤더 분리 또는 .cpp 익명 namespace):

```cpp
class PathProgressTracker {
public:
  struct Config {
    int window_size = 80;
    int jump_max = 80;
    double reacquire_dist_threshold = 1.0;
    std::vector<std::pair<int,int>> lane_change_node_ranges;
  };
  void set_path(const std::vector<geometry_msgs::msg::Point>& pts,
                const std::vector<int>& node_ids);
  struct Result { int idx; bool in_zone; bool valid; };
  Result on_pose(double x, double y);
private:
  Config cfg_;
  std::vector<geometry_msgs::msg::Point> points_;
  std::vector<int> node_ids_;
  std::optional<int> prev_index_;
  // _find_nearest_index, _global_search, _window_search, _node_in_any_range
};
```

**이식 원칙**: edge_tracker.py L177~234 의 KEEP_LANE 경로만 1:1 이식. CHANGING 분기, forward_only_window, s_on_path, distance_to_path 모두 폐기 (PathTrackingState 자체가 사라지므로).

#### 3.2.2 global_planning.cpp 변경

- 신규 멤버: `PathProgressTracker path_progress_tracker_`.
- 신규 publisher: `in_lane_change_zone_pub_` (토픽 `/in_lane_change_zone`, QoS 10).
- 제거: `in_lane_change_zone_sub_` (L403 ~), `on_in_lane_change_zone` 콜백 (L2634).
- `start_pose_sub_` 콜백 (`on_start_pose`, L3054) 안에:
  ```cpp
  auto res = path_progress_tracker_.on_pose(x, y);
  in_lane_change_zone_ = res.in_zone;
  std_msgs::msg::Bool msg; msg.data = res.in_zone;
  in_lane_change_zone_pub_->publish(msg);
  ```
- `/global_path` 갱신 시점에 `path_progress_tracker_.set_path(...)` 호출 (cached_path_ + node_ids 기반, /control_path 사용 금지).
- `patch_stop_outside_zone_enabled_` 분기 (L2677) 는 멤버 변수 그대로 사용.

**파라미터 추가** (bfmc_global_follow.launch.py 의 global_planning Node):
```python
{
  'zone.window_size': 80,
  'zone.jump_max': 80,
  'zone.reacquire_dist_threshold': 1.0,
  'zone.lane_change_node_ranges': '151 163 165 176 305 316 ...',
}
```

#### 3.2.3 edge_tracker.py / launch / yaml 정리 (같은 PR)

- `src/planning_2/scripts/edge_tracker.py`: **삭제**.
- `src/planning_2/setup.py` (또는 CMakeLists.txt): edge_tracker.py entry 제거.
- `src/planning_2/msg/PathTrackingState.msg`: **삭제** (사용처 0 grep 확인 후).
- `src/planning_2/CMakeLists.txt`: msg 목록에서 PathTrackingState 제거.
- `src/planning_2/config/sim_lane_change.yaml`, `lab_lane_change.yaml`: `edge_tracker:` 블록 삭제. `lane_change_node_ranges` 값은 launch 의 global_planning 파라미터에 인라인 또는 별도 yaml 로 분리.
- `src/perception_2/launch/sim.launch.py`, `lab.launch.py`: `edge_tracker = Node(...)` 블록 삭제, `LaunchDescription` 에서 제거, `lane_change_params_arg` 삭제.
- `src/planning/src/global_planning.cpp` L358 `track_path_node_ids` publisher: **외부 발행 제거**, 내부 `std::vector<int>` 멤버화 (사용처 0 grep 확인 후).

#### 3.2.4 lane_change_node_ranges 의 SoC 정리

`local_path:` 의 `lane_change_sections` 와 `global_planning` 의 `lane_change_node_ranges` 가 같은 lane_change 정의를 가리키므로 **단일 yaml 로 묶는다**:

옵션 A: 두 노드가 같은 yaml 파일을 다른 키로 읽음 — `planning_2/config/sim_lane_change.yaml` 의 `local_path:` 블록은 유지하고, 새 `global_planning:` 블록 추가. global_planning Node 가 같은 파일을 추가 파라미터로 받음.

→ 권고 옵션 A. 운영자가 lane_change 정의를 한 파일에서 관리.

#### 3.2.5 검증 (실차 1회 주행)

1. 빌드: `colcon build --packages-select planning planning_2 perception_2` 성공.
2. 부팅: `ros2 node list` 에 `/edge_tracker` 없음, `/path_tracking_state` 토픽 없음.
3. `ros2 topic info /in_lane_change_zone` → publisher 1 (global_planning).
4. lane_change 구간 1회 주행:
   - 진입 시각에 zone toggle false→true
   - 차량 추월 trigger 정상 발동
   - 이탈 시 zone toggle true→false, patch 종료
5. 비-lane_change 구간에서 차 앞 정지 동작 정상 (zone=false 기본 상태).
6. 보행자 횡단보도, stop sign 등 zone 무관 동작 회귀 (변경 없어야 함).

#### 3.2.6 롤백

PR-B 는 한 PR 이라 git revert 1 커밋으로 전 상태 복귀. PR-A 는 독립이라 영향 없음.

---

## 4. 위험 요약 + 완화

| 위험 | 위치 | 완화 |
|------|------|------|
| heuristic 이식 누락 (jump_max, window_size, reacquire_dist_threshold) | PR-B | edge_tracker.py L177~234 의 KEEP_LANE 경로를 1:1 그대로 옮김. CHANGING 분기 / forward_only_window 는 죽은 코드라 이식하지 않음. |
| `/global_path` vs `/control_path` 일치 — sim_lane_change.yaml 코멘트 (L3-9): zone 판정은 cached_path_ (CSV graph) 기준이 일관적, /control_path 는 connector/patch 시 size mismatch | PR-B | global_planning 은 이미 cached_path_ 보유. `path_progress_tracker_.set_path()` 에 cached_path_ + node_ids 를 그대로 주입. /control_path 사용 금지. |
| cutover 순간 토픽 충돌 (publisher 2개) | PR-B | 한 PR 안에서 edge_tracker launch 제거 + global_planning 발행 시작 동시 commit. |
| `on_start_pose` callback 비대화 — 기존 무거운 작업에 zone window-search 80 point 추가 | PR-B | window_size=80 이 너무 크면 줄이는 옵션. 측정 후 필요시 64 또는 40 으로 tune. |
| obstacle_roi_filter PR-A 의 progress fallback 정확도 차이 | PR-A | `use_path_state_progress=false` 가 이미 default 였으므로 실효 변화 0. 비-lane_change 시나리오 1회 주행 회귀로 확인. |
| `path_state_zone_valid` 게이트 의미 변화 — Bool 항상 fresh 라 valid 가 사실상 항상 true | PR-A 또는 PR-B | startup race (Bool 안 받았는데 trigger 시도) 방지를 위해 timeout 게이트 자체는 유지. 단, lane_change_zone_bool_timeout_sec 만 짧게 (현재 0.5s). |
| shadow 검증 생략의 위험 | 전체 | 알고리즘이 ~30 LoC + KEEP_LANE 단일 경로라 review 만으로 충분. 실차 lane-change 1회 주행으로 동작 확인 (시각적). 불일치 발견 시 git revert 1 커밋. |

---

## 4.5 기대 효과 (정직한 측정 기대치)

| 항목 | 효과 |
|------|------|
| Latency (pose → zone 반영) | **5~15ms 단축** (IPC 1 hop 제거). 본 plan 의 핵심 가치. |
| CPU | **1~3% 절감** (Python 노드 1개). 부수효과. |
| 메모리 | **~30 MB 절감** (rclpy interpreter 1개). |
| 코드 LoC | edge_tracker.py 309 + obstacle_roi_filter `_resolve_progress_from_path_state` ~80 + config/yaml ~30 → **~400 LoC 삭제**. |
| 토픽 수 | `/path_tracking_state` + `/track_path_node_ids` (외부) 제거 → **2개 감소**. |
| 노드 수 | edge_tracker 제거 → **1개 감소**. |
| msg 정의 | PathTrackingState 폐기 → **1개 감소**. |
| Self-loop | `/in_lane_change_zone` self-sub 제거 → **소멸**. |

핵심 가치는 **단순화 + latency** 이며 CPU 는 부수효과. CPU 가 진짜 문제면 yolo 양자화나 obstacle_roi_filter publish_rate 가 더 큰 효과.

---

## 5. 통합 검증 시나리오 (전체 통과 후)

### 5.1 sim 환경

| 시나리오 | 기대 동작 |
|---------|----------|
| 평지 직진 (zone 밖) | zone=false. 차 앞에 정지. |
| lane_change 구간 진입 | zone toggle false→true. obstacle_roi_filter `_lane_change_trigger_ready` 활성. 차 옆 차로로 추월. |
| lane_change 구간 이탈 | zone toggle true→false. patch 종료. cruise 복귀. |
| 차 없는 lane_change 구간 통과 | zone toggle 만 발생, 정지/추월 없음. |
| 보행자 횡단보도 (zone 무관) | crosswalk hold 정상. zone 영향 없음. |
| 표지판 stop | stop_hold 정상. |

### 5.2 lab 실차

- 위 시나리오 동일하게 검증
- Jetson CPU 사용량: edge_tracker (Python 노드 1개) 분 절감 확인. 측정: `top -p $(pgrep -d, -f planning)` 또는 `htop` 으로 노드 수 비교.
- 토픽 hop 지연: pose → in_lane_change_zone 까지의 latency. ROS2 timing trace 또는 callback log timestamp 비교.

---

## 6. 실행 순서 요약 (체크리스트)

### PR-A — obstacle_roi_filter 정리
- [ ] `_resolve_progress_from_path_state` 함수 완전 삭제 (use_path_state_progress 분기 포함)
- [ ] PathTrackingState 구독/콜백 제거 (있다면)
- [ ] config.py / yaml 의 `path_state_*` 파라미터 정리 (`use_path_state_progress`, `path_state_force_path_index_progress`, `path_state_timeout_sec`, `path_state_max_distance_to_path_m`, `path_state_max_s_deviation_m`, `path_tracking_state_topic`)
- [ ] state_tracker 의 `path_state_zone_valid` 는 유지 (Bool timeout 게이트 역할)
- [ ] `colcon build --packages-select perception_2` 성공
- [ ] sim 1회 주행 회귀 (lane_change 시나리오 + 차 정지 시나리오)

### PR-B — edge_tracker 제거 + global_planning 흡수
- [ ] `PathProgressTracker` 클래스 추가 (KEEP_LANE 만, ~30 LoC, edge_tracker.py L177~234 1:1 이식)
- [ ] `in_lane_change_zone_pub_` 신규, `in_lane_change_zone_sub_` 제거
- [ ] `on_start_pose` 콜백에 zone 계산 + 발행 추가
- [ ] `/global_path` 갱신 hook 에서 `set_path()` 호출
- [ ] global_planning Node 에 `zone.*` 파라미터 주입 (launch + yaml)
- [ ] `lane_change_node_ranges` 단일 yaml 정리 (옵션 A)
- [ ] edge_tracker.py 삭제, setup.py / CMakeLists.txt 정리
- [ ] sim/lab launch 에서 edge_tracker Node 블록 제거
- [ ] `track_path_node_ids` 외부 publisher 제거, 내부 vector 멤버화
- [ ] `PathTrackingState.msg` 삭제, planning_2/CMakeLists.txt msg 목록 정리
- [ ] `colcon build` 전체 성공
- [ ] sim 1회 주행 + 실차 1회 주행 회귀

---

## 7. 한 줄 결론

**2 PR 일괄 cutover. PR-A 는 즉시 적용 가능 (~30분). PR-B 는 KEEP_LANE-only 이식 + 일괄 정리 (~2~4시간). shadow 단계 생략 — 알고리즘이 30 LoC 짜리라 review 로 충분. 최종 상태: Python 노드 1개 + 토픽 2개 + msg 1개 + self-loop 1개 사라짐.**
