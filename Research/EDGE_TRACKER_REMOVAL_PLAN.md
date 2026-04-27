# edge_tracker 제거 — 상세 실행 계획

> **목표**: `edge_tracker.py` 를 제거하고 path progress 계산을 `global_planning.cpp` 가 직접 수행.
> **상위 분석**: [TWO_LAUNCH_OPTIMIZATION.md](TWO_LAUNCH_OPTIMIZATION.md) (PR-2/3), [EDGE_TRACKER_VS_GLOBAL_PLANNING_INTEGRATION.md](EDGE_TRACKER_VS_GLOBAL_PLANNING_INTEGRATION.md) (의사결정 근거).
> **작성일**: 2026-04-27 (revision 1: `/in_lane_change_zone` Bool 토픽 제거 반영)
> **선행 완료**: PR-1 (tracking_node 비활성화, dead pub 제거, zone fallback 제거).
> **선행 권장**: PR-1.5 (obstacle_roi_filter 가 PathTrackingState SSOT 로 전환 — §1.5 참고).

---

## ⚠ Revision 1 변경 요지

`/in_lane_change_zone` (Bool) 토픽은 **`PathTrackingState.in_lane_change_zone` 필드와 정보 중복**이다 (edge_tracker 가 두 토픽을 같은 변수로 publish — [edge_tracker.py:224-234](../src/planning_2/scripts/edge_tracker.py#L224)). 따라서:

- 새 PathProgressTracker 는 **`/path_tracking_state` 만 publish**, Bool 토픽 publisher 만들지 않음.
- `obstacle_roi_filter` 는 PR-1.5 에서 PathTrackingState.in_lane_change_zone 을 SSOT 로 전환, Bool 구독 폐기.
- 결과: Phase 4 cutover 시 self-loop 가 자동 해소 (구독할 토픽 자체가 없음).
- 토픽 -1, callback dispatch -1, 코드 단순화.

자세한 의사결정 근거: 사용자 토론 중 "PathTrackingState 에 zone 필드가 이미 있는데 왜 Bool 토픽도 필요한가?" 라는 질문에서 시작 — 답은 "필요 없음".

---

## 0. 현재 상태 → 목표 상태

### 현재 (PR-1 적용 후)

```
LanePFLocalizer ─/global_pose─► edge_tracker ─/path_tracking_state─► obstacle_roi_filter
                              ─►              ─/in_lane_change_zone─┬► obstacle_roi_filter (Bool 만 사용 — PR-1 결과)
                              ─► global_planning                    └► global_planning ◄ self-loop!
                                              ◄/track_path_node_ids◄ (edge_tracker 단일 consumer)
                              ─► obstacle_roi_filter, traffic_light_selector, global_control
```

### PR-1.5 적용 후 (선행)

```
LanePFLocalizer ─/global_pose─► edge_tracker ─/path_tracking_state─► obstacle_roi_filter (zone 필드 사용)
                              ─►              ─/in_lane_change_zone─► global_planning ◄ self-loop (Phase 4 까지 유지)
                                              ◄/track_path_node_ids◄ (edge_tracker 단일 consumer)
```

obstacle_roi_filter 가 Bool 구독 폐기. /in_lane_change_zone 의 consumer 는 global_planning self-loop 만 남음.

### 목표 (Phase 5 완료 후)

```
LanePFLocalizer ─/global_pose─► global_planning ─/path_tracking_state─► obstacle_roi_filter
                                                  (zone 필드 포함)
                              ─► obstacle_roi_filter, traffic_light_selector, global_control

(edge_tracker.py 삭제, /track_path_node_ids 내부화, /in_lane_change_zone 토픽 자체 사라짐)
```

### 변화 요약

| 항목 | 현재 | PR-1.5 후 | 목표 (Phase 5) |
|---|---|---|---|
| 노드 수 | edge_tracker 살아있음 | 동일 | -1 |
| `/track_path_node_ids` topic | 있음 | 동일 | 내부화 |
| `/in_lane_change_zone` topic | 있음 (consumer 2: ROI filter, self-loop) | 있음 (consumer 1: self-loop) | **삭제** |
| Self-loop | 있음 | 있음 (Bool 토픽 살아있는 동안) | 자동 해소 (토픽 없음) |
| Path progress source | edge_tracker (2 hop) | 동일 | global_planning 직접 (1 hop) |
| `/global_pose` subscriber 수 | 5 | 동일 | 4 |
| 휴리스틱 위치 | Python | 동일 | C++ (`PathProgressTracker`) |
| obstacle_roi_filter zone callback | 2개 (PathTrackingState + Bool) | 1개 (PathTrackingState) | 1개 (동일) |

---

## 1. 전체 Phase 구조

검증 단계가 핵심. **각 phase 통과 전에는 다음으로 안 넘어감.**

| Phase | 내용 | 산출물 | 검증 게이트 |
|---|---|---|---|
| **1.5** (선행) | obstacle_roi_filter 를 PathTrackingState SSOT 로 전환 + global_planning self-loop 제거 | obstacle_roi_filter.py + yaml + global_planning.cpp 수정 | sim/lab 운용 동일 |
| 0 | ROS bag 분석 — 휴리스틱 trigger 시나리오 파악 | bag 분석 결과 마크다운 | 어떤 휴리스틱이 진짜 필요한지 판정 |
| 1 | `PathProgressTracker` C++ 클래스 구현 | global_planning.cpp 수정 (~150줄 추가) | 단위 빌드 성공 |
| 2 | Shadow mode publish — 별도 토픽으로 동시 발행 | `/path_tracking_state_v2` (Bool 토픽 없음) | edge_tracker 와 병렬 publish 동작 |
| 3 | 동등성 검증 — bag 비교 | 수치/timing 비교 리포트 | 동등성 통과 (or 휴리스틱 보강 → 재검증) |
| 4 | Cutover — edge_tracker.py 제거, 토픽 이름 정식 전환 | launch + 코드 정리 | 실차/sim 회귀 테스트 통과 |
| 5 | Cleanup — `/track_path_node_ids` 내부화, dead 멤버 정리 | 최종 코드 | 동작 동일 |

---

## 1.5 PR-1.5 — obstacle_roi_filter Zone SSOT 전환 (선행)

### 1.5.1 배경

PR-1 #4 에서 obstacle_roi_filter 가 `/in_lane_change_zone` (Bool) 을 SSOT 로 사용하게 했지만, 사용자 지적대로 **PathTrackingState.in_lane_change_zone 필드와 정보 중복**. edge_tracker 가 두 토픽을 같은 변수로 publish ([edge_tracker.py:224-234](../src/planning_2/scripts/edge_tracker.py#L224)) — disagree 가능성 0.

올바른 SSOT: **PathTrackingState.in_lane_change_zone**. obstacle_roi_filter 는 이미 PathTrackingState 를 path_index/distance/s_on_path 때문에 구독하므로 추가 비용 0.

### 1.5.2 변경 사항

#### obstacle_roi_filter.py

| 위치 | 변경 |
|---|---|
| [L185-186](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L185) | `_lane_change_zone_bool`, `_last_lane_change_zone_bool_ns` 멤버 제거 |
| [L252-264](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L252) | Bool subscription 생성 블록 제거 |
| [L406-410](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L406) | `_lane_change_zone_bool_cb` 함수 제거 |
| [L412](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L412) | `_path_lane_change_zone_status` 재작성 — path_state 기반 |

`_path_lane_change_zone_status` 새 구현 (안):
```python
def _path_lane_change_zone_status(self, now_ns: int) -> tuple[bool, bool]:
    # SSOT: PathTrackingState.in_lane_change_zone.
    # path_state stale (publisher 멈춤, timeout 초과) 시 False, False (안전 측 디폴트).
    if self.path_state is None or self._last_path_state_ns <= 0:
        return False, False
    if (
        self.cfg.path_state_timeout_sec > 0.0
        and (now_ns - self._last_path_state_ns)
        > int(self.cfg.path_state_timeout_sec * 1e9)
    ):
        return False, False
    try:
        return bool(self.path_state.in_lane_change_zone), True
    except AttributeError:
        return False, False
```

#### yaml (obstacle_roi_filter_sim.yaml + obstacle_roi_filter.yaml)

`lane_change_zone_bool_topic` 파라미터 제거 또는 빈 문자열로 두고 deprecate 주석 — config.py 에서도 이 파라미터를 더 이상 읽지 않도록 정리 가능 (선택).

#### global_planning.cpp — self-loop 제거

이 시점에 같이 처리:
- [L403-408](../src/planning/src/global_planning.cpp#L403) `in_lane_change_zone_sub_` 생성 제거
- [`on_in_lane_change_zone`](../src/planning/src/global_planning.cpp#L2636) 콜백 함수 제거
- [L3509](../src/planning/src/global_planning.cpp#L3509) member 선언 제거
- `in_lane_change_zone_` 필드는 Phase 4 cutover 까지 임시로 default false 유지 — patch 활성 분기에서 사용 중. Phase 4 에서 PathProgressTracker 결과로 갱신.

> **주의**: PR-1.5 시점부터 Phase 4 cutover 까지의 중간 기간 동안 global_planning 의 `in_lane_change_zone_` 은 **항상 false** 가 됨 ([L2679](../src/planning/src/global_planning.cpp#L2679) 의 `patch_stop_outside_zone_enabled_ && !in_lane_change_zone_` 분기 동작 변화 가능). 이 영향이 큰 경우:
> - **옵션 A**: PR-1.5 와 Phase 4 cutover 를 한 번에 묶음 (self-loop 제거를 cutover 에 포함).
> - **옵션 B**: PR-1.5 에서 `patch_stop_outside_zone_enabled_` 을 임시로 false 로 두고 Phase 4 에서 복구.
> - **옵션 C (권장)**: PR-1.5 에서 self-loop 만 제거하지 말고, edge_tracker 가 publish 하는 `/in_lane_change_zone` 을 global_planning 이 계속 구독하되, Phase 4 cutover 시 함께 제거. → obstacle_roi_filter 변경만 PR-1.5 로 분리.

→ **옵션 C 가 가장 안전.** PR-1.5 의 변경 범위를 obstacle_roi_filter (+ yaml) 로만 한정. self-loop 제거는 Phase 4 와 함께.

### 1.5.3 PR-1.5 게이트

- 두 launch 띄워서 lane_change 시나리오 동일 동작 확인.
- `ros2 topic info /in_lane_change_zone` 의 Subscription count 가 2 → 1 (global_planning self-loop 만 남음, obstacle_roi_filter 빠짐).

---

## 2. Phase 0 — ROS bag 분석 (선행 필수)

### 2.1 목적

edge_tracker 가 가진 4개 휴리스틱의 **실제 trigger 시나리오** 를 데이터로 확인. 어떤 게 진짜 필요한 보호이고, 어떤 게 edge_tracker 자체 구조에서 비롯된 잉여인지 구분.

### 2.2 휴리스틱 목록

[edge_tracker.py](../src/planning_2/scripts/edge_tracker.py) 에서:

| 휴리스틱 | 위치 | 동작 | 추정 |
|---|---|---|---|
| `prev_index` window search | [L236-252](../src/planning_2/scripts/edge_tracker.py#L236) | prev_index ± window_size 만 search | path 갱신 직후 reset 처리. global_planning 은 path 갱신 시점 직접 알아서 잉여 가능 |
| `jump_max` clamp | [L195-202](../src/planning_2/scripts/edge_tracker.py#L195) | prev_index → new_index 차이 ≥ jump_max 면 clamp | pose 가 튀었을 때 보호. **필수 가능성 높음** |
| CHANGING-mode forward-only | [L206-209, L244-246](../src/planning_2/scripts/edge_tracker.py#L206) | lane_change 중에는 prev_index 보다 뒤로 못 감 | 회귀 방지. **필수** |
| `reacquire_dist_threshold` | [L189-193](../src/planning_2/scripts/edge_tracker.py#L189) | nearest dist > 1.0m 면 global re-search | path 멀리 벗어났을 때 복구. **필수 가능성 중간** |

### 2.3 분석 절차

기존 sim/lab 주행 bag 에서 다음을 검사:

```bash
# 기존 bag 재생 + edge_tracker 디버그 로그 활성화
ros2 launch perception_2 sim.launch.py
ros2 bag play <기존 lab/sim bag> --rate 1.0

# edge_tracker 가 휴리스틱 trigger 시 로그 남기도록 임시 패치
# (기존 코드에 logger.info 만 추가)
```

확인 항목:
1. **jump_max trigger 빈도**: 한 주행에서 몇 번? 어떤 시나리오? (pose 튐? path 갱신 직후?)
2. **reacquire_dist_threshold trigger 빈도**: lane_change 중 1.0m 이상 벗어남? lap 시작 시 path_start 멀리 떨어짐?
3. **CHANGING-mode forward-only trigger**: lane_change 중 prev_index 회귀 시도?
4. **prev_index window 한계 도달**: window_size(80) 초과 jump 가 실제로 일어남?

### 2.4 의사결정 매트릭스

| 휴리스틱 | trigger 빈도 ≥ 1회/주행 | 0회 | 판정 |
|---|---|---|---|
| jump_max | 포팅 필수 | 보강 가능, 일단 빼고 시작 | |
| reacquire_dist_threshold | 포팅 필수 | 보강 가능, 일단 빼고 시작 | |
| CHANGING-mode forward-only | 포팅 필수 (안 빼는 게 안전) | 동일 | 항상 포팅 |
| prev_index window | 성능상 필요 (선형 search 회피) | 동일 | 항상 포팅 |

### 2.5 산출물

`Research/edge_tracker_heuristics_bag_analysis.md` — 위 4개 휴리스틱별로 trigger 빈도/시나리오/판정 기록.

**Phase 0 게이트**: 위 마크다운 작성 완료. 휴리스틱별로 "포팅 / skip" 결정.

---

## 3. Phase 1 — `PathProgressTracker` C++ 클래스 구현

### 3.1 클래스 설계

새 파일: **[src/planning/include/planning/path_progress_tracker.hpp](#)** (별도 헤더로 분리 → 추후 모듈화 시 추출 단위)

```cpp
#pragma once

#include <vector>
#include <optional>
#include <utility>
#include <nav_msgs/msg/path.hpp>

namespace planning {

struct PathProgressResult {
  int    path_index;             // -1 if invalid
  double distance_to_path;       // m
  double s_on_path;              // m, cumulative arc-length
  int    node_id;                // -1 if unavailable
  bool   in_lane_change_zone;
  bool   valid;
};

class PathProgressTracker {
public:
  struct Config {
    int    window_size{80};
    int    forward_only_window{120};
    int    jump_max{80};            // 0 disables
    double reacquire_dist_m{1.0};   // 0 disables
    std::vector<std::pair<int,int>> lane_change_node_ranges;
  };

  void set_config(const Config& cfg);

  // path 갱신 시 호출. cached_path_ 변경된 직후. node_ids 길이 match 필수.
  void on_path_update(const nav_msgs::msg::Path& path,
                      const std::vector<int>& node_ids);

  // pose 갱신 시 호출. lane_change_active 는 global_planning 의 lane_change_active_.
  PathProgressResult update(double x, double y, bool lane_change_active);

  // 명시적 reset (mode 전환 등).
  void reset();

private:
  Config cfg_;
  std::vector<std::pair<double,double>> path_xy_;
  std::vector<int> node_ids_;
  std::vector<double> s_on_path_;
  std::optional<int> prev_index_;

  std::pair<int,double> global_search(double x, double y) const;
  std::pair<int,double> windowed_search(double x, double y,
                                        int start, int end) const;
  bool node_in_zone(int node_id) const;
  static std::vector<double> build_s_on_path(
      const std::vector<std::pair<double,double>>& xy);
};

}  // namespace planning
```

새 파일: **[src/planning/src/path_progress_tracker.cpp](#)** — 구현체. edge_tracker.py 의 [_process_pose](../src/planning_2/scripts/edge_tracker.py#L177), [_find_nearest_index](../src/planning_2/scripts/edge_tracker.py#L236), [_global_search](../src/planning_2/scripts/edge_tracker.py#L254), [_window_search](../src/planning_2/scripts/edge_tracker.py#L266), [_build_s_on_path](../src/planning_2/scripts/edge_tracker.py#L281) 1:1 포팅. Phase 0 결과에 따라 일부 휴리스틱 skip.

[src/planning/CMakeLists.txt](../src/planning/CMakeLists.txt) 에 path_progress_tracker.cpp 추가.

### 3.2 global_planning.cpp 통합

#### 3.2.1 멤버 추가

[global_planning.cpp:3356 근처](../src/planning/src/global_planning.cpp#L3356) 의 `// state` 영역:

```cpp
  PathProgressTracker progress_tracker_;
  rclcpp::Publisher<planning_2::msg::PathTrackingState>::SharedPtr path_tracking_state_pub_;
  // shadow mode 동안만 v2 토픽 사용. cutover 시 정식 이름으로 전환.
  std::string path_tracking_state_topic_{"/path_tracking_state_v2"};  // shadow
  // /in_lane_change_zone Bool 토픽 publisher 는 만들지 않음 — PathTrackingState.in_lane_change_zone 필드가 SSOT.
```

#### 3.2.2 publisher 생성

[global_planning.cpp:355 근처](../src/planning/src/global_planning.cpp#L355) 의 ROS publisher 영역에 추가:

```cpp
  path_tracking_state_pub_ = create_publisher<planning_2::msg::PathTrackingState>(
      path_tracking_state_topic_, rclcpp::QoS(10));
  // /in_lane_change_zone Bool publisher 미생성 — Revision 1 변경.
```

> **메시지 의존성**: `planning_2::msg::PathTrackingState` 를 `planning` 패키지가 의존하도록 [package.xml](../src/planning/package.xml) 과 [CMakeLists.txt](../src/planning/CMakeLists.txt) 에 `<depend>planning_2</depend>` 추가.
> 또는 메시지를 [src/msg](../src/msg/) (seame_msgs) 로 이동하는 게 cleaner — Phase 4 cutover 시 결정.

#### 3.2.3 파라미터 로딩

[global_planning.cpp:553](../src/planning/src/global_planning.cpp#L553) 의 `load_config` 안:

```cpp
PathProgressTracker::Config tcfg;
tcfg.window_size = declare_parameter("progress_window_size", 80);
tcfg.forward_only_window = declare_parameter("progress_forward_only_window", 120);
tcfg.jump_max = declare_parameter("progress_jump_max", 80);
tcfg.reacquire_dist_m = declare_parameter("progress_reacquire_dist_m", 1.0);

// lane_change_node_ranges 는 string -> vector<pair> 파싱. edge_tracker.py 의
// _normalize_node_ranges 와 동일 포맷("a b c d ...") 유지하면 yaml 호환.
const auto ranges_str = declare_parameter<std::string>(
    "progress_lane_change_node_ranges", "");
tcfg.lane_change_node_ranges = parse_ranges(ranges_str);

progress_tracker_.set_config(tcfg);
```

#### 3.2.4 path 갱신 hook

[`build_path_message_from_nodes`](../src/planning/src/global_planning.cpp#L1706) 등 `cached_path_` / `cached_node_ids_` 가 갱신되는 모든 지점 직후에 hook:

```cpp
progress_tracker_.on_path_update(cached_path_, cached_node_ids_);
```

후보 위치 (Phase 1 구현 시 모두 점검):
- [L1467 근처](../src/planning/src/global_planning.cpp#L1467) `map_odom_published_ = false;` 직후 (default path 로드 후)
- `build_path_cached_safe` 마지막 단계
- patch 활성/해제로 cached 자체가 변하지는 않으므로 patch 관련 호출은 hook 불필요 (PathProgressTracker 는 `/global_path` 기준 = cached_path_ 기준이지 patch 기준이 아님 — edge_tracker 와 동일)

#### 3.2.5 pose 콜백에서 호출

[on_start_pose:3054](../src/planning/src/global_planning.cpp#L3054) 끝부분에 추가:

```cpp
void on_start_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
  // 기존 로직 ...

  // === path progress tracker 갱신 + publish (shadow mode) ===
  if (graph_loaded_ && !cached_path_.poses.empty()) {
    const double x = msg->pose.position.x;
    const double y = msg->pose.position.y;
    const auto r = progress_tracker_.update(x, y, lane_change_active_);
    if (r.valid) {
      planning_2::msg::PathTrackingState state;
      state.path_index = r.path_index;
      state.edge_id = r.node_id;
      state.distance_to_path = r.distance_to_path;
      state.s_on_path = r.s_on_path;
      state.in_lane_change_zone = r.in_lane_change_zone;
      path_tracking_state_pub_->publish(state);

      // Phase 4 cutover 시점에 in_lane_change_zone_ 멤버 갱신도 같이 활성화.
      // (현재는 self-loop 가 아직 살아있어 self-publish 결과를 다시 받는 race 회피)
      // in_lane_change_zone_ = r.in_lane_change_zone;
    }
  }
}
```

#### 3.2.6 reset hook

[`set_runtime_planning_mode`](../src/planning/src/global_planning.cpp#L546) 에서 mode 변경 시 (특히 Parking 진입/이탈 시) tracker reset:

```cpp
void set_runtime_planning_mode(PlanningMode m) {
  if (m != planning_mode_) {
    progress_tracker_.reset();
  }
  planning_mode_ = m;
}
```

### 3.3 Phase 1 게이트

- `colcon build --packages-select planning` 성공.
- 새 파일 (path_progress_tracker.hpp/cpp) 단독 컴파일 가능.
- 노드 실행 시 **에러 없이 로드** (publisher 생성 확인).
- `ros2 topic list` 에 `/path_tracking_state_v2`, `/in_lane_change_zone_v2` 등장.

---

## 4. Phase 2 — Shadow mode publish

### 4.1 구조

edge_tracker 는 그대로 살려둠. global_planning 도 동시에 v2 토픽으로 publish.

```
edge_tracker        ─/path_tracking_state─►   obstacle_roi_filter (production, PR-1.5 후 zone 도 여기서)
                    ─/in_lane_change_zone─►   global_planning self-loop (production)
global_planning     ─/path_tracking_state_v2─► (verification 용 — 아무도 구독 안 함)
                    (Bool topic v2 발행 안 함 — Revision 1)
```

이 단계에서는 **production traffic 변경 없음** — 회귀 위험 0.

### 4.2 검증 토픽 활성화 옵션

운영 시 항상 v2 publish 가 필요하지 않으므로 launch parameter 로 가드:

```cpp
// [global_planning.cpp:553 근처 load_config]
const bool enable_progress_shadow =
    declare_parameter("progress_publish_shadow", false);
if (!enable_progress_shadow) {
  // publisher 생성 skip (또는 nullptr 체크 후 publish skip)
}
```

[bfmc_global_follow.launch.py](../launch/bfmc_global_follow.launch.py) 에 `progress_publish_shadow:=true` argument 추가.

### 4.3 Phase 2 게이트

- edge_tracker, global_planning 동시 정상 동작.
- `ros2 topic hz /path_tracking_state` 와 `/path_tracking_state_v2` 둘 다 정상 rate (~pose rate).
- 메시지 필드가 채워짐 (모두 0이 아님 — 특히 path_index 가 시간에 따라 증가).
- `/path_tracking_state_v2.in_lane_change_zone` 필드도 정상 채워짐 (zone 토글 시 변화).

---

## 5. Phase 3 — 동등성 검증 (가장 중요)

### 5.1 비교 절차

#### 5.1.1 Bag 기록

```bash
ros2 launch seame_ros/launch/bfmc_global_follow.launch.py progress_publish_shadow:=true
ros2 launch perception_2 sim.launch.py
# 또는 lab.launch.py — 실차 검증 단계

ros2 bag record /path_tracking_state /path_tracking_state_v2 \
                /global_pose /global_path /track_path_node_ids \
                -o shadow_compare_$(date +%Y%m%d_%H%M%S)
# Bool 토픽은 비교 대상 아님 (PathTrackingState.in_lane_change_zone 필드로 비교).
```

다양한 시나리오 각각 1번씩:
- 평상 주행 (lap)
- lane_change 시나리오 (zone 진입/이탈 ≥ 2회)
- 장애물 patch 동작 시
- Manual reset (path 재로드 시뮬레이션)

#### 5.1.2 비교 스크립트

`scripts/compare_path_tracking.py` (새로 작성):

```python
import rosbag2_py
# ... (bag 읽어서 stamp 별로 두 토픽 비교)

# 비교 항목:
# 1. path_index 시퀀스 — frame-by-frame diff. |diff| ≤ 1 허용 (timing skew).
# 2. s_on_path — abs diff ≤ 0.05m 허용.
# 3. distance_to_path — abs diff ≤ 0.05m.
# 4. in_lane_change_zone — Bool 시퀀스. 전이 timing 차이 ≤ 1 frame.
# 5. node_id (edge_id 필드) — 정확 일치 필요.

# 출력: 통계 + 차이 큰 frame 의 timestamp 리스트
```

### 5.2 통과 기준

| 항목 | 허용 오차 | 측정 방법 |
|---|---|---|
| `path_index` | \|diff\| ≤ 1 의 frame 비율 ≥ 99% | per-frame diff |
| `s_on_path` | \|diff\| ≤ 0.05m 의 frame 비율 ≥ 99% | per-frame diff |
| `distance_to_path` | \|diff\| ≤ 0.05m 의 frame 비율 ≥ 99% | per-frame diff |
| `in_lane_change_zone` 전이 timing | \|diff\| ≤ 1 frame (50ms @ 20Hz) | 전이 stamp 비교 |
| `node_id` | 정확 일치율 ≥ 99% | per-frame diff |

### 5.3 실패 시 대응

차이 발생 → 원인 분석:

1. **path_index 가 자주 ±1 이상 어긋남**: nearest-search 휴리스틱 (window_size, prev_index 보호) 차이. Phase 1 의 휴리스틱 포팅 빠진 부분 확인.
2. **s_on_path 가 누적적으로 어긋남**: build_s_on_path 의 부동소수점 누적 차이. 단순 cumsum 이라 동일해야 정상. 다르면 path 입력 자체가 다름 → on_path_update hook 시점 검증.
3. **zone 전이가 1 frame 이상 늦거나 빠름**: lane_change_active_ 와 edge_tracker 의 mode 파라미터 동기화 문제. 진입/종료 callback timing 비교.
4. **node_id 가 다름**: cached_node_ids_ 와 edge_tracker 가 받는 /track_path_node_ids 가 다름 (있을 수 있나? — 동일해야 함, 차이 시 큰 버그).

### 5.4 Phase 3 게이트

- 위 5개 항목 모두 통과.
- 통과 못 하면 Phase 1 로 돌아가 휴리스틱 보강.
- **3회 보강 후에도 통과 못 하면 reconsider** — 흡수 보류, 사용자에게 보고.

---

## 6. Phase 4 — Cutover

### 6.1 변경 사항

#### 6.1.1 토픽 이름 정식화

[global_planning.cpp](../src/planning/src/global_planning.cpp) 의 멤버:

```cpp
std::string path_tracking_state_topic_{"/path_tracking_state"};  // shadow → 정식
// Bool 토픽 publisher 자체가 없음 (Revision 1)
```

`progress_publish_shadow` 파라미터 제거 (또는 default true 로 변경 후 이후 정리).

#### 6.1.2 edge_tracker 비활성화

[sim.launch.py:190](../src/perception_2/launch/sim.launch.py#L190) 의 `edge_tracker` 등록 라인 주석 처리 (PR-1 의 tracking_node 패턴과 동일).

```python
return LaunchDescription([
    yolo_params_arg,
    roi_filter_params_arg,
    lane_change_params_arg,
    use_sim_time_arg,
    engine_path_arg,
    obj_detect,
    # tracking_node,  ...
    # edge_tracker,   # global_planning 으로 흡수됨 — Phase 4 cutover (2026-XX-XX)
    traffic_light_selector,
    obstacle_roi_filter,
])
```

> **주의**: 이 시점에 lane_change_params_arg 는 obsolete 가 됨. global_planning 이 동일 파라미터를 자기 yaml 로 받으면 lane_change_params_arg 를 global_planning Node 에 주입하도록 [bfmc_global_follow.launch.py](../launch/bfmc_global_follow.launch.py) 수정. 또는 lane_change_node_ranges 를 [config_bfmc.yaml](../src/Params/config_bfmc.yaml) 로 통합.

#### 6.1.3 obstacle_roi_filter 정리

[obstacle_roi_filter.py](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py) 의 PathTrackingState 구독은 **유지** — path_index, distance_to_path, s_on_path 는 여전히 필요. 다만 source 가 edge_tracker → global_planning 으로 바뀜. consumer 코드 변경 불필요 (토픽 이름 동일).

#### 6.1.4 global_planning self-loop 제거 (PR-1.5 옵션 C 채택 시 이 시점에)

PR-1.5 §1.5.2 의 옵션 C 를 채택했다면 self-loop 가 cutover 까지 살아있음. 이 시점에 제거:

[global_planning.cpp:405-408](../src/planning/src/global_planning.cpp#L405) 의 `in_lane_change_zone_sub_` **제거**:

```cpp
// 제거 대상 (자기가 publish 한 토픽을 자기가 구독하던 self-loop)
// in_lane_change_zone_sub_ = create_subscription<std_msgs::msg::Bool>(
//     "/in_lane_change_zone", ...
//     std::bind(&GlobalPlanningNode::on_in_lane_change_zone, ...));
```

[`on_in_lane_change_zone`](../src/planning/src/global_planning.cpp#L2636) callback 도 함께 제거.

`in_lane_change_zone_` 멤버 ([L3420](../src/planning/src/global_planning.cpp#L3420)) 의 갱신은 **PathProgressTracker 결과로 대체** — Phase 1 §3.2.5 에서 주석 처리한 라인을 활성화:

```cpp
// on_start_pose 안, tracker.update() 호출 후
in_lane_change_zone_ = r.in_lane_change_zone;
```

`in_lane_change_zone_` 사용처 ([L2658, L2679 등](../src/planning/src/global_planning.cpp#L2679)) 는 그대로 동작 — 값을 채우는 source 만 바뀜.

**중요**: edge_tracker.py 가 `/in_lane_change_zone` Bool topic 을 publish 하지만, **이 시점에 외부 consumer 가 0** (obstacle_roi_filter 는 PR-1.5 에서 빠짐, global_planning 도 이 단계에서 빠짐). edge_tracker.py 도 곧 제거되므로 (§6.1.2) Bool topic 자체가 자연 소멸.

### 6.2 검증 (cutover 후 회귀 테스트)

| 검증 | 방법 | 통과 기준 |
|---|---|---|
| 노드 inventory | `ros2 node list` | edge_tracker 없음, tracking_node 없음 |
| Topic inventory | `ros2 topic list` | `/path_tracking_state` 정상, `/in_lane_change_zone` **없음**, v2 없음 |
| Topic publisher | `ros2 topic info /path_tracking_state` | publisher = global_planning_node |
| obstacle_roi_filter | `ros2 topic echo /planning/locked_obstacle_state` | 장애물 시나리오 동작 동일 |
| lane_change | sim/lab 에서 lane_change 시나리오 1회 | zone 진입/이탈 timing 정상 (Phase 3 검증과 동일) |
| Parking handoff (parking launch 같이 띄울 시) | parking sign trigger | mode 전환 정상 |
| Self-loop 부재 | `ros2 topic info /path_tracking_state` Subscription | global_planning 자기 자신 안 보임 (obstacle_roi_filter 만) |

### 6.3 Rollback 절차

문제 발견 시 cutover commit revert 만으로 복귀 가능 (edge_tracker.py 파일 자체는 보존된 상태):

```bash
git revert <cutover_commit_hash>
colcon build --packages-select planning perception_2
# 다시 launch
```

복귀 후 Phase 3 검증 단계로 돌아가 차이 원인 분석.

### 6.4 Phase 4 게이트

- 회귀 테스트 모두 통과.
- 사용자 (실차) 운용 1주 모니터링 후 다음 단계.

---

## 7. Phase 5 — Cleanup

### 7.1 `/track_path_node_ids` 내부화

PathProgressTracker 가 cached_node_ids_ 를 직접 사용하므로 외부 publish 불필요.

[global_planning.cpp](../src/planning/src/global_planning.cpp) 의 `node_ids_pub_` 생성 제거 + 관련 publish 호출 제거 (PR-1 의 `edge_ids_pub_` 패턴과 동일).

### 7.1b `/in_lane_change_zone` 토픽 자연 소멸 확인

PR-1.5 + Phase 4 가 완료되면 Bool 토픽의 publisher (edge_tracker), subscriber (obstacle_roi_filter, global_planning self-loop) 모두 제거됨. 토픽 자체가 ROS graph 에 남지 않음.

```bash
ros2 topic list | grep in_lane_change_zone
# 출력 없어야 정상.
```

### 7.2 edge_tracker.py 파일 제거

```bash
git rm src/planning_2/scripts/edge_tracker.py
git rm src/planning_2/config/sim_lane_change.yaml
git rm src/planning_2/config/lab_lane_change.yaml
```

(또는 파라미터 이전 후 제거 — Phase 4 에서 결정한 방식대로)

### 7.3 planning_2 의존성 정리

[src/planning_2/CMakeLists.txt](../src/planning_2/CMakeLists.txt) 에서 edge_tracker.py 등록 제거. 패키지 자체는 obstacle_path_patcher.py (이미 흡수됨, lab launch 에서만 사용?) 와 PathTrackingState.msg 만 남음.

`PathTrackingState.msg` 는 어디로?
- 옵션 A: planning_2 에 그대로 둠 (메시지만 있는 패키지).
- 옵션 B: `seame_msgs` 로 이동 — 더 cleaner. planning, perception_2 모두 seame_msgs 의존만으로 충분.

→ **옵션 B 권장** (Phase 5 추가 작업).

### 7.4 launch 정리

[sim.launch.py](../src/perception_2/launch/sim.launch.py) 의 `lane_change_params_arg` argument 제거 (또는 유지하고 deprecated 표시).

[bfmc_global_follow.launch.py](../launch/bfmc_global_follow.launch.py) 에 lane_change_node_ranges 파라미터 주입 (또는 yaml 통합).

### 7.5 self-loop 제거 검증

```bash
ros2 topic info /in_lane_change_zone
# Subscription count: 1  (obstacle_roi_filter 만)
# Publisher count: 1  (global_planning)
# global_planning 이 자기를 구독하지 않음 확인
```

### 7.6 Phase 5 게이트

- 노드 -1, 토픽 **-2** (`/track_path_node_ids`, `/in_lane_change_zone`), self-loop 0 모두 확인.
- planning_2 패키지가 메시지 정의만 남거나 deprecate.
- 1주 운용 후 회귀 없음.

---

## 8. 위험 및 대응

| 위험 | 발생 시점 | 대응 |
|---|---|---|
| 휴리스틱 포팅 빠뜨림 | Phase 1~3 | Phase 0 분석 → Phase 3 검증으로 발견. 보강 후 재검증 |
| 부동소수점 누적 차이 | Phase 3 | s_on_path 비교 시 발견. 동일 알고리즘이면 동등해야 정상. 다르면 입력 path 가 다른 것 |
| lane_change_active_ 동기화 race | Phase 3 | zone 전이 timing 비교로 발견. lane_change_started/return_completed callback 안에서 progress_tracker_.reset() 추가 |
| /path_tracking_state subscribers 가 cutover 시점에 다른 동작 | Phase 4 | obstacle_roi_filter 동등성 검증으로 발견. cutover 직전에 v2 토픽 1주 운용 후 정식 cutover |
| parking system 충돌 | Phase 4 | parking launch 같이 띄워서 회귀 테스트 |
| graph 재로드 race | Phase 1 | on_path_update hook 의 모든 위치를 정확히 trace. cached_path_ 가 갱신되는 모든 경로를 grep |

---

## 9. 일정 (작업량 추정)

| Phase | 추정 작업 시간 |
|---|---|
| **1.5** | 0.5일 (obstacle_roi_filter Bool sub 제거 + yaml 정리, sim 동작 확인) |
| 0 | 0.5 ~ 1일 (bag 분석, 임시 logger 패치, 결과 정리) |
| 1 | 1 ~ 2일 (클래스 구현 + 통합 + 빌드) |
| 2 | 0.5일 (shadow publisher 파라미터 추가, launch 수정) |
| 3 | 1 ~ 2일 (bag 기록, 비교 스크립트 작성, 시나리오별 검증) — **휴리스틱 보강 시 추가** |
| 4 | 0.5일 cutover + **1주 monitoring** |
| 5 | 0.5일 cleanup |

총 **5.5 ~ 7.5일 + 1주 monitoring**. 휴리스틱 보강이 1회 필요하면 +1~2일.

---

## 10. 시작 신호

### 10.1 우선 진입 — PR-1.5 (obstacle_roi_filter Bool 폐기)

가장 작은 작업, 즉시 가능:
1. obstacle_roi_filter.py 의 Bool subscription 제거 (§1.5.2).
2. `_path_lane_change_zone_status` 를 PathTrackingState 기반으로 재작성.
3. yaml 정리.
4. 두 launch 띄워서 lane_change 동일 동작 확인.

→ 이 단계만으로도 callback dispatch -1, 코드 단순화. Phase 0 시작 전에 land 권장.

### 10.2 Phase 0 (bag 분석) 진입

PR-1.5 land 후:
1. 기존에 기록된 lab/sim bag 위치 확인.
2. edge_tracker.py 에 임시 logger 추가 (jump_max trigger, reacquire trigger 시 logger.info).
3. bag 재생 후 로그 수집.
4. `Research/edge_tracker_heuristics_bag_analysis.md` 작성.

이 문서가 완료되면 Phase 1 (C++ 구현) 으로 진입.

---

## 11. 참고 문서

- [TWO_LAUNCH_OPTIMIZATION.md](TWO_LAUNCH_OPTIMIZATION.md) — 상위 최적화 분석. PR-2/3 가 본 plan 의 Phase 1~5 에 해당.
- [EDGE_TRACKER_VS_GLOBAL_PLANNING_INTEGRATION.md](EDGE_TRACKER_VS_GLOBAL_PLANNING_INTEGRATION.md) — 흡수 의사결정 근거 (4 라운드 토론).
- [GLOBAL_PLANNING_MODULARIZATION_PLAN.md](GLOBAL_PLANNING_MODULARIZATION_PLAN.md) — 본 흡수 후 진행할 모듈화 계획. PathProgressTracker 가 모듈화 시 추출 단위 중 하나.
- [edge_tracker.py](../src/planning_2/scripts/edge_tracker.py) — 포팅 원본.
- [global_planning.cpp:3054](../src/planning/src/global_planning.cpp#L3054) — `on_start_pose` 통합 지점.
