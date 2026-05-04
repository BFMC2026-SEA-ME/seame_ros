# Connector Path Zone 추적 계획

작성일: 2026-04-30
갱신일: 2026-05-01 — local_path 경로 제거 반영 (`set_active_path_from_local`, `local_active_`, `local_node_ids_` 등 사라짐)
대상 워크스페이스: `/home/dongmin/seame/seame_ros`
관련 모듈: `planning/global_planning.cpp` (PathProgressTracker)

## 1. 목표

**default mode 의 connector path 구간 위에서도 `in_lane_change_zone` / `in_highway_zone` 판정이 ego 의 실제 위치 기준으로 정확히 동작**하도록 PathProgressTracker 입력 path 를 selected_path_ 기반으로 전환.

```
[현재]
ego on connector ───► tracker on cached_path_ → cached 시작점의 node_id 만 봄
                      → ego 의 실제 connector 위치와 무관한 zone 결과

[변경 후]
ego on connector ───► tracker on selected_path_ (= start_seg + connector + cached)
                      → ego 의 selected_path index 정확히 매핑
                      → ego 위치 기준 연속적 zone 결과
```

**해결되는 문제**:
- manual_start 가 zone 안 노드 근처일 때 connector 위에서 zone=false 로 잘못 판정
- ego 가 connector 통과해 zone 진입했는데 cached_uid 안 바뀌어 tracker 가 못 따라감
- car_follow / lane_change / highway_mode 등 zone-기반 의사결정이 connector 위에서 오작동
- connector merge 직후 zone 진입 edge 를 놓침 (highway_zone fallback 의 rising edge 미발화)

## 2. 현재 인프라 분석

### 2.1 PathProgressTracker 가 cached_path_ 만 보는 현 구조

[global_planning.cpp:3524-3534](../../src/planning/src/global_planning.cpp#L3524) (on_timer):

```cpp
if (!cached_node_ids_.empty() && cached_node_ids_.size() == cached_path_.poses.size()) {
  const uint64_t cached_uid = compute_path_uid(cached_path_);
  if (cached_uid != path_progress_tracker_uid_) {
    path_progress_tracker_uid_ = cached_uid;
    std::vector<geometry_msgs::msg::Point> pts;
    pts.reserve(cached_path_.poses.size());
    for (const auto& ps : cached_path_.poses) {
      pts.push_back(ps.pose.position);
    }
    path_progress_tracker_.set_path(pts, cached_node_ids_);
  }
}
```

cached_uid 가 변할 때만 set_path 호출. cached_path_ 는 connector 미포함이므로 tracker 는 connector 영역을 절대 못 봄.

### 2.2 connector_node_ids 의 생성 위치

[resolve_default_connector_start():2371-2400](../../src/planning/src/global_planning.cpp#L2371):

```cpp
bool resolve_default_connector_start(
  const PoseStamped& start_pose,
  const std::string& default_start_id,
  std::string& out_start_id,
  nav_msgs::msg::Path& out_path,
  std::vector<int>& out_edge_ids,
  std::vector<int>& out_node_ids)        // ← connector 의 node_ids 이미 생성 중
{
  ...
  build_path_message_from_nodes(
    candidate.first, default_start_id,
    candidate_path, candidate_edge_ids,
    candidate_node_ids, nullptr);
  ...
}
```

`build_path_message_from_nodes()` 가 A* 결과 path 와 함께 node_ids 채움. **즉 connector_node_ids 는 사용 가능한 상태로 이미 만들어져 있음**.

### 2.3 다른 모드와의 비대칭

selected_node_ids_ 채우는 패턴 정리 (local_path 경로 제거 후):

| 함수 | selected_node_ids_ 처리 |
|---|---|
| `set_active_path_from_global()` ([:2493](../../src/planning/src/global_planning.cpp#L2493)) | `= cached_node_ids_` |
| `set_active_path_global_trimmed_from_pose()` ([:2594](../../src/planning/src/global_planning.cpp#L2594)) | `assign(cached_node_ids_.begin() + idx, end)` |
| **`combine_entry_path_with_default()`** ([:2070](../../src/planning/src/global_planning.cpp#L2070)) | **`.clear()` ← 비대칭** |

connector mode 만 selected_node_ids_ 가 비어 있음. 이게 tracker 가 selected_path_ 못 쓰는 직접 원인.

> 참고: `set_active_path_from_local()` 및 local_path 관련 경로 (`local_node_ids_`, `local_active_`, `lane_change_active_`, `on_local_path/on_lane_change_started/on_lane_return_completed`)는 2026-05-01 cleanup 으로 모두 제거됨. lane change 는 obstacle_patcher (in-process patch) 가 담당하고 selected_path_ 자체를 갈아치우는 모드는 default(global) / global_trimmed / connector 3 종류뿐.

### 2.4 selected_path_ 의 실제 구성 (connector 활성 시)

[combine_entry_path_with_default():1976-2082](../../src/planning/src/global_planning.cpp#L1976):

```
merged.poses = [
    start_seg_interpolated_points...    // append_linear_segment(start_ps → connector.front)
                                         //   → 보간점 N 개 (graphML node_id 없음)
    connector_path.poses[0..M-1]         // connector_node_ids 와 1:1 대응
    cached_path_.poses[default_begin..]  // cached_node_ids_[default_begin..] 와 1:1 대응
]
```

merged.size() = `K + M + (cached.size() - default_begin)` where K = start_seg 보간점 수.

`connector_offset_idx_` = merged 안에서 cached 시작 index = `K + M` (or `K + M - 1` if default_begin=1).

### 2.5 connector merge 후 동작

[maybe_finish_default_entry_connector():2184-2227](../../src/planning/src/global_planning.cpp#L2184):

```cpp
default_connector_active_ = false;
// selected_path_ 통째 교체하지 않음 (control 측 size_changed reseed 회피)
```

merge confirmed 후에도 selected_path_ 는 통째 유지 (connector portion 그대로). 즉 selected_node_ids_ 도 잘릴 필요 없음, ego 가 자연스럽게 cached portion 으로 진행하면 PathProgressTracker 의 prev_index 가 알아서 따라감.

## 3. 변경 설계

### 3.1 핵심 — selected_node_ids_ 를 selected_path_ 와 동일 size 로 채움

`combine_entry_path_with_default()` 에서 selected_node_ids_ 를 비우는 대신, **merged.poses.size() 와 정확히 일치하는 vector** 로 채움:

```
selected_node_ids_[i] = (merged.poses[i] 가 어느 source 에서 왔는가에 따라)
  - start_seg 보간점        → -1 (sentinel, zone = false)
  - connector_path 의 j 번째 → connector_node_ids[j]
  - cached_path 의 k 번째   → cached_node_ids_[k]
```

**구현**: append 시점마다 동시에 selected_node_ids_ 에 push_back. start_seg 의 보간점은 -1, connector portion 은 connector_node_ids, cached portion 은 cached_node_ids_[default_begin..].

### 3.2 Tracker source 를 selected 우선으로

on_timer 의 set_path 호출부 변경:

```cpp
// 현재 (cached only)
path_progress_tracker_.set_path(cached_pts, cached_node_ids_);

// 변경 후 (selected 우선, cached fallback)
const auto& src_path =
    (selected_node_ids_.size() == selected_path_.poses.size() && !selected_node_ids_.empty())
    ? selected_path_ : cached_path_;
const auto& src_node_ids =
    (selected_node_ids_.size() == selected_path_.poses.size() && !selected_node_ids_.empty())
    ? selected_node_ids_ : cached_node_ids_;
```

selected_node_ids_ 가 제대로 채워져 있고 size 일치하면 selected, 아니면 cached. 이렇게 하면:
- connector 활성 시: selected = start_seg + connector + cached → 정확
- connector merge 후: selected 유지 (그대로 사용 가능) → 정확
- global trimmed: selected = cached[idx:] + cached_node_ids_[idx:] → 정확
- 회귀 fallback: cached 사용

### 3.3 uid 기반 set_path 갱신 — selected_uid 도 추적

현재는 `path_progress_tracker_uid_` 가 cached_uid 만 추적. selected_path_ 변경(connector 빌드, replan) 시에도 set_path 호출되어야 함.

`compute_path_uid(selected_path_)` 결과로 uid 추적하도록 변경:

```cpp
const uint64_t src_uid = compute_path_uid(src_path);
if (src_uid != path_progress_tracker_uid_) {
  path_progress_tracker_uid_ = src_uid;
  std::vector<Point> pts; pts.reserve(src_path.poses.size());
  for (const auto& ps : src_path.poses) pts.push_back(ps.pose.position);
  path_progress_tracker_.set_path(pts, src_node_ids);
}
```

### 3.4 Boundary 보간점의 node_id sentinel

start_seg 의 보간점은 어떤 graphML node 에도 속하지 않음 (start_pose ↔ connector 첫 노드 사이 직선 보간). 이 영역에서는:
- **node_id = -1** 사용 (PathProgressTracker 가 `node_id >= 0 && node_in_any_range(...)` 체크하므로 -1 자동으로 zone=false)
- 즉 보간점 위에서는 in_lane_change_zone=false, in_highway_zone=false 반환 → 안전 (zone 밖 가정)

**이게 의도된 동작인가?** 보간점은 graphML 외부 (manual start ↔ track entry 사이) 라 zone 안일 수 없음. -1 sentinel 이 정합.

### 3.5 변경 범위 요약

| 파일 | 변경 |
|---|---|
| [src/planning/src/global_planning.cpp](../../src/planning/src/global_planning.cpp) | `combine_entry_path_with_default()` 에서 selected_node_ids_ 채우기 (~30 줄). on_timer 의 set_path 호출부에서 source 선택 (~10 줄). 합계 ~40 줄 |

다른 함수 (set_active_path_from_global, _global_trimmed) 는 이미 selected_node_ids_ 정상 채움 → 변경 불필요.

## 4. 파일별 상세 변경

### 4.1 `combine_entry_path_with_default()` — selected_node_ids_ 채우기

[global_planning.cpp:1976-2082](../../src/planning/src/global_planning.cpp#L1976) 변경:

#### 4.1.1 함수 시그니처 — connector_node_ids 인자 추가

```cpp
// 변경 전
bool combine_entry_path_with_default(
    const PoseStamped& start_pose,
    const nav_msgs::msg::Path& connector_path)

// 변경 후
bool combine_entry_path_with_default(
    const PoseStamped& start_pose,
    const nav_msgs::msg::Path& connector_path,
    const std::vector<int>& connector_node_ids)   // ← 추가
```

호출부 [try_build_default_entry_connector():2164](../../src/planning/src/global_planning.cpp#L2164):
```cpp
// 변경 전
if (!combine_entry_path_with_default(start_pose, connector_path)) {

// 변경 후
if (!combine_entry_path_with_default(start_pose, connector_path, connector_node_ids)) {
```

#### 4.1.2 append 시점에 node_ids vector 동기화

`append_linear_segment` lambda 가 보간점을 만들 때 selected_node_ids_ 에도 -1 push:

```cpp
auto append_linear_segment =
  [&](const PoseStamped& from, const PoseStamped& to) {
    ...
    for (int i = 0; i < segments; ++i) {
      ...
      if (merged.poses.empty() || ...) {
        merged.poses.push_back(ps);
        merged_node_ids.push_back(-1);   // ← sentinel
      }
    }
  };
```

connector portion:
```cpp
for (size_t i = 0; i < connector_path.poses.size(); ++i) {
  auto ps = connector_path.poses[i];
  ...
  if (merged.poses.empty() || ... > 1e-6) {
    continue;
  }
  merged.poses.push_back(ps);
  // connector_node_ids size 가 connector_path 와 일치한다는 가정
  const int nid = (i < connector_node_ids.size()) ? connector_node_ids[i] : -1;
  merged_node_ids.push_back(nid);
}
```

cached portion:
```cpp
for (size_t i = default_begin; i < cached_path_.poses.size(); ++i) {
  ...
  merged.poses.push_back(ps);
  const int nid = (i < cached_node_ids_.size()) ? cached_node_ids_[i] : -1;
  merged_node_ids.push_back(nid);
}
```

#### 4.1.3 selected_node_ids_ 에 commit

함수 끝 부근:
```cpp
selected_path_ = std::move(merged);
selected_edge_ids_.clear();   // edge_ids 는 일단 그대로 비움 (별도 plan)
selected_node_ids_ = std::move(merged_node_ids);   // ← clear 대신 채움
default_connector_active_ = true;
...
```

> `local_active_ = false` 라인은 cleanup 으로 사라짐. 별도 가드 추가 불필요.

**검증**: `selected_node_ids_.size() == selected_path_.poses.size()` 강제. assert 또는 RCLCPP_ERROR 로 mismatch 시 set_active_path_from_global() fallback.

### 4.2 on_timer set_path 호출부 — source 선택 + selected uid 추적

[global_planning.cpp:3521-3535](../../src/planning/src/global_planning.cpp#L3521) 변경:

```cpp
// ─── 3) PathProgressTracker 갱신 — selected_path_ 우선, cached fallback ───
//     selected_path_ 가 connector + cached 합쳐진 경우, selected_node_ids_ 도
//     동기화되어 있으면 selected 사용. 그렇지 않으면 cached fallback.
const bool selected_usable =
    (!selected_path_.poses.empty() &&
     selected_node_ids_.size() == selected_path_.poses.size());
const bool cached_usable =
    (!cached_path_.poses.empty() &&
     cached_node_ids_.size() == cached_path_.poses.size());

const nav_msgs::msg::Path* src_path = nullptr;
const std::vector<int>* src_node_ids = nullptr;
if (selected_usable) {
  src_path = &selected_path_;
  src_node_ids = &selected_node_ids_;
} else if (cached_usable) {
  src_path = &cached_path_;
  src_node_ids = &cached_node_ids_;
}

if (src_path != nullptr) {
  const uint64_t src_uid = compute_path_uid(*src_path);
  if (src_uid != path_progress_tracker_uid_) {
    path_progress_tracker_uid_ = src_uid;
    std::vector<geometry_msgs::msg::Point> pts;
    pts.reserve(src_path->poses.size());
    for (const auto& ps : src_path->poses) {
      pts.push_back(ps.pose.position);
    }
    path_progress_tracker_.set_path(pts, *src_node_ids);
  }
}
```

### 4.3 set_active_path_from_global / global_trimmed — selected_node_ids_ size 보장 확인

[set_active_path_from_global():2489](../../src/planning/src/global_planning.cpp#L2489): `= cached_node_ids_` 그대로 → cached_node_ids_ size 가 cached_path_ 와 일치하므로 selected_path_ 와도 일치 (둘 다 cached 그대로). **변경 불필요**.

[set_active_path_global_trimmed_from_pose():2567](../../src/planning/src/global_planning.cpp#L2567): trim 후 size 일치 보장. **변경 불필요**.

## 5. 시나리오

### 시나리오 A — manual_start 가 zone 밖, connector 도 zone 밖, cached 진입 후 zone 진입 (가장 흔함)

```
manual_start ─►(connector)─► cached_start ─► ... ─► [zone 진입]
                  zone=false        zone=false           zone=true (rising)
```

- connector 위: -1 sentinel + connector_node_ids 보간 → zone 평가 정확 (대부분 zone 밖)
- cached 진입: cached_node_ids 정상 적용
- zone 진입: rising edge 정확히 캡처 → highway_zone fallback 의 mission_event 정상 발화

### 시나리오 B — manual_start 가 zone 안 (엣지 케이스)

```
manual_start (zone 안) ─►(connector)─► cached_start ─► ... 
        zone=true                         zone=false (zone 빠져나감)
```

connector_node_ids 가 zone 안 노드 포함 → tracker 가 connector 위에서 zone=true 정확히 반환. **현재 코드는 cached_start 의 node_id 만 봐서 항상 zone=false** → 이 plan 으로 정확해짐.

### 시나리오 C — connector 가 zone 통과 (또 다른 엣지)

```
manual_start ─►(zone 통과 connector)─► cached_start
                  zone=true (mid)         zone=false
```

connector 의 중간이 zone 안 → 그 구간에서 tracker zone=true. zone falling edge 도 정확히 발화 → highway_zone fallback 의 OFF mission_event 정상 동작.

### 시나리오 D — connector merge 직후

```
maybe_finish_default_entry_connector() 실행:
  - default_connector_active_ = false
  - selected_path_ 그대로 유지 (사이즈 변경 없음 — 의도된 동작)
  - selected_node_ids_ 도 그대로 유지 → tracker 계속 selected 사용
  - ego 는 cached portion 으로 자연스럽게 진행 → prev_index hysteresis 유지
```

### 시나리오 E — replan / set_active_path_from_global 호출

```
- selected_path_ = cached_path_
- selected_node_ids_ = cached_node_ids_
- selected_uid = cached_uid → tracker.set_path(cached) 호출 (또는 같은 uid 면 skip)
- 정상 동작
```

> lane_change 는 in-process obstacle_patcher 가 selected_path_ 를 직접 변형하지 않고 control 측 patch 로 처리. selected_path_ 자체를 바꾸는 mode 는 default / global_trimmed / connector 셋뿐이라 zone 추적 관점에서는 위 시나리오들로 모두 cover.

## 6. 엣지 케이스

| 상황 | 동작 |
|---|---|
| connector_node_ids size != connector_path size | combine_entry 에서 fallback to -1 (안전) + WARN 로그. resolve_default_connector_start 에서 invariant 보장됨 |
| connector_path 가 비어있음 (start_pose 가 default_start 와 매우 가까움) | append_linear_segment 만 보간점 추가 → 모든 -1 → tracker 가 zone=false 반환 (현재와 거의 동일) |
| cached_node_ids_ 가 비어있음 (CSV 에 node_id 없음) | combine_entry 에서 cached portion 도 -1 sentinel → tracker 항상 zone=false → zone 기능 비활성 (안전 fallback) |
| compute_path_uid 가 selected vs cached 충돌 | 같은 path 면 동일 uid. selected = cached (set_active_path_from_global) 시 같은 uid → set_path 안 불림 (정상, idempotent) |
| selected_path_ 가 비어있는 transient | src_path nullptr 처리 → tracker.set_path 호출 안 함 → 이전 path 유지 (또는 첫 호출이면 zone=valid=false) |
| connector merge 후 새 cached_path_ 도착 (replan) | cached_path_ 변경 + selected_path_ 도 set_active_path_from_global 으로 갈아치워짐 → selected_uid 변경 → set_path 호출 → 정상 |

## 7. 검증 방법

### 7.1 회귀 — manual_start 가 cached_start 와 매우 가까움

connector 가 안 만들어지고 set_active_path_from_global 직접 호출되는 케이스. selected_path_ = cached_path_, selected_node_ids_ = cached_node_ids_ → tracker 동작 변경 전과 동일. `/in_lane_change_zone` 토픽 시계열 비교.

### 7.2 핵심 — manual_start 가 zone 근처

manual_start 를 lane_change_zone 직전 (예: node_id 150 부근, lane_change_zone start=151) 에 두고 시작:
- 변경 전: connector 위에서 tracker 가 cached_start (151+) 를 보고 zone=true 부터 시작 → 잘못
- 변경 후: connector 가 150 → 165 잇는 path, 보간점 + connector_node_ids 정확히 추적 → zone 진입 시점 (151 근처) 에 rising edge 발화

`ros2 topic echo /in_lane_change_zone` 시계열로 시점 비교.

### 7.3 핵심 — highway_zone 의 zone fallback edge 검증

manual_start 가 highway_zone 직전 → connector 통과 → highway_zone 진입.
- 변경 전: cached 시작점의 node_id 가 highway_zone 안이면 connector 위에서 highway_mode 강제 ON (잘못된 시점)
- 변경 후: ego 가 실제로 highway_zone 진입하는 시점에만 rising edge

`mission_event 3` (highway_enter) 발화 시점 확인.

### 7.4 connector merge transient 검증

- merge 직전 (default_connector_active=true) → tracker selected 사용
- merge 직후 (default_connector_active=false, selected_path_ 유지) → tracker 계속 selected 사용
- prev_index hysteresis 가 transient 에 jump 안 하는지 (`zone_jump_max=80`, `zone_window_size=80` 가드)

ego 좌표 + nearest path index (debug log 추가) 로 검증.

### 7.5 노이즈 robust

global_pose 노이즈 시뮬: 좌표에 ±5cm 가우시안 추가 → tracker 의 reacquire_dist_threshold (1.0m) 안에서 안정적으로 잘 추적하는지.

## 8. 단계별 적용 순서

1. **(1)** `combine_entry_path_with_default` 시그니처에 `connector_node_ids` 인자 추가. 호출부 ([:2164](../../src/planning/src/global_planning.cpp#L2164)) 인자 전달. 빌드.
2. **(1)** combine 함수 안에서 `merged_node_ids` 채움 + `selected_node_ids_ = move(merged_node_ids)`. assertion size 일치. 빌드.
3. **(2)** on_timer 의 set_path 호출부에서 source 선택 (selected 우선, cached fallback). selected_uid 추적. 빌드.
4. **(2)** sim 회귀 테스트 — manual_start 가 cached_start 가까운 케이스에서 변경 전후 동일 동작 확인 (검증 7.1).
5. **(3)** sim 핵심 검증 — manual_start 가 zone 근처 케이스 (검증 7.2, 7.3).
6. **(3)** connector merge transient 검증 (검증 7.4).
7. **(4)** 실차 검증.

각 단계 후 빌드 통과 + 회귀 OK 기준으로 끊기. 1~2 까지 동작 변화 거의 없음 (selected_node_ids_ 만 채워지고 tracker 는 여전히 cached 사용).

## 9. 도입하지 않은 옵션

| 옵션 | 도입 안 한 이유 |
|---|---|
| **옵션 B — connector 활성 시 valid=false 강제** | 단순하지만 connector 위에서 모든 zone 기능 비활성. manual_start 가 zone 안인 케이스를 제대로 못 다룸. 1~2 줄 fix 라 빠른 임시 막기로는 가능 (긴급 시 patch 용) |
| connector_offset_idx_ 를 PathProgressTracker 에 전달해 tracker 가 connector 영역 자체를 zone 평가에서 배제 | 의미상 그른 거동 (manual_start 가 zone 안이면 connector 위에서도 zone 안 판정해야 함). 단지 connector 라는 이유로 제외하면 안 됨 |
| start_seg 보간점에 인접 connector_node_id 채움 | 보간점은 graphML 외부 영역. -1 sentinel 이 의미상 정합 (zone 밖). 보간점에 inside-zone node_id 강제 매핑하면 false-positive zone 진입 발생 |
| selected_edge_ids_ 도 같이 채움 | edge_ids 는 zone 판정에 안 쓰임 (node_ids 만 사용). edge_ids 사용처 (patch path 생성) 는 별개 plan |
| selected_path_ 별도 uid 시스템 도입 | `compute_path_uid(selected_path_)` 호출이 매 timer 주기 (~50Hz) 한 번. selected_path_ size ~수백 점이라 hash 비용 무시 가능. 별도 시스템 과함 |

## 10. 한 줄 요약

`combine_entry_path_with_default()` 에서 `selected_node_ids_.clear()` 하던 것을 **`selected_path_.poses.size()` 와 동일 size 의 vector** 로 채우고 (connector portion = `connector_node_ids`, cached portion = `cached_node_ids_[default_begin..]`, start_seg 보간점 = -1 sentinel), `on_timer` 의 set_path 호출부에서 cached 대신 **selected 우선 사용** (size 일관성 만족 시) 하도록 source 선택 로직을 추가한다. 약 40 줄 변경, manual_start 가 zone 근처/안 인 엣지 케이스에서 zone 판정이 정확해진다.
