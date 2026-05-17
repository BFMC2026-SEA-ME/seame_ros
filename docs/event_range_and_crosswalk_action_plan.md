# Event 가시화 범위 & Crosswalk Node Action Zone 분리 계획

> 본 문서는 `path_based_sign_detection_plan.md` 이후 후속 작업이다.
> 1차는 sign detection 을 path 기준으로 옮겼고, 이번 작업은
> (a) sign event 가시화 범위와 실제 행동 범위를 분리하고
> (b) crosswalk 행동 감속 구간을 기존 map-frame box 에서 node 기반 zone 으로 옮긴다.

---

## 0. 목표 / 가정

목표:
- 표지판 인지와 `/obstacle_roi/event_xy` 가시화는 멀리서 빠르게 한다.
- 실제 crosswalk 감속은 sign detection 순간이 아니라, ego/base_link 가 미리 지정한 crosswalk node zone 안에 들어왔을 때만 수행한다.
- crosswalk node 가 숫자상 연속되지 않는 경우를 지원한다.

가정:
- crosswalk action zone 의 source of truth 는 `global_planning` 이 발행하는 `/zone_states.in_crosswalk_zone` 으로 둔다.
- `obstacle_roi_filter` 는 기존처럼 `/zone_states` 를 소비해서 `crosswalk_zone_slowdown_active` 를 켠다.
- sign detection 은 event/상태 가시화용이며, crosswalk 속도 감속을 직접 시작하지 않는다.
- 기존 box 기반 crosswalk zone 은 transition fallback 으로만 남기고, 새 기본 동작은 node 기반이다.

비목표:
- traffic light / highway / park 의 action ramp 추가.
- crosswalk sign detection 실패 시 별도 비전 fallback 설계.
- 새 node 또는 새 ROS topic 추가. `/zone_states` 메시지 필드는 그대로 사용한다.

---

## 1. 현재 코드 구조

### 1.1 Crosswalk 행동 감속

`state_tracker.py` 는 이미 crosswalk zone 과 sign slowdown 을 분리된 flag 로 갖고 있다.

- `path_in_crosswalk_zone` / `path_crosswalk_zone_valid`
- `crosswalk_zone_slowdown_active`
- `crosswalk_sign_slowdown_active`

현재 decision 은 둘 중 하나라도 켜지면 `crosswalk_target_speed` 로 감속한다.

```python
if st.crosswalk_zone_slowdown_active or st.crosswalk_sign_slowdown_active:
    return LongitudinalDecision(
        command=LONGITUDINAL_COMMAND_CHANGE,
        reason=LONGITUDINAL_REASON_CROSSWALK,
        target_speed=float(cfg.crosswalk_target_speed),
    )
```

이번 목표에서는 `crosswalk_zone_slowdown_active` 만 실제 속도 행동 trigger 로 사용한다.
`crosswalk_sign_slowdown_active` 는 더 이상 longitudinal speed 를 직접 바꾸지 않게 한다.

### 1.2 Crosswalk zone source

`obstacle_roi_filter.py` 는 `/zone_states` 를 구독하고,
`msg.in_crosswalk_zone` 을 그대로 state 에 넣는다.

```python
def _path_crosswalk_zone_status(self, now_ns: int) -> tuple[bool, bool]:
    msg, valid = self._zone_states_status(now_ns)
    if not valid:
        return False, False
    return bool(msg.in_crosswalk_zone), True
```

따라서 crosswalk action zone 을 node 기반으로 바꾸려면
`obstacle_roi_filter` 에 새 node 판정을 넣기보다 `global_planning` 의
`ZoneStates.in_crosswalk_zone` 계산을 바꾸는 것이 가장 작고 일관된 변경이다.

### 1.3 global_planning 의 현재 zone 계산

`global_planning.cpp` 의 `PathProgressTracker` 는 이미 node 기반 zone 을 처리한다.

- `lane_change_node_ranges`
- `highway_node_ranges`
- `tunnel_node_ranges`
- `fog_node_ranges`
- `ramp_node_ranges`

반면 crosswalk / parking 은 현재 pose-based box 로 계산한다.

```cpp
const bool in_cw = point_in_any_box(x, y, cfg_.crosswalk_zone_boxes);
```

이번 작업은 crosswalk 만 node 기반으로 옮긴다.

---

## 2. 설계

### 2.1 Event 가시화 범위: `sign_event_s_max_m`

sign detection/action 거리와 event publish 거리를 분리한다.

```python
sign_event_s_max_m: float = 0.0
```

- `0.0`: 비활성, 현재 동작 유지.
- `> 0.0`: path-sign mode 에서 `event_xy` 발행 범위를 `max(class_detection_s_max, sign_event_s_max_m)` 로 확장.
- 실제 행동 gate 는 class 별 `*_detection_s_max_m` 및 state action 조건을 그대로 따른다.

적용 대상:
- stop / traffic light / park / highway enter / highway exit / generic sign
- crosswalk sign event publish

주의:
- 이 파라미터는 path 기준이므로 `use_path_sign_roi=False` 인 XY mode 에는 적용하지 않는다.
- broad-phase prefilter 의 `max_sign_s` 에도 포함해야 멀리 있는 event 후보가 projection 전에 버려지지 않는다.

### 2.2 Crosswalk sign 인지와 행동 분리

Crosswalk sign 은 빠르게 인지한다.

- path-sign mode 에서 `crosswalk_sign_detection_s_max_m` 를 실제 crosswalk sign detection gate 로 활성화한다.
- `sign_event_s_max_m` 이 더 크면 event publish 는 더 멀리서도 가능하다.
- detection 결과는 `crosswalk_detected` / event visualization / debug 에 사용한다.

하지만 sign hit 자체가 speed action 을 시작하면 안 된다.

변경 원칙:
- `apply_hits()` 에서 crosswalk sign hit 를 받아도 speed action latch 를 켜지 않는다.
- `build_longitudinal_decision()` 은 crosswalk speed decision 을 `crosswalk_zone_slowdown_active` 기준으로만 낸다.
- pedestrian/path obstacle STOP 은 기존 우선순위를 유지한다.

결과:
- sign 은 멀리서 보여도 차량은 cruise 유지.
- base_link 가 crosswalk node zone 에 들어오면 `crosswalk_target_speed` 로 감속.
- node zone 을 벗어나면 기존 zone bool false 경로로 cruise 복귀.

### 2.3 Crosswalk action zone: node 기반으로 이전

`global_planning.cpp::PathProgressTracker::Config` 에 crosswalk node config 를 추가한다.

```cpp
std::vector<std::pair<int, int>> crosswalk_node_ranges;
std::unordered_set<int> crosswalk_node_ids;
```

`on_pose()` 에서 nearest path index 의 `node_id` 를 구한 뒤 crosswalk zone 을 계산한다.

```cpp
const bool cw_node_configured =
  !cfg_.crosswalk_node_ranges.empty() || !cfg_.crosswalk_node_ids.empty();

const bool in_cw_by_node = (node_id >= 0) && (
  node_in_any_range(node_id, cfg_.crosswalk_node_ranges) ||
  cfg_.crosswalk_node_ids.count(node_id) > 0
);

const bool in_cw = cw_node_configured
  ? in_cw_by_node
  : point_in_any_box(x, y, cfg_.crosswalk_zone_boxes);  // fallback only
```

이렇게 하면 기존 `ZoneStates.msg` 변경 없이 `in_crosswalk_zone` 만 node 기반으로 바뀐다.

### 2.4 불연속 node 지원

Node ID 가 숫자상 연속되지 않는 구간을 명확히 표현하기 위해 두 파라미터를 둔다.

```yaml
crosswalk_node_ranges: "101 105 118 122"
crosswalk_node_ids: "131 134 140"
```

의미:
- `crosswalk_node_ranges`: inclusive range pair 목록.
  - `"101 105 118 122"` = `[101,105] OR [118,122]`
- `crosswalk_node_ids`: 정확히 지정한 node id 목록.
  - `"131 134 140"` = `131 OR 134 OR 140`

운영 규칙:
- node id 가 실제로 연속인 구간만 range 로 쓴다.
- 중간 node id 를 포함하면 안 되는 곳은 `crosswalk_node_ids` 로 명시한다.
- 단일 node 를 range 로 쓰려면 `"131 131"` 도 가능하지만, 가독성상 `crosswalk_node_ids` 를 우선한다.
- 한 crosswalk 가 여러 조각으로 끊기면 ranges/ids 를 모두 OR 로 취급한다.

예시:

```yaml
# 1번 횡단보도: 40~43 연속
# 2번 횡단보도: 71, 75, 80 처럼 node id 가 불연속
crosswalk_node_ranges: "40 43"
crosswalk_node_ids: "71 75 80"
```

검증 포인트:
- `node_id=41` → `in_crosswalk_zone=true`
- `node_id=71` → `true`
- `node_id=72` → `false`
- `node_id=75` → `true`

### 2.5 기존 crosswalk_zone_boxes 의 역할

`crosswalk_zone_boxes` 는 새 action source 가 아니다.

전환 기간 역할:
- `crosswalk_node_ranges` 와 `crosswalk_node_ids` 가 모두 비어 있으면 기존 box 기반 `in_crosswalk_zone` 을 fallback 으로 사용한다.
- node config 가 하나라도 있으면 box 는 crosswalk action zone 계산에 쓰지 않는다.

`obstacle_roi_filter` 쪽 주의:
- 현재 `_filter_crosswalk_result_for_zone()` 은 `crosswalk_zone_boxes` 가 비어 있으면 crosswalk hit 를 clear 한다.
- node 기반 action 으로 넘어가면 box 가 비어 있어도 sign detection/event 는 살아 있어야 한다.
- 따라서 box filter 는 "box 가 설정된 경우에만 추가 필터" 로 바꾼다.

---

## 3. 변경 파일 / 함수 요약

| 파일 | 변경 내용 |
|---|---|
| `src/planning/src/global_planning.cpp` | `PathProgressTracker::Config` 에 `crosswalk_node_ranges`, `crosswalk_node_ids` 추가. `on_pose()` 의 `in_cw` 계산을 node 우선 / box fallback 으로 변경. `crosswalk_node_ranges`, `crosswalk_node_ids` 파라미터 로드 및 로그 추가. |
| `src/Params/lab_lane_change.yaml` | `crosswalk_node_ranges`, `crosswalk_node_ids` 추가. 불연속 node 는 ids 로 명시. 기존 `crosswalk_zone_boxes` 는 fallback/comment 로 유지. |
| `src/Params/sim_lane_change.yaml` | lab 과 동일한 방식으로 crosswalk node zone 추가. |
| `src/perception_2/scripts/obstacle_roi_filter/evaluator.py` | crosswalk 를 path-sign detection 대상으로 활성화. `sign_event_s_max_m` event 범위 적용. |
| `src/perception_2/scripts/obstacle_roi_filter/state_tracker.py` | crosswalk speed decision 을 `crosswalk_zone_slowdown_active` 기준으로 제한. sign hit 는 action speed 를 직접 바꾸지 않음. |
| `src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py` | `_filter_crosswalk_result_for_zone()` 이 box 미설정 시 hit 를 clear 하지 않도록 변경. |
| `src/perception_2/scripts/obstacle_roi_filter/config.py` | `sign_event_s_max_m` 추가. crosswalk sign action 을 비활성/분리하는 config 가 필요하면 `crosswalk_sign_action_enabled: false` 기본 추가. |
| `src/perception_2/params/obstacle_roi_filter_path_sign.yaml` | `sign_event_s_max_m` 노출. crosswalk action 은 `/zone_states.in_crosswalk_zone` 를 따름을 주석으로 명시. |

`ZoneStates.msg` 는 변경하지 않는다.

---

## 4. 파라미터 가이드

### 4.1 obstacle_roi_filter

```yaml
use_path_sign_roi: true
sign_event_s_max_m: 1.8
crosswalk_sign_detection_s_max_m: 1.2
crosswalk_target_speed: 20.0
```

의미:
- `1.8m` 부터 crosswalk sign event 가시화 가능.
- `1.2m` 부터 crosswalk sign detection/debug 가능.
- speed action 은 위 detection 값과 무관하게 `/zone_states.in_crosswalk_zone` 이 true 일 때만 발생.

### 4.2 global_planning / lane_change params

```yaml
crosswalk_node_ranges: "40 43 118 122"
crosswalk_node_ids: "71 75 80"

# fallback only. node config 가 비어 있을 때만 in_crosswalk_zone 계산에 사용.
crosswalk_zone_boxes: "[0.8, 10.3, 1.95, 9.32], ..."
```

튜닝 기준:
- 감속을 시작하고 싶은 첫 node 를 포함한다.
- 횡단보도 통과가 끝나는 node 까지 포함한다.
- node id 가 중간에 끊기거나 다른 지점과 숫자상 섞이면 range 로 묶지 말고 ids 로 둔다.
- nearest path index 기반이므로 entry/exit 에서 한두 프레임 흔들리면 앞뒤 node 를 한 개씩 더 포함한다.

---

## 5. 검증 시나리오

### 5.1 Node zone 산출

실행:
- `global_planning` launch 후 `/zone_states` 확인.

검증:
- ego/base_link nearest node 가 `crosswalk_node_ranges` 안이면 `in_crosswalk_zone=true`.
- `crosswalk_node_ids` 에 명시된 node 에서 true.
- ranges 사이 gap 또는 ids 에 없는 node 에서 false.
- `crosswalk_node_ranges`/`crosswalk_node_ids` 가 모두 비어 있으면 기존 box 기반 fallback 이 동작.

### 5.2 빠른 sign 인지와 행동 분리

조건:
- `sign_event_s_max_m > crosswalk_sign_detection_s_max_m`
- crosswalk node zone 밖에서 crosswalk sign 이 먼저 보이는 상황.

검증:
- `/obstacle_roi/event_xy` 는 먼저 발행될 수 있다.
- longitudinal command 는 아직 cruise 또는 다른 우선순위 decision 을 유지한다.
- `/zone_states.in_crosswalk_zone=true` 가 되는 순간 crosswalk target speed 로 감속한다.

### 5.3 불연속 node

예시 config:

```yaml
crosswalk_node_ranges: "40 43"
crosswalk_node_ids: "71 75 80"
```

검증:
- 40, 41, 42, 43: true
- 44~70: false
- 71: true
- 72~74: false
- 75: true
- 76~79: false
- 80: true

### 5.4 회귀

- `crosswalk_node_ranges`/`crosswalk_node_ids` 둘 다 비움: 기존 `crosswalk_zone_boxes` 로 `in_crosswalk_zone` 산출.
- `/zone_states` timeout: `path_crosswalk_zone_valid=false`, crosswalk zone slowdown 비활성.
- pedestrian/path obstacle STOP 우선순위는 기존 유지.
- stop sign / traffic light / highway / parking 동작은 sign event 범위 확장 외 행동 변화 없음.

---

## 6. 구현 체크리스트

- [ ] `global_planning.cpp`: `crosswalk_node_ranges`, `crosswalk_node_ids` config 추가.
- [ ] `global_planning.cpp`: `parse_node_ids()` 또는 int-list parser 추가.
- [ ] `global_planning.cpp`: `in_crosswalk_zone = node 기반 우선, box fallback` 으로 변경.
- [ ] `src/Params/lab_lane_change.yaml`: crosswalk node config 추가.
- [ ] `src/Params/sim_lane_change.yaml`: crosswalk node config 추가.
- [ ] `evaluator.py`: crosswalk path-sign detection/event 범위 적용.
- [ ] `config.py`: `sign_event_s_max_m` 추가 및 validate.
- [ ] `state_tracker.py`: crosswalk speed action 을 zone bool 기준으로 제한.
- [ ] `obstacle_roi_filter.py`: crosswalk box filter 를 optional filter 로 변경.
- [ ] 검증: `/zone_states` 에서 연속/불연속 node true/false 확인.
- [ ] 검증: sign event 는 먼저 뜨고, speed 감속은 node zone 진입 후에만 발생하는지 확인.
