# Highway Zone (path 기반 자동 highway_mode 전환) 계획

작성일: 2026-04-29
대상 워크스페이스: `/home/dongmin/seame/seame_ros`

## 1. 목표

Highway enter/exit **표지판 감지 실패에도** 차량이 highway 구간을 자동으로 인식하여 속도를 올리고/내리도록 한다.

- **표지판 잡히면**: 즉시 반응 (현재 동작 유지)
- **표지판 못 잡아도**: 차량이 path의 highway 구간을 벗어나면 highway_mode 자동 OFF
- **표지판이 잡히기 전이라도**: highway 구간에 진입하면 highway_mode 자동 ON

`lane_change_zone`이 이미 정확히 같은 패턴으로 작동 중 → **동일 인프라 확장**.

## 2. 현재 인프라 분석

### 2.1 PathProgressTracker (이미 있음)

[global_planning.cpp:312-420](../../src/planning/src/global_planning.cpp#L312-L420):

```cpp
class PathProgressTracker {
public:
  struct Config {
    int    window_size{80};
    int    jump_max{80};
    double reacquire_dist_threshold{1.0};
    std::vector<std::pair<int, int>> lane_change_node_ranges;  // ← 단일 zone
  };

  std::pair<bool, bool> on_pose(double x, double y);
  // returns (in_lane_change_zone, valid)
};
```

동작:
- `cached_path_` + `cached_node_ids_` 보관
- `/global_pose` 콜백에서 `on_pose()` 호출 → nearest path index → node_id 결정
- `node_id ∈ lane_change_node_ranges` 면 in_zone=true
- `/in_lane_change_zone` Bool 토픽으로 publish ([:471, :3251](../../src/planning/src/global_planning.cpp#L471))

### 2.2 YAML 정의

[src/Params/sim_lane_change.yaml](../../src/Params/sim_lane_change.yaml):

```yaml
global_planning_node:
  ros__parameters:
    zone_window_size: 80
    zone_jump_max: 80
    zone_reacquire_dist_threshold: 1.0
    lane_change_node_ranges:
      "151 163 165 176 305 316 319 330 ..."
```

문자열로 node_id 쌍 나열, parse_node_ranges()로 파싱.

### 2.3 소비측 — state_tracker.py

[state_tracker.py:360-365](../../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L360-L365):

```python
if hits.highway_enter_hit:
    st.highway_mode = True
    self._set_mission_event(3, now_ns, cfg)
if hits.highway_exit_hit:
    st.highway_mode = False
    self._set_mission_event(4, now_ns, cfg)
```

**현재는 표지판 감지(`highway_enter_hit`/`highway_exit_hit`)에만 의존.** zone 정보 안 씀.

## 3. 변경 설계

### 3.1 핵심 아이디어

PathProgressTracker가 **두 개의 zone을 동시에 추적**하도록 확장하고, state_tracker가 zone과 표지판을 OR로 결합한다.

```
highway_mode ON  : highway_enter_hit  OR  in_highway_zone (rising edge)
highway_mode OFF : highway_exit_hit   OR  NOT in_highway_zone (falling edge)
```

zone은 **path 기반**이라 global_pose 노이즈에 강하고 (nearest path index만 사용), graphML SSOT와 자동 일치.

### 3.2 변경 범위 요약

| 파일 | 변경 |
|---|---|
| [src/planning/src/global_planning.cpp](../../src/planning/src/global_planning.cpp) | PathProgressTracker Config에 `highway_node_ranges` 추가, on_pose 반환 확장, `/in_highway_zone` publisher 추가, YAML param 파싱 |
| [src/Params/sim_lane_change.yaml](../../src/Params/sim_lane_change.yaml) (또는 신설) | `highway_node_ranges: "..."` 추가 |
| [src/perception_2/scripts/obstacle_roi_filter/config.py](../../src/perception_2/scripts/obstacle_roi_filter/config.py) | `highway_zone_bool_topic: str = "/in_highway_zone"` 추가 |
| [src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py) | `/in_highway_zone` 구독, state로 전달 |
| [src/perception_2/scripts/obstacle_roi_filter/state_tracker.py](../../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py) | `path_in_highway_zone` 필드 + zone 기반 highway_mode 결정 |
| [launch 파일](../../src/perception_2/launch/sim.launch.py) | 코멘트 업데이트 (코드 변경 없음 — 토픽 자동 연결) |

기존 `lane_change_zone` 동작은 그대로, **추가만** 됨.

## 4. 파일별 상세 변경

### 4.1 `global_planning.cpp` — PathProgressTracker 확장

#### 4.1.1 Config에 highway_node_ranges 추가

```cpp
struct Config {
  int    window_size{80};
  int    jump_max{80};
  double reacquire_dist_threshold{1.0};
  std::vector<std::pair<int, int>> lane_change_node_ranges;
  std::vector<std::pair<int, int>> highway_node_ranges;   // ← 추가
};
```

#### 4.1.2 on_pose 반환 확장

기존:
```cpp
std::pair<bool, bool> on_pose(double x, double y);
// returns (in_lane_change_zone, valid)
```

변경:
```cpp
struct ZoneResult {
  bool in_lane_change_zone{false};
  bool in_highway_zone{false};
  bool valid{false};
};
ZoneResult on_pose(double x, double y);
```

내부 로직: 기존 `node_in_any_range(node_id)`를 두 ranges에 대해 각각 호출:

```cpp
const bool in_lc = (node_id >= 0) && node_in_any_range(
    node_id, cfg_.lane_change_node_ranges);
const bool in_hw = (node_id >= 0) && node_in_any_range(
    node_id, cfg_.highway_node_ranges);
return ZoneResult{in_lc, in_hw, true};
```

`node_in_any_range` 헬퍼는 기존에 cfg_.lane_change_node_ranges만 보던 것을 `const std::vector<std::pair<int,int>>& ranges` 인자 받도록 일반화.

#### 4.1.3 새 publisher 추가

[global_planning.cpp:471-472](../../src/planning/src/global_planning.cpp#L471) 부근:

```cpp
in_lane_change_zone_pub_ = create_publisher<std_msgs::msg::Bool>(
    "/in_lane_change_zone", rclcpp::QoS(10));
in_highway_zone_pub_ = create_publisher<std_msgs::msg::Bool>(   // ← 추가
    "/in_highway_zone", rclcpp::QoS(10));
```

멤버 변수도 추가:
```cpp
rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr in_highway_zone_pub_;
bool in_highway_zone_{false};
```

#### 4.1.4 on_pose 호출부 — 두 zone 모두 publish

[global_planning.cpp:3245-3252](../../src/planning/src/global_planning.cpp#L3245-L3252) 변경:

```cpp
if (!path_progress_tracker_.empty()) {
  const auto res = path_progress_tracker_.on_pose(
      msg->pose.position.x, msg->pose.position.y);
  in_lane_change_zone_ = res.in_lane_change_zone;
  in_highway_zone_ = res.in_highway_zone;

  std_msgs::msg::Bool zone_msg;
  zone_msg.data = res.in_lane_change_zone;
  in_lane_change_zone_pub_->publish(zone_msg);

  std_msgs::msg::Bool hw_msg;
  hw_msg.data = res.in_highway_zone;
  in_highway_zone_pub_->publish(hw_msg);
}
```

#### 4.1.5 YAML 파라미터 파싱

[global_planning.cpp:519-536](../../src/planning/src/global_planning.cpp#L519) 부근에 추가:

```cpp
const std::string ranges_str =
    declare_parameter<std::string>("lane_change_node_ranges", "");
tcfg.lane_change_node_ranges = parse_node_ranges(ranges_str);

const std::string hw_ranges_str =                                    // ← 추가
    declare_parameter<std::string>("highway_node_ranges", "");
tcfg.highway_node_ranges = parse_node_ranges(hw_ranges_str);

if (tcfg.highway_node_ranges.empty()) {
  RCLCPP_INFO(
    get_logger(),
    "highway_node_ranges is empty — in_highway_zone will always be false. "
    "highway_mode은 표지판 감지에만 의존합니다.");
} else {
  std::ostringstream oss;
  for (const auto& r : tcfg.highway_node_ranges) {
    oss << "[" << r.first << "," << r.second << "] ";
  }
  RCLCPP_INFO(get_logger(), "highway_node_ranges: %s", oss.str().c_str());
}
```

`parse_node_ranges`는 기존 헬퍼 그대로 사용.

### 4.2 `sim_lane_change.yaml` — 파라미터 추가

```yaml
global_planning_node:
  ros__parameters:
    zone_window_size: 80
    zone_jump_max: 80
    zone_reacquire_dist_threshold: 1.0
    lane_change_node_ranges:
      "151 163 165 176 305 316 319 330 ..."
    highway_node_ranges:                     # ← 추가
      "<사용자가 알고 있는 highway node ID 쌍들>"
```

`lab_lane_change.yaml` 같은 실차용 YAML이 있으면 동일하게 추가.

### 4.3 `obstacle_roi_filter/config.py` — 토픽 이름 추가

[config.py:43](../../src/perception_2/scripts/obstacle_roi_filter/config.py#L43) 부근에:

```python
@dataclass
class Config:
    ...
    lane_change_zone_bool_topic: str = "/in_lane_change_zone"
    highway_zone_bool_topic: str = "/in_highway_zone"     # ← 추가
    ...
```

ROS 파라미터로 override 가능하게 등록도 같이.

### 4.4 `obstacle_roi_filter.py` — 구독 추가

[obstacle_roi_filter.py:235](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L235) 부근:

```python
self._zone_sub = self.create_subscription(
    Bool, self.cfg.lane_change_zone_bool_topic,
    self._on_lane_change_zone, qos_default)

self._hw_zone_sub = self.create_subscription(            # ← 추가
    Bool, self.cfg.highway_zone_bool_topic,
    self._on_highway_zone, qos_default)
```

콜백 추가:

```python
def _on_highway_zone(self, msg: Bool) -> None:
    self._latest_in_highway_zone = bool(msg.data)
    self._latest_highway_zone_valid = True
```

`_latest_in_highway_zone`, `_latest_highway_zone_valid` 멤버 초기화 (생성자):

```python
self._latest_in_highway_zone = False
self._latest_highway_zone_valid = False
```

state로 전달 — 기존 `_path_lane_change_zone_status` 패턴 따라 구현. evaluate 호출 시:

```python
self.state.set_path_highway_zone(
    in_highway_zone=self._latest_in_highway_zone,
    valid=self._latest_highway_zone_valid)
```

### 4.5 `state_tracker.py` — 핵심 로직

#### 4.5.1 새 필드

[state_tracker.py:89](../../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L89) 부근:

```python
@dataclass
class TrackerState:
    ...
    path_in_lane_change_zone: bool = False
    path_in_highway_zone: bool = False           # ← 추가
    path_highway_zone_valid: bool = False        # ← 추가
    _highway_zone_was_active: bool = False       # ← 추가 (rising/falling edge 감지용)
    ...
```

#### 4.5.2 setter 메서드

[state_tracker.py:146](../../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L146) 패턴 따라:

```python
def set_path_highway_zone(
    self, *, in_highway_zone: bool, valid: bool
) -> None:
    st = self.state
    st.path_in_highway_zone = bool(in_highway_zone)
    st.path_highway_zone_valid = bool(valid)
```

#### 4.5.3 highway_mode 결정 로직 변경

[state_tracker.py:360-365](../../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L360-L365) 변경:

```python
# 기존
if hits.highway_enter_hit:
    st.highway_mode = True
    self._set_mission_event(3, now_ns, cfg)
if hits.highway_exit_hit:
    st.highway_mode = False
    self._set_mission_event(4, now_ns, cfg)

# 변경 후
zone_active = st.path_highway_zone_valid and st.path_in_highway_zone
zone_rising = zone_active and not st._highway_zone_was_active
zone_falling = (not zone_active) and st._highway_zone_was_active

# ON 조건: 표지판 감지 OR zone 진입(rising edge)
if hits.highway_enter_hit or zone_rising:
    if not st.highway_mode:
        st.highway_mode = True
        self._set_mission_event(3, now_ns, cfg)

# OFF 조건: 표지판 감지 OR zone 이탈(falling edge)
if hits.highway_exit_hit or zone_falling:
    if st.highway_mode:
        st.highway_mode = False
        self._set_mission_event(4, now_ns, cfg)

st._highway_zone_was_active = zone_active
```

**Edge 기반**이 핵심:
- zone에 처음 들어가는 순간(rising) → ON
- zone에서 처음 나가는 순간(falling) → OFF
- zone 안/밖에서 머무는 동안에는 표지판만 ON/OFF 결정
- 표지판이 zone보다 먼저 잡혀도 동작 유지 (둘이 OR)

`zone_valid=false` (zone 정보 없을 때)는 `zone_active=false`라 zone 기반 전환은 발생 안 함 → 표지판 단독 동작 (현재와 동일).

### 4.6 launch 파일

토픽 이름이 표준이므로 launch 코드 변경은 필요 없음. 코멘트만 업데이트:

```python
# /in_lane_change_zone   ← obstacle_roi_filter 구독 (zone gate)
#                          global_planning이 발행 (PathProgressTracker)
# /in_highway_zone       ← obstacle_roi_filter 구독 (highway_mode auto-toggle)
#                          global_planning이 발행 (PathProgressTracker)
```

## 5. 전환 시나리오 (의도된 동작)

### 시나리오 A — 표지판 + zone 모두 정상

```
path  : ─── normal ───[─── highway zone ───]─── normal ───
표지판: enter sign 감지(zone 진입 직전) → exit sign 감지(zone 이탈 직전)
결과  : 표지판이 먼저 트리거 (빠른 반응), zone은 표지판이 못 잡혀도 보장하는 안전망
```

### 시나리오 B — exit 표지판 못 잡음

```
path  : ─── normal ───[─── highway zone ───]─── normal ───
표지판: enter sign 감지        ✗ (못 잡음)
결과  : enter는 표지판으로 ON, exit는 zone falling edge로 자동 OFF ✓
```

### 시나리오 C — 두 표지판 모두 못 잡음

```
표지판: ✗                  ✗
결과  : zone rising edge에서 ON, zone falling edge에서 OFF ✓
```

### 시나리오 D — zone 미설정 (`highway_node_ranges`가 빈 문자열)

```
zone_active = false 항상
결과  : 현재와 100% 동일 (표지판 단독)
```

### 시나리오 E — global_pose 일시 노이즈

```
zone 흔들림: nearest path index 불안정 가능
대응  : PathProgressTracker가 이미 jump_max=80, reacquire_dist_threshold=1.0으로 보호
       sliding window 기반 nearest 검색이라 잠깐의 노이즈에 robust
```

## 6. 엣지 케이스

| 상황 | 동작 |
|---|---|
| `highway_node_ranges` 빈 문자열 | zone always false → 현재 동작 동일 (표지판 only) |
| 차량이 highway zone에서 path 벗어남 (replan 등) | nearest path index가 zone 밖이면 falling edge → OFF |
| zone 안에서 잠시 path 이탈 후 복귀 | jump_max 가드로 잠깐의 잘못된 매칭은 무시. 너무 멀어지면 reacquire 후 재매칭 |
| enter 표지판 잡혔는데 zone 밖 | 표지판 hit으로 ON. 이후 zone falling edge 발생 가능 — 이게 문제? <br>→ zone이 잘 정의되었다면 enter 표지판은 zone 진입 직전/직후에 보임. 잘못된 표지판 detection이면 false positive로 의도된 동작 |
| zone을 한 번 빠져나갔다가 다시 진입 | rising/falling edge 각각 동작 → 정상 |

## 7. 검증 방법

### 7.1 회귀 — zone 미설정

`highway_node_ranges: ""` (빈 문자열)로 두고 기존 rosbag 재생. `/yolo/detections_info`, `highway_mode` 동작이 변경 전과 동일한지 확인. **OFF 경로 안전성**.

### 7.2 핵심 — 표지판 차단

`highway_enter_class_ids: []`, `highway_exit_class_ids: []`로 비워서 표지판 감지를 의도적으로 끔. zone만으로 highway_mode가:
- 진입 시 ON 되는지
- 이탈 시 OFF 되는지

확인. 미션 이벤트 3/4 publish 타이밍도 같이 확인.

### 7.3 결합 — 표지판 + zone 둘 다

정상 표지판 감지 + zone 정의. 동작:
- enter 표지판이 먼저 잡히면 그 순간 ON, zone 진입 후에도 추가 트리거 없음
- exit 표지판 못 잡고 차량이 zone 끝까지 가면 zone falling edge로 OFF

`/in_highway_zone` Bool 토픽도 같이 echo 떠서 zone 상태 확인:
```bash
ros2 topic echo /in_highway_zone
```

### 7.4 노이즈 robust

차량 정지 상태에서 global_pose 노이즈로 인한 zone 깜빡임이 highway_mode에 영향을 주는지 확인. PathProgressTracker의 jump_max/reacquire 가드가 잡아주는지.

## 8. 단계별 적용 순서

1. **(1)** `global_planning.cpp` PathProgressTracker 확장 (Config 필드, on_pose 반환 변경, publisher, parse). 빌드.
2. **(1)** `sim_lane_change.yaml`에 `highway_node_ranges: ""` 빈 문자열로 일단 추가. 빌드/실행 → `/in_highway_zone` 토픽이 false로 publish 되는지 확인 (회귀 안전성 확인).
3. **(2)** `config.py`, `obstacle_roi_filter.py`에서 `/in_highway_zone` 구독, state 전달.
4. **(3)** `state_tracker.py`에서 highway_mode 로직 edge 기반으로 변경.
5. **(3)** `highway_node_ranges`에 실제 node ID 채워 넣고 검증 7.1~7.4 수행.
6. **(4)** 실차 검증.

각 단계 후 빌드 통과 + 회귀 OK를 기준으로 끊는다. 1~3까지는 동작 변화 없음 (zone 비어 있거나 미사용).

## 9. 도입하지 않은 옵션

| 옵션 | 도입 안 한 이유 |
|---|---|
| Path arc length (enter 후 N미터) | 트랙 변경 시 거리 하드코딩 필요. graphML SSOT 안 따름 |
| Global pose 직접 (특정 영역 polygon) | global_pose 노이즈 영향. CLAUDE.md 가이드 위반 |
| Zone 별 별도 파라미터 yaml 파일 | 현재 sim_lane_change.yaml에 zone 관련 모두 모여있음 — 같은 파일에 추가하는 게 일관성 |
| 다중 zone을 generic 자료구조로 통합 (map<name, ranges>) | 1차에서는 lane_change/highway 두 개라 단순 멤버로 충분. zone이 5개 넘어가면 그때 generic화 검토 |
| ROS 파라미터로 zone 활성화 flag (`enable_highway_zone`) | `highway_node_ranges` 비어있으면 자연스럽게 비활성. 추가 flag 불필요 |
| highway_mode rising에 표지판 hit cooldown | 표지판/zone 둘 다 같은 시점에 트리거되면 idempotent (`if not st.highway_mode`)이라 중복 이벤트 발생 안 함 |

## 10. 한 줄 요약

`PathProgressTracker`에 `highway_node_ranges` Config 필드 1개, `/in_highway_zone` Bool publisher 1개를 추가하고, `state_tracker.py`에서 표지판 hit과 zone rising/falling edge를 OR로 결합해 `highway_mode`를 결정한다. zone 정보는 graphML 기반이라 global_pose 노이즈에 강하고, `highway_node_ranges`가 비어있으면 현재 동작과 100% 동일하므로 단계적 도입이 안전하다.
