# Zone Bool 5개 → ZoneStates 단일 메시지 통합 계획

작성일: 2026-05-04
상태: 제안 (구현 전)
선행: [`pose_zone_event_plan.md`](pose_zone_event_plan.md) 의 5개 Bool 토픽 (`/in_lane_change_zone`, `/in_highway_zone`, `/in_tunnel_zone`, `/in_fog_zone`, `/in_ramp_zone`) 발행/구독 구현 완료 후. 본 문서는 그 후속으로 5개를 1개 커스텀 메시지로 통합하는 계획.

---

## 0. 한 줄 요약

`std_msgs/Bool` 5개 토픽을 `seame_msgs/ZoneStates` 1개 메시지로 묶는다. global_planning 은 매 pose 마다 5 zone 상태를 한 번에 publish 하고, obstacle_roi_filter 는 단일 콜백 안에서 lane_change/highway 게이트 + tunnel/fog/ramp rising-edge event 를 모두 처리. **외부 소비자 0** 확인 완료 (사용자 검증) 라 호환층 없이 완전 교체.

---

## 1. 배경

### 1.1 현 상태 (선행 작업 직후)

5개 독립 Bool 토픽:

| Topic | Publisher | 의미 | 소비 방식 |
|-------|-----------|------|---------|
| `/in_lane_change_zone` | global_planning | path node_id 기반 zone | obstacle_roi_filter 내부 *의사결정 게이트* (`_path_lane_change_zone_status` → state_tracker `path_in_lane_change_zone` → `_lane_change_trigger_ready`) |
| `/in_highway_zone` (2026-04-30) | global_planning | 동일 | 의사결정 게이트 + state_tracker `_highway_zone_was_active` 의 rising/falling edge 로 `highway_mode` 자동 ON/OFF |
| `/in_tunnel_zone` (2026-05-04) | global_planning | 동일 | obstacle_roi_filter rising edge 1회 → `/obstacle_roi/event_xy` `"TUNNEL,x,y"` (publish-only relay) |
| `/in_fog_zone` | 동일 | 동일 | 동일 (FOG) |
| `/in_ramp_zone` | 동일 | 동일 | 동일 (RAMP) |

### 1.2 통합 동기 (사용자 합의 정리)

**부하 이득은 사실상 없음** — ROS2 Bool 토픽 5개의 callback overhead 는 μs 단위. Jetson 에서도 측정 차이 없음. 진짜 이득:

1. **코드 가독성**: publisher 5번 / subscriber 5번 / 콜백 5번 → 각 1번. timeout 변수도 5쌍 → 1쌍
2. **Atomicity**: 한 시점의 5 zone 상태가 한 메시지에 묶여 일관성 보장. 현재는 5개가 따로 도착해 timing 어긋남 가능성 (실측 영향은 거의 없으나 의미상 더 깔끔)
3. **확장성**: 향후 zone 추가 시 `.msg` 필드만 추가 (pub/sub/timeout 새로 만들 필요 없음)
4. **단일 timestamp**: `header.stamp` 로 zone 판정 시각 명확. 5개 토픽 시 each Bool 의 last_ns 따로 관리하던 것 단일화

### 1.3 외부 소비자 검증 (선행 확인)

`/in_lane_change_zone`, `/in_highway_zone` 의 외부 구독자 grep 결과 **obstacle_roi_filter 단독**. `obstacle_path_patcher.yaml` 에 `in_lane_change_zone_topic` 키가 남아 있지만 [global_planning.cpp:515](../../src/planning/src/global_planning.cpp#L515) 코멘트대로 patcher 노드 자체가 제거됨 (1e6fdef "delete local_mode" 와 별개로 선행 정리). 따라서 호환 토픽 유지 불필요 — **완전 교체** 가능.

---

## 2. 설계 결정

### D1. 메시지 형식: `seame_msgs/ZoneStates` (5 bool 필드 + Header)

| 옵션 | 장 | 단 | 결정 |
|------|----|----|------|
| **A. 커스텀 .msg (5 bool + Header)** | type-safe, 가독성 100%, header timestamp/frame_id, 향후 zone 추가 = 필드 추가 | seame_msgs 에 .msg 추가 + CMake 등록 | **선택** |
| B. `std_msgs/UInt8` bitmask | msg 정의 불필요, 1byte | 비트 마스킹 코드, 비트 의미가 코드/문서 의존, ros2 topic echo 가독성 떨어짐 | 거부 |
| C. 5개 Bool 유지 | 변경 0 | 위 §1.2 의 4가지 이득 모두 잃음 | 거부 (사용자 선택) |

`seame_msgs` 는 이미 `LongitudinalCommand`, `ObstacleState` 등 9개 .msg 를 운영 중이라 추가 비용 0.

### D2. 메시지 이름: `ZoneStates`

| 후보 | 평가 |
|------|------|
| **`ZoneStates`** | 복수형으로 "현재 5 zone 의 모든 상태" 의미가 직관적. **선택** |
| `ZoneState` | 단수형은 "단일 zone 의 state" 로 오해 가능 |
| `PathZones` | path 기반 정보임을 강조하지만 "zones" 보다 길고 일반적이지 않음 |
| `ZoneFlags` | "flag" 가 어떤 컨벤션을 따르는지 모호 |

### D3. 토픽 이름: `/zone_states`

| 후보 | 평가 |
|------|------|
| **`/zone_states`** | 메시지 이름과 일치, 가장 직관적. **선택** |
| `/zones` | 짧지만 무엇의 zones 인지 모호 |
| `/global_planning/zones` | 발행 노드 네임스페이스를 prefix — 다른 토픽들 (`/in_lane_change_zone` 등) 도 root 였으므로 일관성 없음 |
| `/path/zones` | path 컨텍스트 강조 가능 — 단 `/global_path` 등 다른 path 토픽과 prefix 일치성 약함 |

### D4. Header 포함 여부: 포함

```
std_msgs/Header header
```

이유:
- timestamp: 5개 zone 이 한 시점 평가됨을 명시. obstacle_roi_filter 의 stale/freshness 검사에 `header.stamp` 사용 가능 (현재 5 last_ns 따로 관리하던 것 단일화 + 타임스탬프 정확도 향상 — `now()` 가 아니라 pose 처리 시각 기준)
- frame_id: zone 판정의 base frame (실제로는 unused 가능성 높지만 거의 비용 0). default `"map"`

비용은 sizeof(Header) ≈ 16 byte. 무시.

### D5. 5개 Bool topic 폐기 vs 유지: 완전 폐기

외부 소비자 0 확인됨. 호환층 둘 이유 없음.

- global_planning: 5 publisher 코드/멤버 모두 제거. ZoneStates publisher 1개로 교체.
- obstacle_roi_filter: 5 subscriber/콜백/timeout 멤버 모두 제거. ZoneStates 1개 콜백으로 교체.
- yaml: 5개 zone bool topic key 모두 제거 (config.py dataclass 에서 5 필드 → 1 필드). `obstacle_path_patcher.yaml` 의 deprecated `in_lane_change_zone_topic` 키도 같이 정리.

### D6. 콜백 구조: 단일 콜백에서 lane_change/highway 게이트 + tunnel/fog/ramp rising edge 모두 처리

```python
def _zone_states_cb(self, msg: ZoneStates):
    now_ns = self.get_clock().now().nanoseconds
    self._latest_zone_states = msg
    self._last_zone_states_ns = now_ns
    # tunnel/fog/ramp rising edge 검출 — 메시지 안에서 직접
    self._eval_zone_event("TUNNEL", msg.in_tunnel_zone, now_ns)
    self._eval_zone_event("FOG",    msg.in_fog_zone,    now_ns)
    self._eval_zone_event("RAMP",   msg.in_ramp_zone,   now_ns)
```

lane_change/highway 는 detection 콜백에서 `_path_lane_change_zone_status` / `_path_highway_zone_status` 가 최신 메시지를 읽어 `(value, valid)` 반환 (현재 패턴 그대로, source 만 단일화).

### D7. min_gap 안전망 정책: 그대로 유지

`zone_event_min_gap_sec` (default 2.0s) 는 tunnel/fog/ramp 의 rising edge chattering 차단 용도. lane_change/highway 와 무관. 메시지 통합과 별개로 그대로 유지.

### D8. 변경 안 하는 것

- ❌ PathProgressTracker 의 `ZoneResult` / `on_pose()` 멤버십 검사 로직 — 결과 사용처(publisher)만 변경
- ❌ state_tracker.py 의 `path_in_lane_change_zone`, `path_in_highway_zone` 필드 + `set_path_lane_change_zone`, `set_path_highway_zone` setter — 인터페이스 동일, 호출하는 source 만 단일 ZoneStates 로 변경
- ❌ `/obstacle_roi/event_xy` 발행 형식, cooldown, `_zone_event_was_active` / `_zone_event_last_pub_ns` 4개 dict — 그대로
- ❌ yaml `*_node_ranges` 파라미터 (global_planning) — 그대로

---

## 3. 메시지 정의

### 3.1 `.msg` 내용

```
# seame_msgs/msg/ZoneStates.msg
# 차량 nearest path index 의 node_id 가 어느 zone 의 node_ranges 에
# 속하는지를 동시에 알리는 통합 메시지. global_planning 의
# PathProgressTracker.on_pose() 가 평가, 매 /global_pose 처리 시 발행.

std_msgs/Header header

# Zone 멤버십 (true = 현재 차량 nearest node_id 가 해당 zone 의
# node_ranges 안). publisher 가 항상 5개 모두 채워서 발행.
bool in_lane_change_zone
bool in_highway_zone
bool in_tunnel_zone
bool in_fog_zone
bool in_ramp_zone
```

### 3.2 메시지 사용 패턴

- 발행 빈도: `/global_pose` callback rate (~30 Hz)
- header.stamp: pose 메시지의 stamp 또는 publish 시각 (D4 참조)
- header.frame_id: `"map"` (default)
- atomicity: 5 필드는 같은 pose evaluation 의 결과로 일관성 보장

---

## 4. 코드 변경 (파일별)

### 4.1 [src/msg/CMakeLists.txt](../../src/msg/CMakeLists.txt) — 메시지 등록

```cmake
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LongitudinalCommand.msg"
  "msg/LateralCommand.msg"
  "msg/StableCenterlineMeta.msg"
  "msg/ObstacleState.msg"
  "msg/ObstacleStateArray.msg"
  "msg/LaneRejoinAnchor.msg"
  "msg/ControlLookaheadState.msg"
  "msg/TrackedObject.msg"
  "msg/TrackedObjectArray.msg"
  "msg/ZoneStates.msg"            # 추가
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)
```

`std_msgs` 는 이미 DEPENDENCIES 에 있음 (Header 사용). 신규 의존성 0.

### 4.2 [src/msg/msg/ZoneStates.msg](../../src/msg/msg/) — 신규 파일

§3.1 내용 그대로.

### 4.3 [src/planning/src/global_planning.cpp](../../src/planning/src/global_planning.cpp)

#### (a) include 추가

```cpp
#include "seame_msgs/msg/zone_states.hpp"
```

기존 `seame_msgs/msg/obstacle_state.hpp` 옆에 추가.

#### (b) Publisher 멤버 5개 → 1개

**변경 전** ([global_planning.cpp:3649-3656](../../src/planning/src/global_planning.cpp#L3649-L3656)):
```cpp
rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr in_lane_change_zone_pub_;
rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr in_highway_zone_pub_;
rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr in_tunnel_zone_pub_;
rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr in_fog_zone_pub_;
rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr in_ramp_zone_pub_;
```

**변경 후**:
```cpp
rclcpp::Publisher<seame_msgs::msg::ZoneStates>::SharedPtr zone_states_pub_;
```

#### (c) Publisher 생성 5개 → 1개

**변경 전** ([global_planning.cpp:483-491](../../src/planning/src/global_planning.cpp#L483-L491)):
```cpp
in_lane_change_zone_pub_ = create_publisher<std_msgs::msg::Bool>(
  "/in_lane_change_zone", rclcpp::QoS(10));
// ... 4개 더 ...
```

**변경 후**:
```cpp
zone_states_pub_ = create_publisher<seame_msgs::msg::ZoneStates>(
  "/zone_states", rclcpp::QoS(10));
```

#### (d) pose callback publish 부분 통합

**변경 전** ([global_planning.cpp:3186-3210](../../src/planning/src/global_planning.cpp#L3186-L3210) 부근):
```cpp
if (!path_progress_tracker_.empty()) {
  const auto res = path_progress_tracker_.on_pose(...);
  in_lane_change_zone_ = res.in_lane_change_zone;
  // ... 캐시 4개 더 ...
  std_msgs::msg::Bool zone_msg;
  zone_msg.data = res.in_lane_change_zone;
  in_lane_change_zone_pub_->publish(zone_msg);
  // ... 4개 publish 더 ...
}
```

**변경 후**:
```cpp
if (!path_progress_tracker_.empty()) {
  const auto res = path_progress_tracker_.on_pose(
    msg->pose.position.x, msg->pose.position.y);
  in_lane_change_zone_ = res.in_lane_change_zone;
  in_highway_zone_     = res.in_highway_zone;
  in_tunnel_zone_      = res.in_tunnel_zone;
  in_fog_zone_         = res.in_fog_zone;
  in_ramp_zone_        = res.in_ramp_zone;

  seame_msgs::msg::ZoneStates zs;
  zs.header.stamp = msg->header.stamp;        // pose 의 stamp 그대로 사용
  zs.header.frame_id = "map";
  zs.in_lane_change_zone = res.in_lane_change_zone;
  zs.in_highway_zone     = res.in_highway_zone;
  zs.in_tunnel_zone      = res.in_tunnel_zone;
  zs.in_fog_zone         = res.in_fog_zone;
  zs.in_ramp_zone        = res.in_ramp_zone;
  zone_states_pub_->publish(zs);
}
```

내부 캐시 멤버 (`in_*_zone_`) 5개는 그대로 유지 — global_planning 내부에서 patch 게이트 등으로 사용 ([global_planning.cpp:2791](../../src/planning/src/global_planning.cpp#L2791)).

#### (e) RCLCPP_INFO 메시지 정리

[global_planning.cpp:633](../../src/planning/src/global_planning.cpp#L633) 부근 "Publish: /in_lane_change_zone" 로깅을 `/zone_states` 로 변경.

### 4.4 [src/perception_2/scripts/obstacle_roi_filter/config.py](../../src/perception_2/scripts/obstacle_roi_filter/config.py)

#### (a) dataclass 5 필드 → 1 필드

**제거**:
```python
lane_change_zone_bool_topic: str = "/in_lane_change_zone"
lane_change_zone_bool_timeout_sec: float = 0.5
highway_zone_bool_topic: str = "/in_highway_zone"
highway_zone_bool_timeout_sec: float = 0.5
tunnel_zone_bool_topic: str = "/in_tunnel_zone"
tunnel_zone_bool_timeout_sec: float = 0.5
fog_zone_bool_topic: str = "/in_fog_zone"
fog_zone_bool_timeout_sec: float = 0.5
ramp_zone_bool_topic: str = "/in_ramp_zone"
ramp_zone_bool_timeout_sec: float = 0.5
```

**추가**:
```python
zone_states_topic: str = "/zone_states"
zone_states_timeout_sec: float = 0.5
```

`zone_event_min_gap_sec` 는 그대로 유지.

#### (b) `load_config()` 의 build 부분 동일하게 5쌍 → 1쌍 교체

### 4.5 [src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py)

#### (a) import 추가

```python
from seame_msgs.msg import ZoneStates
```

#### (b) 상태 멤버 정리 (`__init__`)

**제거**:
```python
self._lane_change_zone_bool = None
self._last_lane_change_zone_bool_ns = 0
self._highway_zone_bool = None
self._last_highway_zone_bool_ns = 0
self._zone_bool = {"TUNNEL": None, "FOG": None, "RAMP": None}
self._zone_bool_ns = {"TUNNEL": 0, "FOG": 0, "RAMP": 0}
```

**추가**:
```python
self._latest_zone_states = None        # ZoneStates msg 캐시
self._last_zone_states_ns = 0
```

`_zone_event_was_active`, `_zone_event_last_pub_ns` (rising edge 검출 + min_gap 안전망) 는 그대로 유지.

#### (c) 구독자 정리

**제거** (5 → 0):
- 5개의 `create_subscription(Bool, ...)` 블록 (lane_change_zone_bool_topic, highway, tunnel, fog, ramp)

**추가** (1):
```python
zone_states_topic = str(self.cfg.zone_states_topic).strip()
if zone_states_topic:
    self.create_subscription(
        ZoneStates,
        zone_states_topic,
        self._zone_states_cb,
        10,
    )
    self.get_logger().info(
        f"Zone states subscribe: {zone_states_topic}"
    )
```

빈 문자열이면 구독 skip → 모든 zone 게이트/event 비활성. (테스트 / dry-run 용도)

#### (d) 콜백 + 헬퍼 통합

**제거**:
- `_lane_change_zone_bool_cb`, `_highway_zone_bool_cb` (간단한 setter 였음)
- `_zone_event_bool_cb` (람다 binding 용)

**추가**:
```python
def _zone_states_cb(self, msg: ZoneStates):
    now_ns = self.get_clock().now().nanoseconds
    self._latest_zone_states = msg
    self._last_zone_states_ns = now_ns
    # tunnel/fog/ramp rising edge 검출 — Bool 5개를 따로 받던 시절과 달리
    # 한 메시지로 들어와 atomicity 보장.
    self._eval_zone_event_in_msg("TUNNEL", msg.in_tunnel_zone, now_ns)
    self._eval_zone_event_in_msg("FOG",    msg.in_fog_zone,    now_ns)
    self._eval_zone_event_in_msg("RAMP",   msg.in_ramp_zone,   now_ns)
```

**`_eval_zone_event_in_msg`**: 기존 `_eval_zone_event` 와 동일 로직이지만 입력이 (zone_name, value) pair (개별 status 검사 불필요 — 메시지 단위 valid 검사는 `_zone_states_status` 가 함):
```python
def _eval_zone_event_in_msg(self, zone_name: str, is_active: bool, now_ns: int):
    was = self._zone_event_was_active[zone_name]
    if is_active and not was:
        min_gap_ns = int(max(0.0, self.cfg.zone_event_min_gap_sec) * 1e9)
        last_pub = self._zone_event_last_pub_ns[zone_name]
        if last_pub == 0 or (now_ns - last_pub) >= min_gap_ns:
            self._publish_zone_event(zone_name, now_ns)
    self._zone_event_was_active[zone_name] = is_active
```

**`_zone_states_status(now_ns) -> (msg_or_none, valid)`** — 단일 timeout 검사:
```python
def _zone_states_status(self, now_ns: int) -> tuple[bool, bool]:
    """미수신/stale 여부 + 최신 메시지 반환 헬퍼."""
    timeout_sec = float(self.cfg.zone_states_timeout_sec)
    if self._last_zone_states_ns <= 0 or self._latest_zone_states is None:
        return None, False
    if timeout_sec > 0.0 and (now_ns - self._last_zone_states_ns) > int(timeout_sec * 1e9):
        return None, False
    return self._latest_zone_states, True
```

#### (e) `_path_lane_change_zone_status`, `_path_highway_zone_status` 변경

**변경 전** (각자의 last_ns/value 사용):
```python
def _path_lane_change_zone_status(self, now_ns: int) -> tuple[bool, bool]:
    bool_timeout_sec = float(self.cfg.lane_change_zone_bool_timeout_sec)
    if self._last_lane_change_zone_bool_ns <= 0:
        return False, False
    age_ns = now_ns - self._last_lane_change_zone_bool_ns
    if bool_timeout_sec > 0.0 and age_ns > int(bool_timeout_sec * 1e9):
        return False, False
    return bool(self._lane_change_zone_bool), True
```

**변경 후** (단일 source):
```python
def _path_lane_change_zone_status(self, now_ns: int) -> tuple[bool, bool]:
    msg, valid = self._zone_states_status(now_ns)
    if not valid:
        return False, False
    return bool(msg.in_lane_change_zone), True

def _path_highway_zone_status(self, now_ns: int) -> tuple[bool, bool]:
    msg, valid = self._zone_states_status(now_ns)
    if not valid:
        return False, False
    return bool(msg.in_highway_zone), True
```

**API 호환**: 호출 측 ([obstacle_roi_filter.py:2134-2138](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L2134-L2138), [obstacle_roi_filter.py:2454-2463](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L2454-L2463)) 는 무변경. state_tracker 의 `set_path_lane_change_zone(in_lane_change_zone=..., valid=...)` / `set_path_highway_zone(...)` 도 무변경.

#### (f) `_publish_zone_event` 무변경

`/obstacle_roi/event_xy` 에 `"TUNNEL,x,y"` String 발행하는 본체는 그대로. `_zone_event_was_active`, `_zone_event_last_pub_ns` dict 도 그대로 (zone_name 키 → rising edge 추적).

### 4.6 [src/perception_2/scripts/obstacle_roi_filter/state_tracker.py](../../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py)

**무변경**. [state_tracker.py:380-394](../../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L380-L394) 의 highway_zone 분기는 `path_in_highway_zone` / `path_highway_zone_valid` 필드를 읽음. 이 필드는 obstacle_roi_filter 의 `set_path_highway_zone` 으로 채워지고, 그 source 만 ZoneStates 로 바뀜. state_tracker 입장에서는 source 가 무엇이든 무관.

### 4.7 yaml 정리

#### (a) [src/perception_2/params/obstacle_roi_filter.yaml](../../src/perception_2/params/obstacle_roi_filter.yaml) / [_sim.yaml](../../src/perception_2/params/obstacle_roi_filter_sim.yaml)

기존 yaml 에 `lane_change_zone_bool_topic`, `lane_change_zone_bool_timeout_sec` 만 명시돼 있음 — 둘 다 제거 (config dataclass default `/zone_states` 사용). 명시적 override 가 필요하면 `zone_states_topic` 추가.

#### (b) [src/Params/obstacle_path_patcher.yaml](../../src/Params/obstacle_path_patcher.yaml) — deprecated 키 정리 (선택)

[obstacle_path_patcher.yaml:51-52](../../src/Params/obstacle_path_patcher.yaml#L51-L52) 의 `in_lane_change_zone_topic` 키는 patcher 노드 자체가 제거된 후 잔존. 본 PR 에서 같이 정리하거나 별도 cleanup PR 로 분리. **제안: 같이 정리** (본 PR 에서 `/in_*_zone` Bool 토픽이 모두 사라지므로 일관성 차원).

---

## 5. 토픽 계약 변경

### Before (현 상태, 5개)
```
global_planning  ──▶  /in_lane_change_zone  (std_msgs/Bool)
                  ──▶  /in_highway_zone      (std_msgs/Bool)
                  ──▶  /in_tunnel_zone       (std_msgs/Bool)
                  ──▶  /in_fog_zone          (std_msgs/Bool)
                  ──▶  /in_ramp_zone         (std_msgs/Bool)
                          ▲▲▲▲▲
                          obstacle_roi_filter (5 subscriber, 5 콜백, 5 timeout)
```

### After (1개)
```
global_planning  ──▶  /zone_states  (seame_msgs/ZoneStates)
                          ▲
                          obstacle_roi_filter (1 subscriber, 1 콜백, 1 timeout)
                          → in_lane_change_zone / in_highway_zone: 의사결정 게이트
                          → in_tunnel_zone / in_fog_zone / in_ramp_zone:
                            rising edge → /obstacle_roi/event_xy 1회 String
```

### 변경되지 않는 것
- `/obstacle_roi/event_xy` (String, "<class>,<x>,<y>") 형식, class 이름, cooldown — 그대로
- `/global_path`, `/control_path`, `/global_planning/start_goal` — 무관

---

## 6. 검증 계획

### 6.1 빌드 검증

```bash
colcon build --packages-select seame_msgs --symlink-install
colcon build --packages-select planning perception_2 --symlink-install
```

확인:
- `seame_msgs/ZoneStates.hpp` (C++) / `seame_msgs.msg.ZoneStates` (Python) 둘 다 정상 생성
- planning 의 include 정상 (`seame_msgs/msg/zone_states.hpp`)
- perception_2 의 import 정상 (`from seame_msgs.msg import ZoneStates`)

### 6.2 단위 / 통합 (sim)

1. **dry-run** (zone yaml 모두 빈 값): `/zone_states` 가 5 필드 모두 false 로 ~30Hz 발행. obstacle_roi_filter 가 이전과 동일 동작 (lane_change/highway 게이트 동작, tunnel/fog/ramp event 0건).
2. **sim_lane_change.yaml 채워진 상태** (`tunnel_node_ranges: "155 160 169 173"` 등): sim 띄워서:
   - `ros2 topic echo /zone_states` — 5 zone bool 한 번에 보임, atomicity 확인
   - `ros2 topic echo /obstacle_roi/event_xy --filter "data.startswith('TUNNEL')"` — 진입 시 1회만
   - 차량이 lane_change 안에서 lane change trigger 정상 (highway_zone 도 동일)
3. **회귀** — 다음이 모두 정상 유지:
   - lane_change 진입 → patch 생성 → 회피 (in-process patch flow)
   - highway 표지판 감지 + zone 진입 둘 다에서 highway_mode rising/falling
   - 표지판 / 보행자 / crosswalk 등 기존 `/obstacle_roi/event_xy` 이벤트
4. **stale 시나리오**: global_planning 중지 → obstacle_roi_filter 의 `_zone_states_status` 가 `(None, False)` 반환 → `_path_lane_change_zone_status` / `_path_highway_zone_status` 가 `(False, False)` 반환 → 안전 측 동작 (zone 밖 가정). 기존 5 timeout 패턴과 동일한 안전성.

### 6.3 ros2 topic info 비교

**Before**: `ros2 topic list | grep zone` → 5줄  
**After**: 1줄 (`/zone_states`)

### 6.4 message echo 가독성

```bash
ros2 topic echo /zone_states
# header:
#   stamp: { sec: 1234567890, nanosec: ... }
#   frame_id: "map"
# in_lane_change_zone: false
# in_highway_zone: false
# in_tunnel_zone: true
# in_fog_zone: false
# in_ramp_zone: false
```

→ 한 번에 5 zone 상태 + timestamp 확인 가능 (현재는 토픽 5번 echo 해야).

---

## 7. 위험 요소

| 위험 | 영향 | 완화 |
|------|------|------|
| seame_msgs 빌드 실패 (CMake / Header.msg dependency) | planning/perception_2 빌드도 연쇄 실패 | T1 단계에서 seame_msgs 단독 빌드부터 검증. CMakeLists 추가는 줄 1개라 risk 낮음 |
| ros2 generated 헤더 import 실패 (typo) | 컴파일/런타임 에러 | C++: `#include "seame_msgs/msg/zone_states.hpp"`, Python: `from seame_msgs.msg import ZoneStates`. 표준 패턴 따라가면 OK |
| obstacle_path_patcher.yaml 의 deprecated 키를 다른 곳에서 참조하고 있다면 | 영향 0 (patcher 노드 자체 제거됨) | 그래도 yaml 정리 PR 에서 grep 로 마지막 확인 |
| global_planning 중 중간 상태로 빌드 (publisher 5→1 와 obstacle_roi_filter 5→1 사이 시간차) | 한쪽만 신 토픽 사용 시 통신 단절 → lane_change/highway 게이트 false 유지 → 안전 측 동작 (조용히 zone 밖 처리) | 동시 PR 로 머지. 시간차 빌드 안 함 |
| 기존 5 yaml override 가 사용자 환경에 박혀 있으면 declare 안 됐다고 ROS2 가 warn | 기능 영향 0 (declare 안 한 키는 그냥 무시) | yaml 정리 단계에서 같이 제거. WARN 로그 무시해도 OK |
| state_tracker.py 의 `_highway_zone_was_active` rising/falling edge 가 메시지 단위로 들어와 동작 변화 | 기존 5 Bool 가 따로 도착해 race 가능했던 게 atomic 으로 해결. 동작 더 좋아짐 (regression 아님) | sim 회귀 검증 (§6.2 #3) 으로 확인 |
| `header.stamp` 를 obstacle_roi_filter 가 사용 안 함 (현재 `now()` 기준으로 last_ns 측정) | 메시지 단위 freshness 검사가 publish 시각 vs 수신 시각 간 격차 무시 | 본 계획 v1 에서는 수신 시각 (`get_clock().now().nanoseconds`) 기준으로 검사 — 기존 패턴 그대로. header.stamp 활용은 향후 확장 |

---

## 8. 작업 분해

각 단계 끝에 빌드 + sim smoke. 한 PR 로 머지 (시간차 회귀 방지, §7).

1. **T1 — 메시지 정의**:
   - `src/msg/msg/ZoneStates.msg` 생성 (§3.1)
   - `src/msg/CMakeLists.txt` 에 등록 (§4.1)
   - `colcon build --packages-select seame_msgs` 로 단독 빌드 검증
   - `ros2 interface show seame_msgs/msg/ZoneStates` 로 정상 생성 확인
2. **T2 — global_planning 발행 측 교체**:
   - include 추가, publisher 멤버/생성 5→1, pose callback publish 통합 (§4.3)
   - `colcon build --packages-select planning`
   - sim 띄워 `ros2 topic echo /zone_states` 확인 (`/in_*_zone` 토픽은 사라짐)
3. **T3 — obstacle_roi_filter 구독 측 교체**:
   - config.py dataclass 5쌍→1쌍 (§4.4)
   - obstacle_roi_filter.py: import, 상태 멤버, 구독자, 콜백, status 헬퍼 모두 통합 (§4.5)
   - `colcon build --packages-select perception_2`
   - Python syntax 검증 (`python3 -c "import ast; ast.parse(...)"`)
4. **T4 — sim 회귀 검증** (§6.2):
   - dry-run (yaml 빈 값) → 기존 동작 무변경 확인
   - sim_lane_change.yaml 채운 상태 → tunnel/fog/ramp event + lane_change/highway 게이트 모두 정상
5. **T5 — yaml 정리** (§4.7):
   - obstacle_roi_filter.yaml / _sim.yaml 의 deprecated lane_change_zone_bool_* 키 제거
   - obstacle_path_patcher.yaml 의 in_lane_change_zone_topic 키 제거 (patcher 노드 이미 제거됨)
6. **T6 — 리뷰 문서 갱신** ([global_planning_review.md](global_planning_review.md), [obstacle_roi_filter_review.md](obstacle_roi_filter_review.md), [pose_zone_event_plan.md](pose_zone_event_plan.md)):
   - 변경 이력에 2026-05-04 후속 entry "ZoneStates 통합" 추가
   - 토픽 그래프 / 파라미터 표 / 멤버 변수 / 콜백 섹션 update
7. **T7 — 실차 검증** (lab):
   - lab graphml 의 tunnel/fog/ramp node ID 채워진 상태에서 수동 주행
   - `ros2 topic echo /zone_states` 으로 진입/이탈 시점 확인
   - 반대 차선 false 유지 (node_id 방식 유지로 자동 보장)

---

## 9. 토픽 계약 + 코드 영향 한 눈에

### 신규
- 메시지 `seame_msgs/ZoneStates` (5 bool + Header)
- 토픽 `/zone_states` (`seame_msgs/ZoneStates`, ~30Hz)
- yaml 키 `zone_states_topic`, `zone_states_timeout_sec`
- 헬퍼 `_zone_states_cb`, `_zone_states_status`, `_eval_zone_event_in_msg`

### 제거
- 토픽 5개: `/in_lane_change_zone`, `/in_highway_zone`, `/in_tunnel_zone`, `/in_fog_zone`, `/in_ramp_zone`
- yaml 키 10개 (5 topic + 5 timeout): `lane_change_zone_bool_topic` … `ramp_zone_bool_timeout_sec`
- global_planning publisher 멤버 5개: `in_*_zone_pub_`
- obstacle_roi_filter 멤버 8개: `_lane_change_zone_bool`, `_last_lane_change_zone_bool_ns`, `_highway_zone_bool`, `_last_highway_zone_bool_ns`, `_zone_bool` (dict), `_zone_bool_ns` (dict), 5개 zone bool callback
- obstacle_roi_filter 콜백 4개: `_lane_change_zone_bool_cb`, `_highway_zone_bool_cb`, `_zone_event_bool_cb` (lambda), `_zone_event_status`

### 그대로 유지
- `PathProgressTracker::on_pose()`, `ZoneResult`, yaml `*_node_ranges`
- `state_tracker.py` 의 highway_zone 분기, lane_change zone 게이트
- `/obstacle_roi/event_xy` String event ("TUNNEL,x,y" 등)
- `_zone_event_was_active`, `_zone_event_last_pub_ns` dict (rising edge 추적)
- `zone_event_min_gap_sec` (chattering 안전망)
- 외부 컨슈머: 0 (확인 완료)

---

## 10. 미해결 / 사용자 확인 필요

다음은 default 로 진행하되, 변경 의사 있으면 confirm:

1. **메시지 이름 `ZoneStates`** OK?
2. **토픽 이름 `/zone_states`** OK? (`/zones`, `/global_planning/zones` 등 선호하면 변경)
3. **header.stamp** 를 pose 메시지의 stamp 그대로 사용 (D4) OK? — 또는 `get_clock().now()` 로 publish 시각 박는 게 좋다면 변경. (현재 5 Bool 은 stamp 없어서 차이 없음)
4. **obstacle_path_patcher.yaml deprecated 키 정리** 본 PR 에 포함할지 — 같이 제거 권장 (§4.7-b)
5. **외부 컨슈머 추가 검증**: 본 계획은 grep 결과 "obstacle_roi_filter 단독" 기반. 사용자 손에 빌드되지 않은 외부 노드 / 별도 워크스페이스 / 모니터링 도구 (예: rqt_plot 의 5 토픽 구독) 가 있다면 그것도 마이그레이션 필요. 알려주시면 호환층 (5 Bool 도 같이 publish) 잠깐 두는 옵션 추가 가능
6. **min_gap default 2.0s** 그대로 유지 OK?

위 confirm 후 T1 부터 진행. 작업 시간 추정: T1~T5 빌드+검증 포함 ~30분, T6 문서 갱신 ~15분, T7 실차는 사용자 손.
