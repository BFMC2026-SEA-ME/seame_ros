# Tunnel/Fog/Ramp Zone Event 발행 계획 (node_id SSOT + rising-edge-once)

작성일: 2026-05-04
상태: **구현 완료**. 2026-05-04 후속 PR 에서 5 Bool 토픽 → `/zone_states` 통합 메시지로 마이그레이션 ([`zone_states_unify_plan.md`](zone_states_unify_plan.md)). 본 문서의 "Bool topic" 부분은 이제 `/zone_states` 의 5 bool 필드로 흡수됨. 의사결정 + rising edge 흐름은 동일.
선행 논의: 동일 파일 v1 (XY box 안) → 반대 차선 인접 + 좌표 재측정 비용으로 폐기.

## 0. 한 줄 요약

`global_planning.cpp` 의 `PathProgressTracker` 가 path node_id 범위로 **TUNNEL / FOG / RAMP** 진입을 판정해 `/in_tunnel_zone`, `/in_fog_zone`, `/in_ramp_zone` (Bool) 을 발행한다. `obstacle_roi_filter` 는 이 Bool 들을 구독하다가 **rising edge** 가 잡히면 현재 `pf_pose` 의 `(x, y)` 를 박아 `/obstacle_roi/event_xy` 에 `"TUNNEL,x,y"` 같은 String 을 **단 1회** 발행한다. 기존 `lane_change_zone` / `highway_zone` SSOT 패턴을 1:1 미러링.

---

## 1. 배경

### 1.1 사용자 조건 (확정)

| ID | 조건 |
|----|------|
| C1 | TUNNEL/FOG/RAMP 영역 모두 **반대 차선이 바로 옆**에 있음 → XY box 는 false positive 발생 → **node_id 방식** 필수 |
| C2 | 좌표 재측정 비용 회피 → 기존 graphml node_id 만 활용 |
| C3 | 소비자(다운스트림) 동작은 단순. 속도 제어 등 추가 동작 없음. **`/obstacle_roi/event_xy` 에 진입 알림이 들어가는 것이 곧 요구의 전부** |
| C4 | 이벤트는 **진입 시 1회만** 발행. 중복 발행 방지 |
| C5 | 발행 토픽은 기존 `/obstacle_roi/event_xy` (String, `"<CLASS>,<x>,<y>"`) 재사용 |
| C6 | 책임 경계: 발행 owner 는 `obstacle_roi_filter` (사용자 명시). 판정 owner 는 `global_planning` (highway_zone 과 동일 분리) |

### 1.2 기존 코드 (변경 없음 / 미러링 대상)

#### A. global_planning.cpp 의 PathProgressTracker

[src/planning/src/global_planning.cpp](../../src/planning/src/global_planning.cpp)

- 입력: cached global path points + cached node_ids + `/global_pose`
- 동작: nearest path index → node_id → 멤버십 검사
- 기존 출력:
  - `/in_lane_change_zone` (`std_msgs/Bool`)
  - `/in_highway_zone`     (`std_msgs/Bool`)
- 코드 위치:
  - [global_planning.cpp:317-436](../../src/planning/src/global_planning.cpp#L317-L436) — `PathProgressTracker`
  - [global_planning.cpp:328-332](../../src/planning/src/global_planning.cpp#L328-L332) — `ZoneResult` (확장 대상)
  - [global_planning.cpp:347-382](../../src/planning/src/global_planning.cpp#L347-L382) — `on_pose()` (확장 대상)
  - [global_planning.cpp:483-486](../../src/planning/src/global_planning.cpp#L483-L486) — Bool publisher 생성 (3개 추가 위치)
  - [global_planning.cpp:528-555](../../src/planning/src/global_planning.cpp#L528-L555) — yaml ranges declare/parse (3개 추가 위치)
  - [global_planning.cpp:3189-3196](../../src/planning/src/global_planning.cpp#L3189-L3196) — pose callback 의 publish (3개 추가 위치)
- yaml: [src/Params/lab_lane_change.yaml](../../src/Params/lab_lane_change.yaml), [src/Params/sim_lane_change.yaml](../../src/Params/sim_lane_change.yaml)

#### B. obstacle_roi_filter 의 SSOT 구독 + event 발행

[src/perception_2/scripts/obstacle_roi_filter/](../../src/perception_2/scripts/obstacle_roi_filter/)

- pose: 이미 `/global_pose` 를 `pf_pose_topic` 으로 구독 ([config.py:50](../../src/perception_2/scripts/obstacle_roi_filter/config.py#L50), [obstacle_roi_filter.py:293](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L293), [obstacle_roi_filter.py:535-536](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L535-L536)). **신규 subscriber 0**.
- 기존 SSOT 패턴 (highway_zone) — 그대로 미러링:
  - [config.py:42-48](../../src/perception_2/scripts/obstacle_roi_filter/config.py#L42-L48) — `lane_change_zone_bool_topic`, `highway_zone_bool_topic`, timeout
  - [obstacle_roi_filter.py:415-426](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L415-L426) — `_highway_zone_bool_cb`, `_path_highway_zone_status` (valid 가드 + timeout)
- `/obstacle_roi/event_xy` 발행:
  - 토픽: [config.py:16](../../src/perception_2/scripts/obstacle_roi_filter/config.py#L16) `detection_event_topic = "/obstacle_roi/event_xy"`
  - 진입점: [obstacle_roi_filter.py:2064-2126](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L2064-L2126) `_publish_roi_events()`
  - 포맷: `"<CLASS_NAME>,<x:.3f>,<y:.3f>"` (map frame)
  - cooldown/quantize: `detection_event_cooldown_sec`, `detection_event_pos_quant_m`, `detection_event_neighbor_cells`
  - class enum: [obstacle_roi_filter.py:63-77](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L63-L77) `CUSTOM_CLASS_NAMES` (확장 대상 — 또는 우회)

---

## 2. 설계 결정

### D1. 판정 방식: node_id 범위 (확정, C1·C2 근거)

`tunnel_node_ranges`, `fog_node_ranges`, `ramp_node_ranges` 를 yaml 에 추가. 기존 `lane_change_node_ranges` 와 동일 포맷 (공백 구분, 짝수 토큰 → `(start, end)` 페어).  
빈 문자열이면 해당 zone 영구 비활성 (= `in_*_zone` 항상 false).

### D2. 발행 owner 분리 (확정, C6 근거)

```
[global_planning.cpp]                        [obstacle_roi_filter.py]
  PathProgressTracker.ZoneResult                구독: /in_tunnel_zone (Bool)
  + in_tunnel/in_fog/in_ramp                          /in_fog_zone    (Bool)
                                                      /in_ramp_zone   (Bool)
  publish: /in_tunnel_zone (Bool) ─────────▶
           /in_fog_zone    (Bool) ─────────▶   rising edge 검출 →
           /in_ramp_zone   (Bool) ─────────▶   pf_pose.(x,y) 박아서
                                                      
                                                /obstacle_roi/event_xy 에
                                                "TUNNEL,x,y" / "FOG,x,y" /
                                                "RAMP,x,y" 1회 발행
```

이유:
- highway_zone 과 책임 경계 동일 → 이해/디버깅 비용 0.
- global_planning 이 직접 String 을 쏘는 건 cross-package 결합 (planning → /obstacle_roi/* 네임스페이스). 피함.
- 사용자 요구 R3 ("obstacle_roi_filter 가 발행") 보존.

### D3. 발행 트리거: rising edge 1회 only + min_gap 안전망 (C4 근거)

```python
if is_active and not was_active and (now - last_pub) >= min_gap:
    publish()
last_active = is_active
```

| 정책 | 동작 |
|------|------|
| `False → True` 전이 | 1회 발행 |
| `True` 유지 | 발행 안 함 (= 중복 차단) |
| `True → False` 전이 | 발행 안 함 |
| 재진입 (`False → True` 후 다시) | min_gap 통과 시 1회 발행 (정상) |
| chattering (zone 경계 ±1 jitter) | min_gap 으로 차단 |
| Bool stale (publisher 죽음) | `valid=False` → 상태 유지, 발행 안 함 |
| 노드 시작 시 이미 zone 안 | `_was_active=False` 초기화 → 첫 True 가 rising edge 로 1회 발행 (= 정상 인지) |

기존 `_publish_roi_events` 의 cooldown/quantize 메커니즘은 **이 zone event 에는 적용하지 않는다**. zone 은 진입 1회의 의미상 명료하고, key (class_id, qx, qy) 충돌이 일어날 일 없음. min_gap 만으로 충분.

### D4. class_id 충돌 회피: 가상 ID (-1, -2, -3) 사용

[obstacle_roi_filter.py:63-77](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L63-L77) `CUSTOM_CLASS_NAMES` 는 yolo 분류기 인덱스(0~12)와 1:1 대응. 13/14/15 를 추가하면 yolo num_classes 가 늘어났을 때 충돌 위험.

→ zone event 는 yolo 와 무관하므로 **`CUSTOM_CLASS_NAMES` 를 건드리지 않는다**. String 발행 시 class_name 만 직접 박는다 (`"TUNNEL,x,y"`). 내부 cooldown 키도 zone 경로와 분리되므로 (D3 에서 cooldown 미적용) class_id 자체가 불필요.

### D5. 발행 평가 위치: 별도 평가 함수, Bool 콜백에서 직접 호출

평가 timer 신설 안 함. Bool 콜백 자체가 이벤트 driven 이고 빈도도 낮으므로 콜백 안에서 rising edge 판정 + 발행이 가장 단순.

```python
def _tunnel_zone_bool_cb(self, msg: Bool):
    self._tunnel_zone_bool = bool(msg.data)
    self._last_tunnel_zone_bool_ns = self.get_clock().now().nanoseconds
    self._eval_zone_event("TUNNEL", bool(msg.data))
```

(stale 처리는 `_path_*_zone_status` 와 동일하게 timeout 검사를 헬퍼 안에서.)

### D6. 변경 안 하는 것

- ❌ `/in_lane_change_zone`, `/in_highway_zone` 동작
- ❌ `_publish_roi_events` 의 표지판/보행자 분기 (이 함수는 yolo 경로 전용으로 두고, zone 경로는 신규 헬퍼로 분리)
- ❌ `CUSTOM_CLASS_NAMES`
- ❌ pose_buffer / pose sync (zone 은 yolo detection 무관)
- ❌ state_tracker.py (highway_zone fallback 과 별개 시스템)

---

## 3. yaml 스키마

### 3.1 global_planning 쪽 (lab_lane_change.yaml / sim_lane_change.yaml)

```yaml
global_planning_node:
  ros__parameters:
    # ... 기존 zone_window_size, lane_change_node_ranges, highway_node_ranges ...

    # ── Pose-based zone events (TUNNEL/FOG/RAMP) ─────────────────────
    # 빈 문자열이면 해당 zone 항상 false. 채울 때는 lane_change_node_ranges
    # 와 동일한 포맷: "<id1_start> <id1_end> <id2_start> <id2_end> ..."
    tunnel_node_ranges: ""
    fog_node_ranges:    ""
    ramp_node_ranges:   ""
```

### 3.2 obstacle_roi_filter 쪽 (obstacle_roi_filter.yaml / obstacle_roi_filter_sim.yaml)

```yaml
obstacle_roi_filter:
  ros__parameters:
    # ... 기존 ...

    # ── TUNNEL/FOG/RAMP zone bool 구독 (highway_zone 패턴 미러링) ──
    # 빈 문자열이면 구독 skip = zone event 비활성.
    tunnel_zone_bool_topic: "/in_tunnel_zone"
    tunnel_zone_bool_timeout_sec: 0.5
    fog_zone_bool_topic:    "/in_fog_zone"
    fog_zone_bool_timeout_sec:    0.5
    ramp_zone_bool_topic:   "/in_ramp_zone"
    ramp_zone_bool_timeout_sec:   0.5

    # rising edge chattering 안전망. 직전 발행으로부터 N초 안의 재발행
    # 차단. 0.0 이면 안전망 끔 (rising edge 그 자체로만 판정).
    zone_event_min_gap_sec: 2.0
```

> sim 과 lab 의 graphml 노드 ID 가 다르므로 ranges 는 각 yaml 에 분리해서 채운다. 첫 머지 단계에선 빈 문자열로 두고 (= 비활성) 코드 회귀만 검증, 이후 실측 PR 로 채움.

---

## 4. 코드 변경 (파일별)

### 4.1 [global_planning.cpp](../../src/planning/src/global_planning.cpp)

#### (a) `PathProgressTracker::Config` 확장

```cpp
struct Config {
  int    window_size{80};
  int    jump_max{80};
  double reacquire_dist_threshold{1.0};
  std::vector<std::pair<int, int>> lane_change_node_ranges;
  std::vector<std::pair<int, int>> highway_node_ranges;
  std::vector<std::pair<int, int>> tunnel_node_ranges;   // 추가
  std::vector<std::pair<int, int>> fog_node_ranges;      // 추가
  std::vector<std::pair<int, int>> ramp_node_ranges;     // 추가
};
```

#### (b) `ZoneResult` 확장

```cpp
struct ZoneResult {
  bool in_lane_change_zone{false};
  bool in_highway_zone{false};
  bool in_tunnel_zone{false};   // 추가
  bool in_fog_zone{false};      // 추가
  bool in_ramp_zone{false};     // 추가
  bool valid{false};
};
```

#### (c) `on_pose()` 의 멤버십 검사 확장

[global_planning.cpp:377-381](../../src/planning/src/global_planning.cpp#L377-L381) 패턴 그대로 3 줄 추가:

```cpp
const bool in_tunnel = (node_id >= 0)
  && node_in_any_range(node_id, cfg_.tunnel_node_ranges);
const bool in_fog = (node_id >= 0)
  && node_in_any_range(node_id, cfg_.fog_node_ranges);
const bool in_ramp = (node_id >= 0)
  && node_in_any_range(node_id, cfg_.ramp_node_ranges);
return {in_lc, in_hw, in_tunnel, in_fog, in_ramp, true};
```

#### (d) yaml declare + parse + warn (기존 [528-555](../../src/planning/src/global_planning.cpp#L528-L555) 패턴 그대로 3개)

```cpp
const std::string tunnel_str =
  declare_parameter<std::string>("tunnel_node_ranges", "");
tcfg.tunnel_node_ranges = parse_node_ranges(tunnel_str);
if (tcfg.tunnel_node_ranges.empty()) {
  RCLCPP_WARN(get_logger(),
    "tunnel_node_ranges is empty — in_tunnel_zone will always be false.");
}
// fog, ramp 동일
```

#### (e) Bool publisher 3개 ([483-486](../../src/planning/src/global_planning.cpp#L483-L486) 자리)

```cpp
in_tunnel_zone_pub_ = create_publisher<std_msgs::msg::Bool>(
  "/in_tunnel_zone", rclcpp::QoS(10));
in_fog_zone_pub_ = create_publisher<std_msgs::msg::Bool>(
  "/in_fog_zone", rclcpp::QoS(10));
in_ramp_zone_pub_ = create_publisher<std_msgs::msg::Bool>(
  "/in_ramp_zone", rclcpp::QoS(10));
```

멤버 선언([3649-3650](../../src/planning/src/global_planning.cpp#L3649-L3650) 자리) + 상태 캐시 멤버([3570-3571](../../src/planning/src/global_planning.cpp#L3570-L3571) 자리) 도 동일하게 3개씩 추가.

#### (f) pose callback 의 publish ([3189-3196](../../src/planning/src/global_planning.cpp#L3189-L3196) 패턴 그대로 3개 추가)

```cpp
in_tunnel_zone_ = res.in_tunnel_zone;
in_fog_zone_    = res.in_fog_zone;
in_ramp_zone_   = res.in_ramp_zone;

std_msgs::msg::Bool tn; tn.data = res.in_tunnel_zone;
in_tunnel_zone_pub_->publish(tn);
std_msgs::msg::Bool fg; fg.data = res.in_fog_zone;
in_fog_zone_pub_->publish(fg);
std_msgs::msg::Bool rp; rp.data = res.in_ramp_zone;
in_ramp_zone_pub_->publish(rp);
```

> `valid=false` (path 없음/index 없음) 일 때 publish 정책은 기존 lane_change/highway 와 동일해야 한다. 현재 코드는 `valid` 와 무관하게 publish (= invalid 시 기본값 false) 하는지, 아니면 skip 하는지 [3189-3196](../../src/planning/src/global_planning.cpp#L3189-L3196) 한 번 더 확인 후 동일 처리.

### 4.2 [config.py](../../src/perception_2/scripts/obstacle_roi_filter/config.py)

`ObstacleRoiFilterConfig` dataclass 에 7 필드 추가 + `declare_params()` / `load_config()` 에 동일 키 7개 declare/get:

```python
tunnel_zone_bool_topic: str = "/in_tunnel_zone"
tunnel_zone_bool_timeout_sec: float = 0.5
fog_zone_bool_topic:    str = "/in_fog_zone"
fog_zone_bool_timeout_sec:    float = 0.5
ramp_zone_bool_topic:   str = "/in_ramp_zone"
ramp_zone_bool_timeout_sec:   float = 0.5
zone_event_min_gap_sec: float = 2.0
```

기존 `highway_zone_bool_topic` 패턴([config.py:42-48](../../src/perception_2/scripts/obstacle_roi_filter/config.py#L42-L48), [config.py:275-278](../../src/perception_2/scripts/obstacle_roi_filter/config.py#L275-L278)) 1:1 미러.

### 4.3 [obstacle_roi_filter.py](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py)

#### (a) `__init__` — 상태 + 구독자 (highway_zone 패턴 [obstacle_roi_filter.py:179-263](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L179-L263) 미러)

```python
# 상태
self._zone_event_was_active = {"TUNNEL": False, "FOG": False, "RAMP": False}
self._zone_event_last_pub_ns = {"TUNNEL": 0, "FOG": 0, "RAMP": 0}
self._zone_bool = {"TUNNEL": None, "FOG": None, "RAMP": None}
self._zone_bool_ns = {"TUNNEL": 0, "FOG": 0, "RAMP": 0}

# 구독자 (빈 토픽이면 skip)
for name, topic, timeout_attr in [
    ("TUNNEL", self.cfg.tunnel_zone_bool_topic, "tunnel_zone_bool_timeout_sec"),
    ("FOG",    self.cfg.fog_zone_bool_topic,    "fog_zone_bool_timeout_sec"),
    ("RAMP",   self.cfg.ramp_zone_bool_topic,   "ramp_zone_bool_timeout_sec"),
]:
    if not topic:
        continue
    self.create_subscription(
        Bool, topic,
        lambda msg, n=name: self._zone_bool_cb(n, msg),
        10,
    )
    self.get_logger().info(f"Zone event subscribe: {topic} → {n}")
```

#### (b) Bool 콜백 + 평가 헬퍼

```python
def _zone_bool_cb(self, zone_name: str, msg: Bool):
    self._zone_bool[zone_name] = bool(msg.data)
    self._zone_bool_ns[zone_name] = self.get_clock().now().nanoseconds
    self._eval_zone_event(zone_name)

def _zone_bool_status(self, zone_name: str, now_ns: int) -> tuple[bool, bool]:
    """returns (value, valid)."""
    timeout_attr = {
        "TUNNEL": "tunnel_zone_bool_timeout_sec",
        "FOG":    "fog_zone_bool_timeout_sec",
        "RAMP":   "ramp_zone_bool_timeout_sec",
    }[zone_name]
    timeout_sec = float(getattr(self.cfg, timeout_attr))
    last_ns = self._zone_bool_ns[zone_name]
    if last_ns <= 0:
        return False, False
    if (now_ns - last_ns) > int(timeout_sec * 1e9):
        return False, False
    return bool(self._zone_bool[zone_name]), True

def _eval_zone_event(self, zone_name: str):
    now_ns = self.get_clock().now().nanoseconds
    is_active, valid = self._zone_bool_status(zone_name, now_ns)
    if not valid:
        return                                # stale → 상태 유지
    was = self._zone_event_was_active[zone_name]
    if is_active and not was:
        # rising edge — min_gap 검사 후 발행
        min_gap_ns = int(max(0.0, self.cfg.zone_event_min_gap_sec) * 1e9)
        last_pub = self._zone_event_last_pub_ns[zone_name]
        if last_pub == 0 or (now_ns - last_pub) >= min_gap_ns:
            self._publish_zone_event(zone_name, now_ns)
    self._zone_event_was_active[zone_name] = is_active
```

#### (c) String 발행 헬퍼

```python
def _publish_zone_event(self, zone_name: str, now_ns: int):
    if self.detection_event_pub is None:
        return
    if self.detection_event_pub.get_subscription_count() == 0:
        return
    if self.pf_pose is None:
        self.get_logger().warn(
            f"Zone event '{zone_name}' rising edge but pf_pose missing.",
            throttle_duration_sec=2.0,
        )
        return
    px = float(self.pf_pose.position.x)
    py = float(self.pf_pose.position.y)
    out = String()
    out.data = f"{zone_name},{px:.3f},{py:.3f}"
    self.detection_event_pub.publish(out)
    self._zone_event_last_pub_ns[zone_name] = now_ns
    self.get_logger().info(
        f"Zone event published: {zone_name} at ({px:.2f},{py:.2f})"
    )
```

> `_publish_roi_events` 는 무관 — 그 함수는 yolo detection 경로 전용으로 그대로 둔다. zone 경로는 위 신규 헬퍼만 사용.

### 4.4 yaml 두 쌍

| 파일 | 추가 |
|------|------|
| [src/Params/lab_lane_change.yaml](../../src/Params/lab_lane_change.yaml) | `tunnel_node_ranges` / `fog_node_ranges` / `ramp_node_ranges` (빈 문자열) |
| [src/Params/sim_lane_change.yaml](../../src/Params/sim_lane_change.yaml) | 동일 |
| [src/perception_2/params/obstacle_roi_filter.yaml](../../src/perception_2/params/obstacle_roi_filter.yaml) | §3.2 의 7 키 |
| [src/perception_2/params/obstacle_roi_filter_sim.yaml](../../src/perception_2/params/obstacle_roi_filter_sim.yaml) | §3.2 의 7 키 |

---

## 5. 토픽 계약 (변경 후)

```
[unchanged]
  global_planning  ──▶  /in_lane_change_zone  (Bool)
  global_planning  ──▶  /in_highway_zone      (Bool)

[new]
  global_planning  ──▶  /in_tunnel_zone       (Bool)
  global_planning  ──▶  /in_fog_zone          (Bool)
  global_planning  ──▶  /in_ramp_zone         (Bool)
                          ▲
                          └─ obstacle_roi_filter 가 구독 + rising edge 검출

[changed: 같은 토픽에 신규 class string 추가]
  obstacle_roi_filter ──▶ /obstacle_roi/event_xy  (String "<class>,<x>,<y>")
       기존 class:  ONEWAY, HIGHWAYENTRANCE, STOPSIGN, ROUNDABOUT, PARK,
                    CROSSWALK, NOENTRY, HIGHWAYEXIT, PRIORITY, LIGHTS,
                    BLOCK, PEDESTRIAN, CAR,
                    PEDESTRIAN_ON_CROSSWALK, PEDESTRIAN_ON_ROAD
       추가 class:  TUNNEL, FOG, RAMP   (rising edge 1회/진입)
```

소비자는 이미 `data.split(',')[0]` 으로 분기하므로 모르는 class 는 무시 → 기존 컨슈머 영향 0.

---

## 6. 검증 계획

### 6.1 단위 (PC)

1. `parse_node_ranges("3 7")` → `[(3,7)]` (이미 검증됨, 재사용)
2. `_zone_bool_status` valid 가드:
   - 콜백 한 번도 안 옴 → `(False, False)`
   - 콜백 직후 → `(value, True)`
   - timeout 초과 → `(False, False)`
3. rising edge:
   - 첫 True → 발행 1회
   - 연속 True → 발행 안 함
   - True→False→True (min_gap 안) → 첫 True 만 발행
   - True→False→...(min_gap 초과)...→True → 양쪽 발행

### 6.2 sim 통합

1. sim yaml 에 `tunnel_node_ranges` 더미값 (예: 알려진 직선 segment) 채움.
2. sim 실행, `ros2 topic echo /in_tunnel_zone`, `ros2 topic echo /obstacle_roi/event_xy --filter "data.startswith('TUNNEL')"`
3. 차량이 그 segment 통과 시:
   - `/in_tunnel_zone`: 진입 시 True, 이탈 시 False (지속 발행)
   - `/obstacle_roi/event_xy`: 진입 순간 1회 `"TUNNEL,x,y"` (이후 지속 무발행, 이탈 시도 무발행)
4. **회귀**: 같은 sim 실행에서 STOPSIGN/CROSSWALK/HIGHWAYENTRANCE 등 기존 이벤트 정상 발행 확인.
5. **회귀**: `/in_lane_change_zone`, `/in_highway_zone` 기존 동작 무변경 확인.
6. yaml 빈 문자열 default 시 `/in_tunnel_zone` 항상 false, `/obstacle_roi/event_xy` 에 TUNNEL 발행 0 확인.

### 6.3 실차 (lab)

1. lab graphml 의 tunnel/fog/ramp 구간 node ID 측정 → lab_lane_change.yaml 에 입력.
2. 수동 주행, `ros2 topic echo` 두 개 (Bool, String) 시각 비교.
3. 반대 차선 주행 테스트 (C1 검증): TUNNEL/FOG/RAMP 가 false 유지되는지 확인. **이게 XY box 안 대비 핵심 회귀 차이점**.
4. zone 진입 시 String 1회만 발행 — `wc -l` 로 카운트.
5. CLAUDE.md "복구 가능 구조 우선": global_planning 죽었다 살린 상황에서 obstacle_roi_filter 가 stale → 재개를 거치며 다중 발행이나 멈춤 없는지 확인.

---

## 7. 위험 요소

| 위험 | 영향 | 완화 |
|------|------|------|
| `tunnel_node_ranges` 등 yaml 미작성 | 영구 비활성 (의도된 default) | 빈 문자열에서 false 유지하므로 안전. WARN 로그로 알림 |
| node_id 가 lane_change/highway 와 겹침 | 한 segment 가 동시에 여러 zone 에 속함 — Bool 3개 동시 True | 의미상 OK (예: tunnel 안에서 lane_change 가능). 소비자 우선순위는 별도 |
| Bool publisher rate 가 낮아 stale | timeout 동안 rising edge 못 잡음 | global_planning 의 zone publish 는 pose callback 빈도(>10Hz)와 동일. timeout 0.5s 면 충분 |
| chattering 으로 다중 발행 | min_gap 으로 차단 (D3) | 정상 진입은 1회, 비정상 깜빡임은 무시 |
| pf_pose 가 None 인 채 rising edge | warn 로그 + 발행 skip | rising edge 자체는 발생했으나 위치 없으므로 발행 의미 없음. 다음 콜백에서 `_was_active` 가 True 라 재발행 시도 안 함 → **이벤트 유실 가능**. 트레이드오프: pose 동기화 vs 단순함. 일반적으로 pf_pose 가 None 인 채 zone bool 만 도착할 가능성 낮음 (둘 다 global_planning 에서 파생) |
| min_gap 너무 길어 정상 재진입 차단 | 짧은 트랙 루프에서 두 번째 진입 누락 | yaml 로 조절. 0.0 으로 끄면 안전망 OFF. default 2.0s 는 BFMC 트랙 기준 보수적 |
| yolo num_classes 확장 | (D4 회피) `CUSTOM_CLASS_NAMES` 미접촉이라 영향 0 | — |

---

## 8. 작업 분해

각 단계 끝에 `colcon build --packages-select planning perception_2` + sim smoke.

1. **T1 — global_planning 확장 (코드)**:  
   `Config` / `ZoneResult` / `on_pose` 에 3 zone 필드 추가, declare/parse/publisher/멤버 추가. yaml 은 빈 문자열 default. 빌드만 통과.
2. **T2 — global_planning sim 회귀**:  
   기존 `/in_lane_change_zone`, `/in_highway_zone` 동작 무변경 확인. `/in_tunnel_zone` 등 항상 false 발행 확인.
3. **T3 — obstacle_roi_filter 확장 (코드)**:  
   config 7 키 추가, 3 구독자 + 콜백 + `_eval_zone_event` + `_publish_zone_event`. 빈 토픽이면 skip.
4. **T4 — obstacle_roi_filter sim 회귀**:  
   기존 detection event 정상 발행 확인. zone 토픽 비활성 상태에서 zone event 0 확인.
5. **T5 — sim 통합 검증**:  
   sim yaml `tunnel_node_ranges` 에 더미 값 → §6.2 시나리오. min_gap 동작 확인.
6. **T6 — lab graphml 분석**:  
   실제 tunnel/fog/ramp 구간 node ID 측정, lab yaml 채움.
7. **T7 — 실차 검증**:  
   §6.3 시나리오. 반대 차선 false 유지가 핵심.

---

## 9. 미해결 / 사용자 확인 필요

1. **재진입 시 발행 OK 인지** (zone 나갔다 다시 들어가면 또 1회) → 본 설계 기본값. 만약 "한 시즌 1회" 같은 영구 단일 발행이 필요하면 `_zone_event_already_fired` 플래그로 별도 모드 필요.
2. **min_gap default (2.0s) OK?** → BFMC 트랙 기준 보수적. 0.0 (안전망 끔) / 1.0 / 2.0 중 선택.
3. **노드 시작 시 이미 zone 안인 경우 1회 발행 OK?** → 본 설계 기본 (cold start = rising edge). 싫으면 `_was_active=None` 초기화.
4. **`valid=false` 시 publish 정책** (global_planning 쪽) — 기존 `/in_lane_change_zone` 이 invalid 시 false 를 발행하는지 skip 하는지 [3189-3196](../../src/planning/src/global_planning.cpp#L3189-L3196) 재확인 후 동일 처리.

위 confirm 후 T1 부터 진행.
