# Car-Following (zone 밖 앞차 step 감속) 계획

작성일: 2026-04-30
대상 워크스페이스: `/home/dongmin/seame/seame_ros`
관련 모듈: `obstacle_roi_filter` (state_tracker.py, config.py, yaml)
**우선순위**: 즉시 적용 (실차 발견된 거동 개선)
**범위 제한**: 이 plan 은 longitudinal **속도 분기 추가만** 다룸. lane_change 트리거 거리의 highway-aware 분기, perception path projection 분리 등 관련 검토 항목은 별도 후속 작업으로 미룸 (§10 참고).

## 1. 목표

**`in_lane_change_zone` 밖의 "단순 cruise 구간" 에서 앞차가 감지된 영역(`car_blocking_s_max_m` 안)에 들어왔을 때, STOP 영역(`car_stop_s_max_m`) 진입 전까지 cruise 속도가 아니라 더 낮은 일정 속도(`follow_target_speed`)로 감속하며 따라가다가, STOP 영역 진입 시 STOP** — longitudinal decision 분기 1 개 추가.

```
zone 밖 + 앞차 감지:
  거리 1.5m  → CRUISE (35cm/s)        [평소처럼]
  거리 1.0m  → CAR_FOLLOW (15cm/s)    [감속 시작 ← 신규]
  거리 0.5m  → STOP (0)               [기존]
```

**중요한 invariant** — `highway_node_ranges ⊂ lane_change_node_ranges`:
- sim yaml `highway_node_ranges: "444 462 483 501 464 482 502 520"` 가 모두 `lane_change_node_ranges` 의 범위 안.
- 따라서 `in_highway_zone=true` 이면 항상 `in_lane_change_zone=true`.
- **`_lane_change_trigger_ready()` 만 체크하면 highway zone 도 자동 차단됨** → 게이트 단순화. 기존 `_locked_obstacle_stop_active` 와 동일 패턴.
- yaml 가 이 invariant 를 깨면 후속 검증 필요 (§7).

거동 의미:
- **lane_change_zone 안** (highway 포함): 앞차를 만나면 lane_change 로 추월하는 것이 의도된 거동. follow 는 불필요.
- **lane_change_zone 밖**: 추월 불가능한 단순 cruise 구간. 여기서만 follow 발화 (cruise → follow → stop 의 3 단계 감속).

- **현재 동작**: zone 밖 + locked obstacle 1.2m 이내 → cruise 그대로(35cm/s) → 0.6m 진입 시 STOP. cruise → STOP 전환이 abrupt.
- **변경 동작**: zone 밖 + locked obstacle blocking_confirmed → CHANGE/CAR_FOLLOW (15cm/s) → 0.6m 진입 시 STOP. 진입 직전 감속 구간 확보.

## 2. 설계 결정 (간단 step 채택 근거)

1/10 스케일 + Jetson Orin Nano 환경:
- **Ramp 윈도우 폭이 작음**: stop(0.6m)~blocking(1.2m) = 0.6m. 35cm/s 통과 시간 ~1.7s. ramp 의 부드러움이 거의 안 보임.
- **튜닝 비용**: step 은 `follow_target_speed` 1 개. ramp 는 min/max + 곡선 형태 → 실차 튜닝 시간 차이 큼.
- **연산량**: 둘 다 무의미 (Jetson 부하 차이 0). 결정 요소 아님.
- **디버깅**: "follow vs cruise" boolean 이 깔끔. JSON/log 가독성 ↑.

step 으로 시작 → 실차에서 0.6m 직전 abrupt 한 거동이 거슬리면 그때 ramp 추가 (분기 형태 동일, target_speed 계산만 lerp 로 교체).

## 3. 현재 인프라 분석

### 3.1 LongitudinalDecision 우선순위 ([state_tracker.py:496-551](../../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L496))

현재 `build_longitudinal_decision()` 분기 순서:

| 우선 | 조건 | command | target_speed | reason |
|---|---|---|---|---|
| 1 | `path_obstacle_active` | STOP | 0 | PEDESTRIAN |
| 2 | `traffic_light_stop_active` | STOP | 0 | TRAFFIC_LIGHT |
| 3 | `now_ns < _stop_active_until_ns` | STOP | 0 | _stop_hold_reason |
| 4 | `_locked_obstacle_stop_active(cfg)` | STOP | 0 | NONE |
| 5 | `crosswalk_active` | CHANGE | crosswalk_target_speed (현재 20, 본 plan 에서 15 로 변경) | CROSSWALK |
| 6 | `highway_mode` | CHANGE | highway_target_speed (45) | HIGHWAY_PROFILE |
| 7 | (default) | CRUISE | cruise_target_speed (35) | NONE |

### 3.2 zone 인프라 (이미 있음)

| 신호 | 의미 | 출처 |
|---|---|---|
| `path_in_lane_change_zone` + `path_state_zone_valid` | path 기반 lane_change 가능 영역 | `/in_lane_change_zone` 구독 |
| `path_in_highway_zone` + `path_highway_zone_valid` | path 기반 highway 영역 (lane_change 의 부분집합) | `/in_highway_zone` 구독 (2026-04-30 추가) |
| `_lane_change_trigger_ready()` | lane_change zone 안 + valid | state_tracker:178 |

→ yaml invariant `highway_node_ranges ⊂ lane_change_node_ranges` 덕분에 **`_lane_change_trigger_ready()` 한 번만 체크하면 lane_change_zone 과 highway_zone 모두 차단**. follow 는 이 게이트가 False 일 때만 발화.

### 3.3 `_locked_obstacle_stop_active(cfg)` 게이트 ([state_tracker.py:463-485](../../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L463))

zone **밖** + STOP 분기 게이트. `_lane_change_trigger_ready()` 단독 체크 (highway zone 은 invariant 로 자동 포함):

```python
if not blocking_vehicle_stop_outside_zone_enabled: return False
if _lane_change_trigger_ready():                  return False  # lane_change zone 안
confirm_frames = max(1, car_blocking_confirm_frames)
blocking_confirmed = front_blocking_count >= confirm_frames
if not (locked_obstacle_active or blocking_confirmed): return False
return bool(locked_stop_candidate)   # 0.6m 안일 때만 True (2026-04-28 재배선)
```

→ **0.6m~1.2m 영역에서는 `locked_stop_candidate=False` 라 STOP 분기 미통과 → 7번 cruise 로 떨어짐.** 이 영역이 새 CAR_FOLLOW 분기 대상.

### 3.4 차량 감지 신호 (이미 있음)

| 신호 | 의미 | 위치 |
|---|---|---|
| `front_blocking_count` | blocking 후보 연속 frame 수 | apply_hits |
| `blocking_confirmed` | count ≥ `car_blocking_confirm_frames`(1) | apply_hits |
| `locked_obstacle_active` | locked obstacle state machine 활성 | request_locked_obstacle |
| `locked_stop_candidate` | 0.6m 안 (s_center - ego_s ≤ car_stop_s_max_m) | obstacle_roi_filter.py:1381 |
| `front_blocking_vehicle_active` | 1.2m 안 lane-overlap 차량 detection | apply_hits |

### 3.5 메시지 호환

[`src/msg/msg/LongitudinalCommand.msg`](../../src/msg/msg/LongitudinalCommand.msg):

```
uint8 REASON_NONE=0
uint8 REASON_PEDESTRIAN=1
uint8 REASON_STOP_SIGN=2
uint8 REASON_TRAFFIC_LIGHT=3
uint8 REASON_CROSSWALK=4
uint8 REASON_HIGHWAY_PROFILE=5
uint8 REASON_PARKING=6
```

→ **`REASON_CAR_FOLLOW=7` 추가**. 메시지 build 필요.

(state_tracker.py 의 상수는 현재 5번 HIGHWAY_PROFILE 까지만 정의되어 메시지와 부분 sync. 이번에 6번 PARKING 도 같이 동기화 — 기존 사용처 없으므로 risk 없음.)

## 4. 변경 설계

### 4.1 핵심 분기

`_locked_obstacle_stop_active`(0.6m STOP) 와 `crosswalk_active`(CROSSWALK) 의 **사이**에 새 `_car_follow_active(cfg)` 분기 삽입. 우선순위:

```
... STOP 4 → CROSSWALK → CAR_FOLLOW → HIGHWAY → CRUISE
                          ▲▲▲▲▲▲▲▲ 신규
```

**위치 선택 이유**:
- **CROSSWALK 우선**: 보행자 안전이 mission state 상 우선. crosswalk_target_speed 도 15 로 맞춰서 follow 와 동일 속도 → priority 이슈 자체 없음 (§5.4 yaml 변경).
- **HIGHWAY 위에 둠**: 게이트 자체가 highway zone 을 배제하므로 두 분기는 mutually exclusive. 위치는 거의 무관하지만, "follow 게이트가 통과되면 highway 가 의미 없음" 이라는 의미 명확화 차원.
- **STOP 보다 아래**: locked_stop_candidate=True 면 STOP 우선. follow 는 stop 게이트 False 일 때만 도달.

### 4.2 게이트 로직 (`_car_follow_active`)

기존 `_lane_change_trigger_ready()` 를 그대로 재사용. yaml invariant `highway_node_ranges ⊂ lane_change_node_ranges` 덕분에 highway zone 도 자동 차단됨:

```python
def _car_follow_active(self, cfg) -> bool:
    """zone 밖 + 앞차 감지 + STOP 영역 밖 → step 감속 follow.

    lane_change_zone 안에서는 추월(lane_change)이 의도된 거동이라 follow 미발화.
    highway_zone 은 yaml invariant 상 lane_change_zone 의 부분집합이라 자동 포함.
    _locked_obstacle_stop_active 와 정확히 정반대 영역 (locked_stop_candidate=False)
    에서만 활성.
    """
    if not bool(getattr(cfg, "car_follow_enabled", True)):
        return False

    # zone 안에서는 lane_change 가 의도된 거동. follow 미발화.
    if self._lane_change_trigger_ready():
        return False

    # 앞차 detection 신호: locked_obstacle 또는 blocking_confirmed
    st = self.state
    confirm_frames = max(1, int(getattr(cfg, "car_blocking_confirm_frames", 3)))
    blocking_confirmed = st.front_blocking_count >= confirm_frames
    if not (bool(st.locked_obstacle_active) or blocking_confirmed):
        return False

    # STOP 영역(0.6m 안)에 들어왔으면 STOP 분기에 양보
    if bool(st.locked_stop_candidate):
        return False

    return True
```

**Idempotent**: 같은 frame 에 stop 게이트와 follow 게이트가 동시에 True 가 될 수 없음 (`locked_stop_candidate` 가 둘을 정반대로 분리). lane_change_zone 게이트도 lateral 의 lane_change_needed 와 mutually exclusive.

**기존 `_locked_obstacle_stop_active` 와 동일 패턴** — 동일 게이트(`_lane_change_trigger_ready`) 를 사용해 일관성 ↑. 미래에 `highway_node_ranges` 가 lane_change 범위를 벗어나는 영역에 추가되면 두 게이트 함께 확장 (§7 참고).

### 4.4 crosswalk + 앞차 동시 발생 시 거동

`crosswalk_target_speed` 와 `follow_target_speed` 둘 다 **15 로 통일** (§5.4 yaml). 결과:

| 상황 | 분기 | target_speed | reason |
|---|---|---|---|
| crosswalk only | CROSSWALK | 15 | CROSSWALK |
| follow only | CAR_FOLLOW | 15 | CAR_FOLLOW |
| **crosswalk + follow** | CROSSWALK (우선) | **15** | CROSSWALK |

→ priority 가 crosswalk 우선이지만 두 속도가 동일해 거동 일관. 코드 분기에 min 결합 추가 불필요 (단순화). reason 은 mission state 상 더 명확한 CROSSWALK 가 표시됨.

**crosswalk 속도를 15 로 낮추는 영향**:
- 통과 시간 약간 길어짐 (20→15, 25% 감속). 1/10 BFMC 스케일에선 0.6m crosswalk 통과 시 ~0.7s 차이 — 무시 가능.
- 보행자 안전 측면에선 더 보수적이라 +.

향후 highway 와 follow 의 결합 (highway zone 안 + 앞차) 도 같은 패턴 — 단, 현재 invariant 상 highway zone = lane_change zone subset 이라 follow 게이트가 항상 False → 결합 발생 안 함.

### 4.3 변경 범위 요약

| 파일 | 변경 |
|---|---|
| [src/msg/msg/LongitudinalCommand.msg](../../src/msg/msg/LongitudinalCommand.msg) | `REASON_CAR_FOLLOW=7` 추가 |
| [src/perception_2/scripts/obstacle_roi_filter/state_tracker.py](../../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py) | `LONGITUDINAL_REASON_PARKING=6`, `LONGITUDINAL_REASON_CAR_FOLLOW=7` 상수 추가. `_car_follow_active(cfg)` 헬퍼. `build_longitudinal_decision` 에 분기 1 개 |
| [src/perception_2/scripts/obstacle_roi_filter/config.py](../../src/perception_2/scripts/obstacle_roi_filter/config.py) | `follow_target_speed: float = 15.0`, `car_follow_enabled: bool = True` 두 필드. declare/load/validate |
| [src/perception_2/params/obstacle_roi_filter_sim.yaml](../../src/perception_2/params/obstacle_roi_filter_sim.yaml) | `follow_target_speed: 15.0`, `car_follow_enabled: true` 추가. **`crosswalk_target_speed: 20.0 → 15.0`** 변경 (follow 와 통일) |
| [src/perception_2/params/obstacle_roi_filter.yaml](../../src/perception_2/params/obstacle_roi_filter.yaml) | 동일 (실차) |

`build_lateral_decision` 변경 **없음** (CAR_FOLLOW 도 KEEP_LANE).

## 5. 파일별 상세 변경

### 5.1 `LongitudinalCommand.msg`

```
uint8 REASON_NONE=0
uint8 REASON_PEDESTRIAN=1
uint8 REASON_STOP_SIGN=2
uint8 REASON_TRAFFIC_LIGHT=3
uint8 REASON_CROSSWALK=4
uint8 REASON_HIGHWAY_PROFILE=5
uint8 REASON_PARKING=6
uint8 REASON_CAR_FOLLOW=7        # ← 추가
```

→ `colcon build --packages-select seame_msgs` 필요. 이후 perception_2 재빌드.

### 5.2 `state_tracker.py`

#### 5.2.1 상수

```python
LONGITUDINAL_REASON_NONE = 0
LONGITUDINAL_REASON_PEDESTRIAN = 1
LONGITUDINAL_REASON_STOP_SIGN = 2
LONGITUDINAL_REASON_TRAFFIC_LIGHT = 3
LONGITUDINAL_REASON_CROSSWALK = 4
LONGITUDINAL_REASON_HIGHWAY_PROFILE = 5
LONGITUDINAL_REASON_PARKING = 6           # ← 메시지와 sync
LONGITUDINAL_REASON_CAR_FOLLOW = 7        # ← 추가
```

#### 5.2.2 `_car_follow_active` 헬퍼

[state_tracker.py:485](../../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L485) `_locked_obstacle_stop_active` **다음**에 추가:

```python
def _car_follow_active(self, cfg) -> bool:
    """zone 밖 + 앞차 감지 + STOP 영역 밖 → step 감속 follow.

    lane_change_zone 안에서는 추월(lane_change)이 의도된 거동이라 follow 미발화.
    highway_zone 은 yaml invariant 상 lane_change_zone 의 부분집합이라 자동 포함.
    _locked_obstacle_stop_active 와 정확히 정반대 영역 (locked_stop_candidate=False)
    에서만 활성.
    """
    if not bool(getattr(cfg, "car_follow_enabled", True)):
        return False

    if self._lane_change_trigger_ready():
        return False

    st = self.state
    confirm_frames = max(1, int(getattr(cfg, "car_blocking_confirm_frames", 3)))
    blocking_confirmed = st.front_blocking_count >= confirm_frames
    if not (bool(st.locked_obstacle_active) or blocking_confirmed):
        return False

    if bool(st.locked_stop_candidate):
        return False

    return True
```

#### 5.2.3 `build_longitudinal_decision` 분기 추가

`crosswalk_active` 분기와 `highway_mode` 분기 **사이**에 삽입:

```python
if st.crosswalk_active:
    return LongitudinalDecision(
        command=LONGITUDINAL_COMMAND_CHANGE,
        reason=LONGITUDINAL_REASON_CROSSWALK,
        highway_mode=st.highway_mode,
        target_speed=float(cfg.crosswalk_target_speed),
    )

# ↓↓↓ 신규 분기 ↓↓↓
if self._car_follow_active(cfg):
    return LongitudinalDecision(
        command=LONGITUDINAL_COMMAND_CHANGE,
        reason=LONGITUDINAL_REASON_CAR_FOLLOW,
        highway_mode=st.highway_mode,
        target_speed=float(cfg.follow_target_speed),
    )
# ↑↑↑ 신규 분기 ↑↑↑

if st.highway_mode:
    ...
```

### 5.3 `config.py`

```python
@dataclass(frozen=True)
class ObstacleRoiFilterConfig:
    ...
    cruise_target_speed: float = 35.0
    crosswalk_target_speed: float = 20.0
    highway_target_speed: float = 45.0
    follow_target_speed: float = 15.0       # ← 추가 (cm/s)
    car_follow_enabled: bool = True         # ← 추가 (kill switch)
    ...
```

`load_config()` 에 매핑 추가:

```python
follow_target_speed=float(gp("follow_target_speed")),
car_follow_enabled=bool(gp("car_follow_enabled")),
```

`validate_config()` 에 가드:

```python
if cfg.follow_target_speed < 0.0:
    raise ValueError("follow_target_speed must be >= 0")
```

`follow_target_speed > cruise_target_speed` 도 경고 가치 있지만 hard 에러는 과함. log warning 한 번 정도면 충분 (또는 생략).

### 5.4 yaml

**sim** ([params/obstacle_roi_filter_sim.yaml](../../src/perception_2/params/obstacle_roi_filter_sim.yaml)):

```yaml
cruise_target_speed: 35.0
crosswalk_target_speed: 15.0   # ← 20.0 → 15.0 (follow 와 통일, priority 이슈 해소)
highway_target_speed: 45.0
follow_target_speed: 15.0      # ← 추가. 실차 튜닝 후 조정
car_follow_enabled: true        # ← 추가. false 로 끄면 기존 동작과 동일
```

**lab** ([params/obstacle_roi_filter.yaml](../../src/perception_2/params/obstacle_roi_filter.yaml)):

동일하게 추가. lab 환경의 cruise_target_speed 와 비례하여 follow 도 조정 (대략 cruise 의 40~50%).

값 가이드:
- `cruise=35, follow=15` → ratio ~0.43. 1.2m 안 들어와서 STOP 까지 ~3s 정도 감속 시간 확보.
- 너무 낮으면(<10) 진입 직후 너무 느려져 위화감, 너무 높으면(>25) follow 효과 미미.

## 6. 전환 시나리오 (의도된 동작)

### 시나리오 A — 정지한 앞차 (가장 흔한 케이스, zone 밖)

```
ego ─────────►  ......  [차]
       1.5m         1.0m         0.6m         0.3m
       ▼            ▼            ▼            ▼
       cruise(35)  ┃ FOLLOW(15) ┃ STOP(0)    STOP(0)
                   ↑                ↑
                   blocking 진입    stop_candidate True
                   (1.2m)           (0.6m)
```

cruise → follow → stop 의 3단 감속. 진입 직전 abrupt 거동 완화.

### 시나리오 B — lane_change_zone (또는 highway_zone) 안 + 앞차

```
in_lane_change_zone = True (or highway_zone, 동일 결과 — invariant)
→ _car_follow_active = False (zone 게이트 차단)
→ apply_hits 가 lane_change_needed 셋업
→ build_lateral_decision: LANE_CHANGE
→ build_longitudinal_decision: highway 또는 cruise (lateral 으로 회피)
```

lane_change 가 의도된 거동. follow 가 cruise/highway 를 덮어쓰지 않아 lane_change 진입 부드러움. highway_node_ranges ⊂ lane_change_node_ranges 라 두 zone 진입 거동은 동일.

### 시나리오 C — 앞차가 우리 속도와 같이 이동 (zone 밖)

```
ego  ─►  [차] ─►   distance ≈ 1.0m 유지
            FOLLOW 유지 (15cm/s) → ego 가 앞차보다 느려서 거리 벌어짐
            거리 1.2m 초과하면 cruise(35) 로 복귀
            앞차 따라잡으면 다시 follow → 천천히 oscillate 가능
```

거리 기반만으로는 정확한 등속 추종 불가능. 1.2m 부근에서 천천히 oscillate (수 초 주기). v_rel 기반 ACC 가 필요하면 후속 plan.

### 시나리오 D — 앞차가 갑자기 가속해 멀어짐

```
1.0m → 1.3m → 1.5m → ...
FOLLOW → cruise (1.2m 복귀 시)
```

거리 1.2m 넘는 순간 cruise 복귀. 자연스러움.

### 시나리오 E — `car_follow_enabled: false`

새 분기 미통과 → cruise 로 떨어짐 → **현재 동작과 100% 동일**. 회귀 안전.

### 시나리오 F — STOP 영역(0.6m) 진입 (zone 밖)

```
_locked_obstacle_stop_active = True (4번 분기)
→ STOP 명령. _car_follow_active 까지 도달 안 함.
```

### 시나리오 G — crosswalk + 앞차 (zone 밖)

```
crosswalk_active = True (5번 분기)
→ CROSSWALK target_speed (15). _car_follow_active 까지 도달 안 함.
```

crosswalk 와 follow 둘 다 15 라 priority 무관하게 거동 일관. 횡단보도 통과 후에도 앞차 남아 있고 zone 밖이면 그때 FOLLOW (속도 동일 15, reason 만 CROSSWALK→CAR_FOLLOW 로 전환).

### 시나리오 H — zone 진입 직전 follow → zone 진입 후

```
1. zone 밖, 앞차 1.0m → FOLLOW (15)
2. ego 이동 → zone 진입 (path_in_lane_change_zone=True)
3. _car_follow_active = False (zone 게이트)
4. lane_change_needed 셋업 시작 → LANE_CHANGE
   longitudinal 은 cruise 분기로 떨어짐 (해당 frame)
```

follow → cruise → lane_change 시작. 한 frame 의 transient cruise 가 발생할 수 있지만, 즉시 LANE_CHANGE 가 lateral 으로 회피 시작하므로 거동 문제 없음.

## 7. 엣지 케이스

| 상황 | 동작 |
|---|---|
| `front_blocking_count` 가 confirm_frames 미만 | follow 비활성 → cruise (현재와 동일) |
| `locked_obstacle_active=True`, `blocking_confirmed=False` | locked 만으로도 follow 활성 (or 조건). detection miss 흡수 |
| `locked_obstacle_stale=True` (timeout) | obstacle_hold_sec 동안 locked_obstacle_active 유지 → follow 유지. timeout 후 cruise |
| `path_state_zone_valid = False` (Bool 끊김) | `_lane_change_trigger_ready()=False` → follow 활성 가능. **주의**: zone 토픽 끊긴 비정상 상황에 follow 가 발화하지만, blocking detection 은 정상 작동하니 안전 측 거동 (감속). 실차에서 zone 토픽 끊김 빈번하면 valid=False 시 follow 도 차단하는 보수적 설정 추가 검토 |
| `highway_node_ranges` 가 `lane_change_node_ranges` 를 벗어남 | invariant 깨짐. highway 만 활성인 영역에서는 `_lane_change_trigger_ready()=False` 라 follow 발화 → highway cruise 를 follow 가 덮음 → 부자연. yaml 검수 + 필요 시 게이트에 `path_in_highway_zone` 추가 |
| zone 진입 직후 follow→lane_change transient | 시나리오 H 참고. 한 frame transient OK |
| `locked_stop_candidate` 가 진동 | 0.6m 경계에서 STOP↔FOLLOW 토글 가능. confirm_frames 가 일부 흡수. 검증 8.5 |
| pedestrian on path + 앞차 동시 | path_obstacle_active=True (1번 분기) STOP 우선 |
| traffic_light red + 앞차 | traffic_light_stop_active=True (2번 분기) STOP 우선 |
| 앞차가 1.2m 아주 살짝 안에서 왔다갔다 | confirm_frames 통과 후 follow 진입. 살짝 1.2m 넘어가도 confirm count drop 천천히 (blocking_count_hold_sec). 진동 적음 |
| `follow_target_speed > cruise_target_speed` 오타 | follow 가 cruise 보다 빨라짐 (반대 효과). validate 에서 hard error 안 함 — log warning 정도 |

## 8. 검증 방법

### 8.1 회귀 — `car_follow_enabled: false`

전체 동작이 변경 전과 동일한지 확인. rosbag 재생 + `/longitudinal_cmd` echo:

```bash
ros2 topic echo /longitudinal_cmd | grep -E "command|reason|target_speed"
```

reason=7 (CAR_FOLLOW) 가 한 번도 안 나오면 OK.

### 8.2 핵심 — zone 밖 앞차 시나리오

sim 에서 정지한 앞차를 zone 밖 ego 전방 1.5m 에 배치. ego 가 접근하면서:

| ego→차 거리 | 기대 cmd | reason | target_speed |
|---|---|---|---|
| 1.5m | CRUISE | NONE(0) | 35 |
| 1.1m | CHANGE | CAR_FOLLOW(7) | 15 |
| 0.7m | CHANGE | CAR_FOLLOW(7) | 15 |
| 0.5m | STOP | NONE(0) | 0 |

`/longitudinal_cmd` 시계열 + `/yolo/detections_info` JSON 의 `s_obs - car_s` 같이 보면서 확인.

### 8.3 zone 게이트 — lane_change_zone 안 앞차

lane_change_zone (또는 highway_zone, invariant 상 동일) 안에서 앞차 시나리오:
- `_car_follow_active = False` 확인
- reason=7 미발화 확인
- 기존 lane_change 동작 (LANE_CHANGE) 정상 발화 확인

### 8.4 yaml invariant 검수 — `highway_node_ranges ⊂ lane_change_node_ranges`

게이트 단순화 (`_lane_change_trigger_ready()` 단독) 가 안전한지 검수. `sim_lane_change.yaml`, `lab_lane_change.yaml` 둘 다:

```bash
# 단순 cross-check: highway 의 모든 (a,b) pair 가 lane_change 의 어떤 pair (c,d) 에 대해
# c <= a AND b <= d 만족하는지 확인
python3 -c "
import re
def parse(s): return [(int(a), int(b)) for a, b in zip(s.split()[::2], s.split()[1::2])]
lc = parse('151 163 165 176 305 316 319 330 349 365 370 389 444 462 463 482 483 501 502 520')
hw = parse('444 462 483 501 464 482 502 520')
for a, b in hw:
    if not any(c <= a and b <= d for c, d in lc):
        print(f'INVARIANT VIOLATION: ({a},{b}) not subset of any lc range')
        break
else:
    print('OK: hw subset of lc')
"
```

위반 시 plan §7 엣지 케이스 처리 (게이트 확장).

### 8.5 결합 — crosswalk + 앞차

crosswalk_active 일 때 reason=4 (CROSSWALK), target_speed=15 (변경). follow 분기 미발화 확인. crosswalk 통과 후 zone 밖에서 앞차 남아 있으면 reason=7 (CAR_FOLLOW), target_speed=15 (동일) 로 전환.

### 8.6 노이즈 robust — 진동 관찰

`car_stop_s_max_m` 경계(0.6m) 에서 ego 정지. `locked_stop_candidate` 가 frame 마다 깜박이는지(`/obstacle_roi_debug` JSON), STOP↔FOLLOW 토글이 발생하는지 확인. 진동 시 후속 작업 항목으로 기록 (hysteresis 추가).

### 8.7 longitudinal_controller 호환

`/longitudinal_cmd` 의 reason=7 을 받았을 때 controller 가 정상적으로 target_speed 추종하는지 확인. 기존 reason=4(CROSSWALK), reason=5(HIGHWAY) 와 같은 CHANGE+target_speed 경로라 별도 처리 없을 것 — 단, controller 가 reason 별 분기를 한다면 7 추가 등록 필요. 사전 grep:

```bash
grep -rn "REASON_HIGHWAY_PROFILE\|REASON_CROSSWALK\|REASON_CAR_FOLLOW" \
  src/longitudinal_controller src/global_control 2>/dev/null
```

reason 가 read-only 로 logging 만 한다면 reason=7 추가 등록만 (또는 default 처리 확인).

## 9. 단계별 적용 순서

1. **(메시지)** `LongitudinalCommand.msg` 에 `REASON_CAR_FOLLOW=7` 추가 → `colcon build --packages-select seame_msgs`. 빌드 OK 확인.
2. **(상수 sync)** state_tracker.py 에 `LONGITUDINAL_REASON_PARKING=6`, `LONGITUDINAL_REASON_CAR_FOLLOW=7` 추가. 빌드.
3. **(config)** config.py + 두 yaml 에 `follow_target_speed`, `car_follow_enabled: false` 로 일단 추가. 빌드 + 실행 → 회귀 안전성 확인 (검증 8.1).
4. **(분기)** state_tracker.py `_car_follow_active` + `build_longitudinal_decision` 분기 추가. 빌드.
5. **(활성)** yaml `car_follow_enabled: true` 로 전환. sim 검증 8.2, 8.3, 8.5, 8.6 수행. zone 게이트 (8.3) 가 핵심. yaml invariant 도 같이 점검 (8.4).
6. **(controller)** longitudinal_controller 호환성 확인 (검증 8.7). 필요 시 reason 매핑 추가.
7. **(실차)** lab yaml 의 `follow_target_speed` 튜닝 (cruise 의 40~50% 시작). 실차 검증.

각 단계 후 빌드 통과 + 회귀 OK 기준으로 끊기. 1~3 까지는 동작 변화 없음.

## 10. 도입하지 않은 옵션

| 옵션 | 도입 안 한 이유 |
|---|---|
| 거리 비례 ramp (linear/quadratic lerp) | 1/10 스케일 + 0.6m 윈도우에서는 step 과 거동 차이 미미. 튜닝 비용만 증가. 실차에서 abrupt 거동 거슬리면 후속에서 추가 |
| Hysteresis (enter 1.2m, exit 1.25m) | `car_blocking_confirm_frames` 가 이미 noise 흡수. 진동 관찰(8.6) 후 필요 시 추가. 1차에 미리 넣으면 튜닝 변수 1 개 더 |
| highway_zone 에서도 follow 발화 | highway 구간은 사실상 lane_change_zone (yaml `highway_node_ranges ⊂ lane_change_node_ranges`). 추월이 의도된 거동이라 follow 가 cruise/highway 를 덮으면 lane_change 시작 직전 부자연스러운 감속 발생 → 미발화로 결정 |
| `path_in_highway_zone` 명시 체크 (`in_lc_zone or in_hw_zone`) | 현재 yaml invariant 로 lc_zone 단독 체크면 충분. 추가 OR 조건은 noise. invariant 깨지면 그때 추가 (§7 엣지 케이스) |
| highway_mode flag 기반 게이트 (path_in_lane_change_zone 대신) | highway_mode 는 sign hit OR zone edge OR 결합 + idempotent guard 라 zone 밖에서도 표지판으로 ON 일 수 있음. follow 의 의도는 "물리적으로 lane_change 가능 영역 안인지" 라 path 기반 zone 직접 사용이 일관 |
| v_rel 기반 ACC (locked_s_obs 시계열 LPF) | step 만으로 부족할 때 후속. 거동 자연스러움 ↑ 이지만 LPF 시정수 1 개 추가 |
| `/perception/tracked_objects` 의 velocity 사용 | use_tracked_objects=False 가 현재 default (Phase 1 미완성). step 만 필요해서 tracker 의존성 도입 과함 |
| 새 LONGITUDINAL_COMMAND_FOLLOW 추가 | controller 가 새 command 처리 추가 필요. CHANGE+target_speed 패턴(crosswalk/highway) 재사용이 호환성 ↑ |
| follow 영역 별도 파라미터 (`follow_s_min`, `follow_s_max`) | 현재 `car_blocking_s_max_m`(1.2m), `car_stop_s_max_m`(0.6m) 가 자연스러운 경계. 새 파라미터 도입 시 셋이 일관 안 되면 디버깅 ↑ |
| zone 토픽 valid=False 시 follow 차단 | 보수적 설정. 현재 plan 은 zone 미수신 ↔ "두 zone 밖" 으로 해석 (감속 측 안전). 실차에서 zone 토픽 끊김 빈번하면 후속 검토 |

### 10.1 후속 작업으로 미룬 항목 (이 plan 의 범위 밖)

| 후속 항목 | 미룬 이유 |
|---|---|
| **Highway-aware lane_change 트리거 거리** (`highway_car_blocking_s_max_m: 2.0` 등) | 본 plan 은 zone 밖 follow 만 다룸. highway zone 안에서 lane_change 가 더 멀리서 시작하도록 하는 분기는 별도 plan 필요. car_follow 게이트는 영향 없음 (`_lane_change_trigger_ready()` 그대로 작동) → 두 작업 독립 진행 가능 |
| **Perception path projection 분리** (`_extract_vehicle_obstacles` 모듈화) | 현재 obstacle_roi_filter 가 detection + projection + 의사결정 한 노드. zone-aware 게이트나 v_rel 추정 추가 시 분리 가치 ↑. 지금 잘 동작하므로 미룸 |
| **`car_max_range_m` 의 path 거리 기반 변환** | 현재 유클리드 prefilter 라 곡선 영역에서 약간의 차이. BFMC 트랙 곡률 반경 ≫ 1.6m 라 무시 가능. 필요 시 후속에서 path-based prefilter 또는 통합 |

## 11. 한 줄 요약

`build_longitudinal_decision` 의 STOP 게이트와 highway 사이에 `_car_follow_active(cfg)` 분기 1 개를 추가해, **lane_change_zone 밖 + 앞차 blocking_confirmed + 0.6m STOP 영역 밖** 일 때만 `cruise_target_speed` 대신 `follow_target_speed`(예: 15cm/s) 로 일정 감속하며 따라가게 한다. yaml invariant `highway_node_ranges ⊂ lane_change_node_ranges` 덕분에 highway zone 도 자동 차단되어 게이트는 기존 `_lane_change_trigger_ready()` 단독 사용 (기존 `_locked_obstacle_stop_active` 와 동일 패턴). `car_follow_enabled: false` 로 끄면 현재 동작과 100% 동일하므로 회귀 안전.
