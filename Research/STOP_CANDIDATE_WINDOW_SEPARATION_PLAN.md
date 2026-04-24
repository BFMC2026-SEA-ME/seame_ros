# stop_candidate window 분리 구현 계획

## 0. 문서 목적

lane_change 트리거와 stop 트리거가 동일한 `blocking_candidate` 플래그(=`car_blocking_s_max_m` 윈도우)를 공유해 **zone 밖에서 정지가 너무 멀리서(현재 1.2 m) 걸리는** 문제를 해결하기 위한 구현 계획.

목표: **lane_change는 1.2 m 윈도우 유지**, **stop은 0.8 m 이내일 때만 트리거**.

---

## 1. 현상 정리 (Root cause)

### 1.1 현재 데이터 흐름

1. **ROI 판정** @ `obstacle_roi_filter.py:1269-1273`
   ```python
   blocking_candidate = bool(
       in_current_lane
       and s_center >= blocking_window_start_s    # ego_s + car_min_s_ahead_m
       and s_center <= blocking_window_end_s      # ego_s + car_blocking_s_max_m (1.2m)
   )
   ```
2. **VehicleObstacle 구성** @ `obstacle_roi_filter.py:1295-1296`
   ```python
   blocking_candidate=bool(blocking_candidate),
   stop_candidate=bool(blocking_candidate),   # ← 그냥 복사, 의미 분리 안됨
   ```
3. **locked_obstacle 갱신** @ `obstacle_roi_filter.py:1474-1499` (`_apply_obstacle_trigger`)
   - `best`(= `_latest_blocking_vehicle`)가 있으면 `state.locked_*` 필드 갱신.
   - `best.stop_candidate`은 **읽히지도 않고** `FilterState`에 기록 안 됨.
4. **ObstacleState 발행** @ `obstacle_roi_filter.py:2117-2138`
   ```python
   msg.blocking_candidate = bool(not st.locked_passed)
   msg.stop_candidate = False    # ← 하드코딩, dead field
   ```
5. **소비 (obstacle_path_patcher.py)**
   - lane_change(zone 내): `obstacle_path_patcher.py:615` — `obs.blocking_candidate`로 shift 방향 결정.
   - stop(zone 외): `obstacle_path_patcher.py:258-262` `_timer_cb` — `_locked_obstacle_patchable` 통과 + zone 밖이면 즉시 `_build_stop_path()`.
     → **현재 stop_candidate 값을 전혀 보지 않고**, locked obstacle이 있기만 하면 stop path를 만든다. 결과: 1.2 m에서 감속 시작.

### 1.2 수정 방향 요약

- **ROI 윈도우(=locked obstacle 감지 범위)는 그대로 1.2 m**. lane_change는 이 정보가 필요.
- `stop_candidate`을 `blocking_candidate`에서 derive해 **0.8 m 이내**일 때만 True로.
- `FilterState`에 `locked_stop_candidate` 추가, publish 시 이 값을 사용.
- `obstacle_path_patcher`가 stop 분기를 `obs.stop_candidate`로 게이팅.

결과:

| 장애물 거리 | zone 안 | zone 밖 |
|---|---|---|
| > 1.2 m | 반응 없음 | 반응 없음 |
| 0.8 ~ 1.2 m | shift patch로 회피 | **주행 유지 (변화점)** |
| ≤ 0.8 m | shift patch 유지 | stop_path 발행 |

---

## 2. 영향 파일 목록

| # | 파일 | 변경 유형 |
|---|---|---|
| 1 | `src/perception_2/scripts/obstacle_roi_filter/config.py` | default + gp 로더 + validator |
| 2 | `src/perception_2/params/obstacle_roi_filter.yaml` | 파라미터 값 추가 |
| 3 | `src/perception_2/scripts/obstacle_roi_filter/state_tracker.py` | `FilterState` 필드 1개, `clear_locked_obstacle` 1줄, `set_locked_obstacle` 1줄 |
| 4 | `src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py` | ① L1296 derivation, ② `_apply_obstacle_trigger`에 필드 기록, ③ L2130 publish 교체 |
| 5 | `src/planning_2/scripts/obstacle_path_patcher.py` | `_timer_cb`의 `stop_valid` 조건에 `stop_candidate` 추가 |

`msg/msg/ObstacleState.msg`는 이미 `bool stop_candidate` 필드가 선언돼 있어 **변경 불필요**.

---

## 3. 변경 상세 (파일별)

### 3.1 `config.py`

**3.1.1 default 추가** (class `ObstacleRoiFilterConfig` 내부, `car_blocking_s_max_m` 바로 아래)

```python
# ---- vehicle-on-path reasoning ----
...
car_blocking_s_max_m: float = 2.00
car_stop_s_max_m: float = 0.80        # NEW: stop은 이 거리 이내일 때만 트리거
...
```

**3.1.2 `load_config` gp 호출 추가** (`car_blocking_s_max_m=...` 라인 바로 아래, 대략 L352)

```python
car_blocking_s_max_m=float(gp("car_blocking_s_max_m")),
car_stop_s_max_m=float(gp("car_stop_s_max_m")),
```

**3.1.3 `validate_config` 추가** (기존 `car_blocking_s_max_m` 검증 블록 바로 아래, 대략 L464 부근)

```python
if cfg.car_blocking_s_max_m < cfg.car_min_s_ahead_m:
    raise ValueError("car_blocking_s_max_m must be >= car_min_s_ahead_m")
if cfg.car_stop_s_max_m < cfg.car_min_s_ahead_m:
    raise ValueError("car_stop_s_max_m must be >= car_min_s_ahead_m")
if cfg.car_stop_s_max_m > cfg.car_blocking_s_max_m:
    raise ValueError(
        "car_stop_s_max_m must be <= car_blocking_s_max_m "
        "(stop 창은 blocking 창의 부분집합이어야 한다)"
    )
```

의도: stop 창이 blocking 창을 초과하면 "감지 안 된 차도 stop 시도"하는 모순이 생기므로 ValueError.

---

### 3.2 `obstacle_roi_filter.yaml`

**위치**: `# vehicle-on-path reasoning` 섹션의 `car_blocking_s_max_m: 1.2` 바로 아래 (대략 L110)

```yaml
    car_blocking_s_max_m: 1.2
    car_stop_s_max_m: 0.8        # stop 트리거 거리: ego 기준 0.8 m 이내일 때만 정지
```

실차 튜닝 시 조정 포인트라는 주석을 한 줄 남긴다 (CLAUDE.md 원칙: 이유 1줄만).

---

### 3.3 `state_tracker.py`

**3.3.1 `FilterState` dataclass에 필드 추가** (L52 `front_blocking_vehicle_active: bool = False` 근처, `locked_*` 블록 내부가 자연스러움)

```python
locked_obstacle_active: bool = False
locked_track_id: int = -1
...
locked_passed: bool = False
locked_stop_candidate: bool = False   # NEW: stop 창 안에 들어왔는지
```

**3.3.2 `clear_locked_obstacle`에 리셋 추가** (L151-L174, 기존 block 끝 부근)

```python
st.original_lane_front_clear = False
st.original_lane_clear_count = 0
st.locked_stop_candidate = False    # NEW
```

**3.3.3 `set_locked_obstacle`의 시그니처는 건드리지 않는다.**

이유: `set_locked_obstacle`은 현재 `obstacle_roi_filter.py`의 `_apply_obstacle_trigger`에서 **직접 호출되지 않음**(해당 함수는 `st.locked_*`을 바로 쓰고 있음 — L1476-L1495 참조). `set_locked_obstacle`은 다른 경로(아마 tracker flow)에서만 쓰여 지금 범위에서는 우회 가능. `stop_candidate` 주입은 **3.4.2**에서 처리.

단, `set_locked_obstacle`도 장래에 쓰일 경우를 위해 기본값은 `clear`에서 False로 초기화되므로 안전.

---

### 3.4 `obstacle_roi_filter.py`

**3.4.1 `blocking_candidate`에서 `stop_candidate` derive** (L1269-L1296)

변경 전:
```python
blocking_candidate = bool(
    in_current_lane
    and s_center >= blocking_window_start_s
    and s_center <= blocking_window_end_s
)
if suppress_blocking:
    blocking_candidate = False
...
obstacle = VehicleObstacle(
    ...
    blocking_candidate=bool(blocking_candidate),
    stop_candidate=bool(blocking_candidate),
    ...
)
```

변경 후:
```python
blocking_candidate = bool(
    in_current_lane
    and s_center >= blocking_window_start_s
    and s_center <= blocking_window_end_s
)
if suppress_blocking:
    blocking_candidate = False
# stop은 blocking의 부분집합. ROI 재판정이 아니라 "근접 여부" 1회 비교.
stop_candidate = bool(
    blocking_candidate
    and (s_center - ego_s) <= self.cfg.car_stop_s_max_m
)
...
obstacle = VehicleObstacle(
    ...
    blocking_candidate=bool(blocking_candidate),
    stop_candidate=bool(stop_candidate),
    ...
)
```

주의: `suppress_blocking`이 True면 `blocking_candidate`가 False → `stop_candidate`도 자동으로 False. lane_change 직후 8초간 stop도 같이 억제되는 것이 맞는 의도(suppress는 "방금 lane_change 했다"는 signal이므로).

**3.4.2 `_apply_obstacle_trigger`에서 `locked_stop_candidate` 기록** (L1474-L1499)

변경 전:
```python
if best is not None:
    st.locked_obstacle_active = True
    st.locked_track_id = 0
    st.locked_s_obs = float(best.s_obs)
    ...
    st.locked_obstacle_stale = False
    st.locked_passed = False
    if not st.locked_start_ns:
        st.locked_start_ns = now_ns
```

변경 후 (`st.locked_passed = False` 바로 아래에 한 줄 추가):
```python
if best is not None:
    ...
    st.locked_passed = False
    st.locked_stop_candidate = bool(best.stop_candidate)   # NEW
    if not st.locked_start_ns:
        st.locked_start_ns = now_ns
```

miss 프레임(`best is None`) 시에는 기존 동작과 동일하게 `obstacle_hold_sec` 동안 상태 유지. 이 동안은 `locked_stop_candidate`도 마지막 True/False 값을 유지하는 게 맞다 — 감지가 한 프레임 빠졌다고 정지를 풀면 안 됨(hold 로직과 일관성).

**3.4.3 publish 시 하드코딩 제거** (L2117-L2138)

변경 전:
```python
msg.blocking_candidate = bool(not st.locked_passed)
msg.stop_candidate = False
```

변경 후:
```python
msg.blocking_candidate = bool(not st.locked_passed)
msg.stop_candidate = bool(st.locked_stop_candidate and not st.locked_passed)
```

`and not st.locked_passed`를 추가한 이유: 차량이 옆을 지나친 뒤 `locked_passed=True`가 되면 `blocking_candidate`도 False로 나가므로 `stop_candidate`도 반드시 False가 돼야 일관성이 맞음.

---

### 3.5 `obstacle_path_patcher.py`

**위치**: L257-L262 `_timer_cb` 안의 `stop_valid` 판정

변경 전:
```python
stop_valid = (
    self.stop_outside_zone_enabled
    and not self._in_lane_change_zone
    and self._locked_obstacle_patchable(now_ns)
)
```

변경 후:
```python
stop_valid = (
    self.stop_outside_zone_enabled
    and not self._in_lane_change_zone
    and self._locked_obstacle_patchable(now_ns)
    and self._latest_locked_obstacle is not None
    and bool(self._latest_locked_obstacle.stop_candidate)
)
```

`_latest_locked_obstacle is not None` 가드는 `_locked_obstacle_patchable`에서 이미 이 조건을 검사하지만(L805-L807), 정적 분석기/타입 체커 친화적으로 명시. 런타임 비용 무시 가능.

**Hold 로직은 건드리지 않는다** (L271-L277). `patch_lock_loss_hold_sec` 동안 마지막 stop_path를 유지하는 동작은 "감지 깜빡임 흡수"가 목적이고, `stop_valid`가 False인 프레임이 들어와도 이 hold가 기존처럼 last valid 상태를 연장해 준다. 이게 원하는 동작: 거리 경계(0.8 m)에서 잔떨림으로 stop이 들썩이는 걸 hold가 흡수.

---

## 4. 실행 순서 (작업 분해)

1. **config.py**: default / loader / validator 3곳 수정. 단위 실행으로 `python -c "from obstacle_roi_filter.config import ObstacleRoiFilterConfig; print(ObstacleRoiFilterConfig().car_stop_s_max_m)"`이 0.8 찍는지 확인.
2. **yaml**: `car_stop_s_max_m: 0.8` 추가.
3. **state_tracker.py**: `FilterState` 필드 추가 + `clear_locked_obstacle`에 False 초기화.
4. **obstacle_roi_filter.py**: 3개 포인트 수정 (L1296 derivation, L1495 근처 기록, L2130 publish).
5. **obstacle_path_patcher.py**: `stop_valid` 조건 업데이트.
6. 빌드: `colcon build --packages-select perception_2 planning_2 msg`.
7. 테스트 (§5).

**dependency chain**: 1→2→3→4→5. 중간에 끊고 빌드해도 문제 없음(ObstacleState msg 필드는 기존부터 존재, dead → live로 전환되는 구조이므로 ABI 깨지지 않음).

---

## 5. 검증 방법

### 5.1 파라미터 로드 확인

```bash
ros2 launch perception_2 lab.launch.py &
ros2 param get /obstacle_roi_filter car_stop_s_max_m
# → expect: 0.8
```

### 5.2 ObstacleState 필드 관찰

```bash
ros2 topic echo /planning/locked_obstacle_state \
    --field blocking_candidate,stop_candidate,s_obs
```

정적 시나리오(차를 ego 앞 1.0 m 정도에 놓기):
- 예상: `blocking_candidate=true, stop_candidate=false` (ROI엔 들어오되 stop 창 밖)

차를 0.6 m로 당긴 후:
- 예상: `blocking_candidate=true, stop_candidate=true`

### 5.3 실차 주행 시나리오 (zone 밖)

**시나리오 A**: zone 밖 직선 주행 중 1 m 정도 앞에 정차 차량 배치
- **기대 동작**: 주행 유지하다가 **0.8 m 근처에서 stop_path 발행 → 정지**.
- **회귀 기준**: 기존엔 1.2 m부터 감속 시작했던 지점 대비 0.4 m 더 가까이서 정지.

**시나리오 B**: zone 안 1 m 앞 정차 차량
- **기대 동작**: shift patch(회피) 기존과 동일. stop_path는 발행되지 않음.
- **회귀 기준**: lane_change 타이밍/동작에 변화 없어야 함.

**시나리오 C**: 장애물이 0.8 m → 1.2 m 경계를 왕복할 때 (실제로는 거의 없지만 노이즈 케이스)
- hold 로직(`patch_lock_loss_hold_sec`)이 stop_path를 유지 → 감속이 떨리지 않는지 확인.
- 떨리면 `car_stop_s_max_m`에 hysteresis가 필요하다는 신호 (지금은 간단히 0.8 고정).

### 5.4 로그 확인 포인트

- `Obstacle trigger: s=X.XX d=Y.YY` (obstacle_roi_filter.py:1497) — locked 갱신 로그. 1.2 m에서도 찍혀야 함(lane_change용).
- `patch skip: outside lane_change_zone` (obstacle_path_patcher.py:326) — zone 밖에서 shift patch가 skip되는 로그. 기존과 동일해야 함.
- stop_path 발행은 별도 로그 없음 → ObstacleState topic echo로 관찰.

---

## 6. 롤백 계획

모든 변경은 독립적. 문제 발생 시:
- **파라미터 튜닝만으로 되돌리려면**: yaml에서 `car_stop_s_max_m: 1.2`로 세팅 → 기존 동작(1.2 m stop)과 동일.
- **완전 롤백**: 이 PR diff만 revert. msg/ABI 영향 없음.

---

## 7. Open question / 추후 고려

- **stop hysteresis**: 0.8 m 경계에서 떨림이 관측되면 `car_stop_s_exit_m`(예: 0.9)을 추가해 `locked_stop_candidate` latch. 지금은 hold 로직이 흡수 가능하다고 가정하고 미포함.
- **set_locked_obstacle 정합성**: 현재 이 함수를 통한 경로가 실제로 사용되는지 확인 필요(§3.3.3). 사용되면 인자에 `stop_candidate: bool`을 추가해야 필드가 제대로 세팅됨. 일단 별도 확인 후 필요 시 후속 patch.
- **차량 길이 보정**: 지금은 `s_obs`(중심점 기반) 거리를 비교. 장래에 box front(`s_obs - 0.5 * car_box_length_m`)로 바꾸면 정지 지점이 더 정확해짐. stop_outside_zone_margin_m가 이미 1.0 m이므로 현재 중심 기준으로 충분.
