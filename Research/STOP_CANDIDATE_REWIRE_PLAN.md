# `stop_candidate` 재배선(rewire) 계획

작성일: 2026-04-28
대상 노드: `obstacle_roi_filter` (perception_2)
관련 이전 문서: [`STOP_CANDIDATE_WINDOW_SEPARATION_PLAN.md`](https://) (커밋 `bcb176d`에 포함된 원래 계획 — 일부만 구현되고 소비자가 사라져 dead-field로 남음)

---

## 0. 한 줄 요약

**`car_stop_s_max_m`(0.6m) 윈도우를 실제 STOP 결정에 다시 연결한다.**
현재는 `stop_candidate`가 derive되어 `ObstacleState.stop_candidate`로 발행되지만, **소비자가 없는 dead field**다. zone 밖 STOP은 여전히 `car_blocking_s_max_m`(1.2m) 윈도우만으로 결정된다. 이를 `_locked_obstacle_stop_active()`가 `locked_stop_candidate`를 게이트하도록 한 군데 수정한다.

---

## 1. 배경 / Root cause

### 1.1 원래 의도 (커밋 `bcb176d` 시점)

원 계획서의 분기표:

| 거리 | zone 안 | zone 밖 |
|---|---|---|
| > `car_blocking_s_max_m` (1.2m) | 반응 없음 | 반응 없음 |
| 0.6 ~ 1.2m | shift patch로 회피 | **주행 유지(=cruise)** |
| ≤ `car_stop_s_max_m` (0.6m) | shift patch 유지 | **stop_path 발행** |

소비자: 당시 존재하던 `planning_2/scripts/obstacle_path_patcher.py`가 `obs.stop_candidate`을 보고 stop_path 발행을 게이트.

### 1.2 그 사이에 일어난 변경

1. `obstacle_path_patcher.py`가 저장소에서 사라졌고(grep 0건), patch 책임이 [`global_planning.cpp`](src/planning/src/global_planning.cpp)로 이동했다.
2. [`global_planning.cpp:2817`](src/planning/src/global_planning.cpp#L2817)에 명시적인 코멘트:
   > `// Zone 밖이면 patch 생성 안 함 (stop_path 기능은 버림 — LongitudinalCommand STOP으로 대체)`
   → **stop_path 컨셉 자체가 폐기**되고, "zone 밖 정지"는 `obstacle_roi_filter`가 직접 발행하는 `LongitudinalCommand STOP`이 책임진다.
3. 그러나 `_locked_obstacle_stop_active()`([state_tracker.py:437-454](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L437-L454))는 이 마이그레이션 과정에서 **`locked_stop_candidate`를 보도록 업데이트되지 않았다.**

### 1.3 현재 상태 (2026-04-28)

| 단계 | 코드 위치 | 상태 |
|---|---|---|
| stop window derive | [obstacle_roi_filter.py:1159-1162](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1159-L1162) | ✓ 정상 (`car_stop_s_max_m`로 비교) |
| `VehicleObstacle.stop_candidate` 기록 | [obstacle_roi_filter.py:1183](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1183) | ✓ |
| `state.locked_stop_candidate`로 복사 | [obstacle_roi_filter.py:1381](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1381) | ✓ |
| `ObstacleState.stop_candidate` 발행 | [obstacle_roi_filter.py:2018](src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L2018) | ✓ 발행은 됨 |
| **STOP 결정에서 소비** | [state_tracker.py:437-454](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L437-L454) | ✗ **미연결 (이번 패치 대상)** |
| 외부 소비자 (`global_planning.cpp` 등) | grep 0건 | ✗ 없음 |

→ 결과적으로 `car_stop_s_max_m`은 dead-field. 사용자 관찰("그냥 `car_blocking_window`로만 작동하는 듯")이 정확하다.

---

## 2. 목표 거동 (수정 후)

`blocking_vehicle_stop_outside_zone_enabled: true`이고 zone 밖일 때:

| 차량 거리 (s_obs - ego_s) | locked_obstacle_active | locked_stop_candidate | longitudinal | lateral |
|---|---|---|---|---|
| > 1.2m | False | False | CRUISE | KEEP_LANE |
| 0.6 ~ 1.2m | True (window 안) | **False** | **CRUISE (변화점)** | KEEP_LANE |
| ≤ 0.6m | True | **True** | **STOP** | KEEP_LANE |

zone 안에서는 `_lane_change_trigger_ready()`가 True를 반환해 STOP이 자동 해제되고 lane_change로 넘어가는 기존 분기 그대로 유지.

---

## 3. 영향 파일

| # | 파일 | 변경 |
|---|---|---|
| 1 | [`src/perception_2/scripts/obstacle_roi_filter/state_tracker.py`](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py) | `_locked_obstacle_stop_active()` 마지막 return에 `locked_stop_candidate` 게이트 추가 |
| 2 | [`src/perception_2/params/obstacle_roi_filter.yaml`](src/perception_2/params/obstacle_roi_filter.yaml) | `car_stop_s_max_m: 0.55` → `0.6` |

config 신규 없음. 메시지 변경 없음. 외부 노드 변경 없음.

---

## 4. 변경 상세

### 4.1 `state_tracker.py:437-454`

**Before:**

```python
def _locked_obstacle_stop_active(self, cfg) -> bool:
    st = self.state
    if not bool(getattr(cfg, "blocking_vehicle_stop_outside_zone_enabled", False)):
        return False
    if self._lane_change_trigger_ready():
        return False
    confirm_frames = max(1, int(getattr(cfg, "car_blocking_confirm_frames", 3)))
    blocking_confirmed = st.front_blocking_count >= confirm_frames
    return bool(st.locked_obstacle_active) or blocking_confirmed
```

**After:**

```python
def _locked_obstacle_stop_active(self, cfg) -> bool:
    st = self.state
    if not bool(getattr(cfg, "blocking_vehicle_stop_outside_zone_enabled", False)):
        return False
    if self._lane_change_trigger_ready():
        return False
    confirm_frames = max(1, int(getattr(cfg, "car_blocking_confirm_frames", 3)))
    blocking_confirmed = st.front_blocking_count >= confirm_frames
    # blocking 윈도우(car_blocking_s_max_m, 1.2m) 안이라고 즉시 STOP하지 않는다.
    # car_stop_s_max_m(0.6m) 안쪽에 들어와 stop_candidate=True일 때만 STOP.
    # 그 사이 거리(0.6~1.2m)는 cruise 유지.
    if not (bool(st.locked_obstacle_active) or blocking_confirmed):
        return False
    return bool(st.locked_stop_candidate)
```

핵심: 함수의 의미가 "**blocking 확정 + stop window 안**"으로 좁혀진다. 함수 이름은 그대로 두어도 의미와 일치한다.

### 4.2 변경하지 않는 것 (의도적으로)

- `_lane_change_trigger_ready()` 분기: zone 안 거동은 변경 없음.
- `lane_change_needed`: 여전히 `blocking_confirmed`(=1.2m 윈도우 기반) AND zone trigger ready로 결정. lane change 트리거 거리는 줄이지 않는다.
- `locked_stop_candidate`의 hold/clear 로직: 기존 `_apply_obstacle_trigger`가 매 프레임 best.stop_candidate로 덮어쓰고, detection miss 시 `obstacle_hold_sec` 동안 마지막 값이 유지된다 — 이 거동을 유지한다.
- `msg.stop_candidate` 발행: 변경 없음 (외부 소비자가 추후 생길 가능성을 위해 그대로 둔다).
- `car_stop_s_max_m` lab yaml 값을 0.55 → **0.6**으로 이번 patch에 함께 반영. config default(0.80) 및 sim yaml(미설정)은 변경하지 않음. 추가 튜닝은 별도 단계.

---

## 5. 엣지 케이스 / 리스크

### 5.1 경계에서 hysteresis (가장 중요)

**현상:** 차가 0.6m 경계에서 진동하면 `stop_candidate`가 프레임마다 깜박일 수 있다 → STOP/CRUISE oscillation.

**완화책 (현재 구조에 이미 존재):**
- `_apply_obstacle_trigger`에서 detection miss 시 `obstacle_hold_sec`(default 0.4s, 기존 코멘트에 4초로 표기되어 있으나 config default는 0.4) 동안 `locked_stop_candidate` 마지막 값 유지.
- 그러나 detection이 살아있는 상태에서 거리만 경계를 왔다갔다 하면 hold가 도와주지 못한다.

**판단:**
- 1차 적용에서는 추가 hysteresis 없이 배포해 실차에서 진동 여부 관찰.
- 진동이 관찰되면 후속 패치로 enter/exit 분리 (예: `car_stop_s_enter_m=0.6`, `car_stop_s_exit_m=0.75`) 또는 `stop_candidate_hold_sec` 추가.
- 본 patch에 hysteresis를 미리 넣지 않는 이유: 진동이 실제 발생하는지 검증 전이라 over-engineering 위험. CLAUDE.md "큰 리팩토링보다 작은 patch" 원칙.

### 5.2 STOP에서 빠져나오는 조건

- 차량이 0.6m 이내에서 사라지면 → `locked_obstacle_active`는 hold 동안 True 유지하지만, `locked_stop_candidate`는 다음 프레임의 best.stop_candidate(없으면 직전값)로 갱신.
- detection이 완전히 끊긴 경우 hold 만료까지 STOP 유지 → 안전 측 거동.
- 차량이 옆 차선으로 빠지면 `in_current_lane=False`라 best가 None이 되고 hold 만료 후 자연 해제.

### 5.3 `car_stop_s_max_m` 미설정 시

- `obstacle_roi_filter_sim.yaml`에는 `car_stop_s_max_m`이 없다 (lab.yaml은 0.6 설정). config default(0.80)가 적용된다.
- sim에서 패치 적용 후 거동 변화가 lab과 다를 수 있음 → 검증 시 sim/lab 모두 확인.
- 필요 시 sim yaml에도 명시적으로 값 추가 (선택, 별도 PR).

### 5.4 `front_blocking_count` 경로

- 현재 STOP 진입 조건은 `(locked_obstacle_active OR blocking_confirmed)`였다. 이번 변경 후에도 OR 양쪽 모두 stop_candidate 게이트를 거친다.
- 만약 detection 흐름에서 `locked_obstacle_active=False`인데 `front_blocking_count`만 차오른 짧은 구간이 있다면 (= detection_cb는 받았지만 trigger 적용 전 timer가 STOP 결정 호출), 그 구간에서도 stop_candidate를 같이 봐야 안전. 코드상 양쪽이 같은 detection 결과로부터 갱신되므로 정합성 유지됨.

### 5.5 zone 진입 직전 짧은 시간

- 차가 1.0m 거리에 있고 zone에 막 진입 직전인 시나리오: STOP에 걸리지 않으므로 zone 진입까지 cruise를 유지. zone 진입과 동시에 lane_change가 트리거된다 — 이게 의도. 변경 전에는 1.0m 단계에서 이미 STOP에 걸려 정지 상태로 zone 진입 → lane_change → 가속 패턴이었다.

---

## 6. 검증 (실차 기준)

CLAUDE.md "실차 테스트 기준의 검증 방법까지 제시" 원칙에 따라.

### 6.1 정적 검증

1. `colcon build --packages-select perception_2` 정상.
2. `python -m py_compile state_tracker.py` 정상.
3. `pytest`(기존 테스트가 있다면) 회귀 0건. (없으면 skip — 이 노드는 unit test 부재 확인 필요)

### 6.2 시뮬 / 데이터 재생 (rosbag) 검증

전제: 차량 1.5m 앞에 정지한 정면 차량이 있는 시나리오 rosbag.

| 케이스 | 입력 | 기대 출력 |
|---|---|---|
| A. 1.5m 정지차, zone 밖 | ego가 정지차로 1.5m → 0.4m로 접근 | `LongitudinalCommand` 0.6m 통과 시점에 STOP 전이 (이전: 1.2m에서 전이) |
| B. 1.0m 정지차, zone 밖 | ego가 1.0m 거리 유지 | STOP 발생 안 함 (이전: STOP) |
| C. 1.5m 정지차, zone 안 | 동일 | 기존과 동일하게 LANE_CHANGE 발생 |

확인 토픽:
- `/perception/longitudinal_command` — command/reason
- `/planning/locked_obstacle_state` — `stop_candidate`, `blocking_candidate`
- 마커: `car_blocking_window_marker_topic`

### 6.3 실차 검증 (Jetson + D455f)

- 환경: 직선 lab 트랙. 정면 차량 모형 1대.
- 시나리오 1 (zone 밖, 정지차 5m 멀리 → 접근): 예상은 0.6m 전까지 cruise 유지, 0.6m에서 정지. 현재 코드는 1.2m에서 정지.
  - **합격 기준**: STOP 진입 시점의 ego→obstacle 거리 ≤ 0.7m (튜닝 마진).
- 시나리오 2 (zone 밖, 0.7~0.9m 거리에서 ego 저속 유지): cruise 유지, STOP 미발생.
- 시나리오 3 (zone 안 진입, 1.5m 정지차): LANE_CHANGE 정상 발생 (회귀 확인).
- 시나리오 4 (경계 진동): ego가 0.55~0.65m를 왕복할 때 `/perception/longitudinal_command` 토픽에서 STOP↔CRUISE 전환 횟수를 30초 동안 기록. **합격 기준**: 분당 5회 이하 전환. 초과 시 hysteresis 후속 작업 트리거.

### 6.4 로깅 보강 (선택)

`_locked_obstacle_stop_active()` 진입/이탈 시 throttled INFO 로그 1줄 추가하면 디버깅 편함:

```python
# 함수 마지막 return 직전에:
self_logger... (state_tracker는 logger 없으므로 obstacle_roi_filter 호출부에서 한 번 wrap)
```

→ state_tracker는 로거가 없어 깔끔하게 안 들어가므로 이번 patch에선 생략. 필요시 별도 PR.

---

## 7. 롤백

- 단일 메서드의 단일 return 변경이라 롤백은 그 함수의 마지막 줄을 원복하면 끝.
- yaml 변경 없음 → 설정 호환성 문제 없음.
- 외부 노드 인터페이스 변경 없음 → graceful 롤백.

---

## 8. 후속 작업 (이번 patch 범위 밖)

1. **Hysteresis**: 위 6.3 시나리오 4 결과에 따라 `stop_candidate` enter/exit 분리 또는 hold 추가.
2. **sim yaml 정렬**: `obstacle_roi_filter_sim.yaml`에 `car_stop_s_max_m` 명시.
3. **dead field 정리 또는 활용**: `msg.stop_candidate`을 외부에서도 활용할지 (예: HMI/로깅) 결정 후 문서화. 활용 안 하면 deprecation 표시.
4. **튜닝**: lab yaml `car_stop_s_max_m: 0.6` 값이 실차에서 적정한지 확인. 차폭/제동거리 고려해 0.5~0.8 범위에서 조정.

---

## 9. 작업 순서 (1회 PR 가정)

1. `state_tracker.py:_locked_obstacle_stop_active` 1줄 수정.
2. `colcon build`.
3. rosbag 재생 (시나리오 A/B/C) — 토픽 비교.
4. 실차 시나리오 1~4 — STOP 진입 거리 측정 + 진동 카운트.
5. 결과를 본 문서 §10에 기록 후 머지.

---

## 10. 검증 결과 (테스트 후 채워 넣기)

- [ ] colcon build OK
- [ ] rosbag A: STOP 진입 거리 = ___ m
- [ ] rosbag B: STOP 미발생 = ___ (true/false)
- [ ] rosbag C: LANE_CHANGE 정상 = ___ (true/false)
- [ ] 실차 시나리오 1: STOP 진입 거리 = ___ m
- [ ] 실차 시나리오 4: 전환 횟수/분 = ___
- [ ] 후속 작업 필요 여부: ___
