# Highway lane_change 시 속도 강하 계획

작성일: 2026-05-05
작성자: jjangddung
대상 브랜치: main

본 plan은 CLAUDE.md 4원칙(Think Before Coding / Simplicity First / Surgical Changes / Goal-Driven Execution)에 맞춰 작성됨.

---

## 1. 문제 정의

### 1-1. 실차 증상 (lab)

Highway zone에서 전방 정적 장애물 회피용 `lane_change`가 트리거돼도 차량 속도가 highway 목표(lab 40 / sim 45) 그대로 유지되어 횡방향 회피 기동 중 차체가 흔들리고 회피 실패 위험.

### 1-2. Root cause (코드 경로)

1. `state_tracker.py :: build_longitudinal_decision()` — `highway_mode`이면 무조건 `LONGITUDINAL_REASON_HIGHWAY_PROFILE` + `highway_target_speed` 발행. ([state_tracker.py:563-569](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L563-L569))
2. `lane_change_needed`는 `build_lateral_decision()`에서만 처리 — longitudinal과 coordination 없음. ([state_tracker.py:585-589](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L585-L589))
3. `global_control_node.cpp` — `COMMAND_CHANGE + REASON_HIGHWAY_PROFILE` 수신 시 `effective_min_speed`를 highway target으로 끌어올림(= 속도 floor 상승). 이후 `target_v = clamp(scaled, effective_min_speed, max_speed_)`로 잠겨 lane_change 중에도 ≥ highway_target_speed로 주행. ([global_control_node.cpp:2029-2075](src/control/src/global_control_node.cpp#L2029-L2075))

결과: highway 안에서 lane_change 발생 시 lateral은 회피 / longitudinal은 가속 유지 → 회피 실패.

---

## 2. 가정 (Assumptions)

본 plan이 의존하는 시스템 사실. 틀리면 plan을 다시 봐야 함.

| # | 가정 | 근거/리스크 |
|---|------|-----------|
| A1 | D455f obstacle 감지 결과는 noisy하여 `lane_change_hit`이 깜빡일 수 있음 | 기존 `apply_lane_change_hold` latch가 깜빡임을 흡수 |
| A2 | global pose는 흔들릴 수 있어 "lane_change 완료 = lateral offset 임계 이하 복귀" 같은 신호 신뢰도가 낮음 | → 본 v1은 시간 기반 hold만 사용. 완료 기반은 § 9로 분리 |
| A3 | `cruise_target_speed`(35.0)은 highway(40/45)보다 충분히 낮아 lane_change 시 의도한 감속을 줌 | lab/sim 양쪽 yaml에서 35.0으로 설정됨 |
| A4 | control 노드의 floor 로직은 `REASON_HIGHWAY_PROFILE`에만 적용됨 | 코드 직접 확인됨 ([global_control_node.cpp:2029-2075](src/control/src/global_control_node.cpp#L2029-L2075)) — 변경되면 § 4-1 분기 무력화됨 |
| A5 | lane_change 기동의 worst-case 지속 시간은 4초 미만이라 가정 (잠정) | **측정 안 됨**. § 6 task 6에서 실측 후 4.0초 hold 적합성 사후 검증 |
| A6 | 첫 lane_change command 발행 시 시작되는 8초 `blocking_suppress_after_lane_change_sec` 윈도가 만료된 hold의 재연장을 막음 | 코드 동작상 사실. § 5-1에서 hold 자체를 늘려 우회 |

---

## 3. 목표 및 성공 기준

### 3-1. 행동 목표
- highway zone에서 `lane_change_needed=True` 동안 highway floor를 풀고 cruise 속도(35.0)로 떨어뜨림.
- hold 만료 후 자동으로 highway profile(40~45) 복귀.

### 3-2. 측정 가능한 성공 기준 (Goal-Driven Execution)

검증은 **요청 속도(`/longitudinal_command.target_speed`)** 와 **실제 cmd(actuator 최종 속도)** 를 분리해서 본다. control 노드의 ramp-rate(`speed_cmd_max_down_per_s`)·필터 때문에 요청만 떨어져도 cmd는 일정 시간 위에 머무름.

| # | 기준 | 측정 신호 |
|---|------|-----------|
| S1 | trigger 시점 ≤ 0.1초 안에 요청이 35.0으로 변경 | `/longitudinal_command` `reason=0`, `target_speed=35.0` |
| S2 | trigger 시점부터 ≤ 2.0초 안에 cmd가 35 ± 1로 settling | `speed_dbg cmd` 또는 Ackermann.speed |
| S3 | hold 동안 cmd가 38 이상으로 튀지 않음 (filter overshoot 마진) | 같음 |
| S4 | hold 만료 후 ≤ 1.0초 안에 highway profile 복귀 | `reason=5`, `target_speed=40~45` |
| S5 | lab 영상 기준 회피 시 차선 침범/접촉 없음 | 영상 |

S1만 만족하고 S2가 깨지면 "요청은 들어갔지만 차는 안 느려진" 상태 — 실패로 간주.

---

## 4. 변경 범위 (Surgical Changes — 코드 1 + yaml 2)

### 4-1. `src/perception_2/scripts/obstacle_roi_filter/state_tracker.py`

`build_longitudinal_decision()` 내 `highway_mode` 분기 직전에 lane_change 분기 1개 추가.

```python
# 순서: STOP-related → crosswalk → car_follow → [lane_change] → highway → cruise

if st.lane_change_needed:
    return LongitudinalDecision(
        command=LONGITUDINAL_COMMAND_CHANGE,
        reason=LONGITUDINAL_REASON_NONE,    # highway floor 우회
        highway_mode=st.highway_mode,       # 디버그/관측 보존
        target_speed=float(cfg.cruise_target_speed),
    )
```

**왜 `REASON_NONE`** — 가정 A4 기반. control은 `REASON_HIGHWAY_PROFILE`만 floor를 끌어올리므로 `NONE`이면 `requested_speed = target_speed`만 반영되어 35가 그대로 들어감. msg 정의 / control 변경 0.

**왜 `cruise_target_speed` 재사용** — A3 기반. 신규 yaml 필드 추가는 두 yaml + `config.py` 동시 수정 → 변경 면적만 키움 (Simplicity First). 35로 부족하면 그때 신설 (§ 9).

### 4-2. `obstacle_roi_filter.yaml` / `obstacle_roi_filter_sim.yaml`

`lane_change_max_hold_sec`: **2.0 → 4.0** (양쪽 yaml 동일).

근거 § 5-1. `config.py` default(2.0)는 yaml override의 fallback이라 그대로 둠.

---

## 5. 엣지 케이스 처리

### 5-1. lane_change hold 구간 — 시간 기반 4초

**시간 기반 latch를 v1으로 채택한 이유** (Think Before Coding — alternative 명시):
- 횡방향 완료 기반 hold(rejoin / lane_change zone 이탈 신호)가 의미적으로는 더 정확.
- 그러나 가정 A2(global pose 흔들림) 때문에 신호 자체에 hysteresis가 필요 → 별도 설계 필요.
- 신규 신호 도입은 변경 면적·디버깅 표면 증가 (Simplicity First).
- v1은 가장 작은 patch로 동작 확보 우선. 4초로도 부족하면 § 9에서 완료 기반으로 이전.

**hold 2.0 → 4.0인 이유**:
- 기존 2.0초는 trigger 시작 기준 시간 latch. 가정 A1·A2 환경에서 lane_change 기동이 2초를 넘으면 차가 아직 옆에 있는데 속도 branch가 만료되어 highway profile이 부활.
- 가정 A6에 따라 만료된 hold를 새 blocking 감지로 재연장하는 경로가 막혀 있음 → **한 번 hold 안에 회피가 끝나야만 함** → hold 자체를 늘릴 수밖에 없음.
- 4.0은 **측정 전 잠정값** (가정 A5). § 6 task 6에서 lab/sim 실측 분포 → 95th percentile + 0.5초 margin으로 재조정. 측정 결과 "2.5초면 충분"이면 다시 줄일 수 있음.
- 부작용: hold 만료 후 highway 복귀가 최대 ~2초 늦어짐. 본 v1은 lateral 안정성 우선이므로 수용.

### 5-2. lane_change 트리거 직후 oscillation
가정 A1 환경이지만 `apply_lane_change_hold`가 이미 latch. 추가 hysteresis 불필요.

### 5-3. lane_change ↔ STOP 충돌
STOP 계열(`stop_required`, traffic light stop, crosswalk stop, car_stop)이 lane_change 분기보다 **앞**에 위치. 현재 구조 유지 시 STOP > lane_change > highway 보장.

### 5-4. lane_change ↔ car_follow (원안 정정)

**원안의 잘못**: "둘 다 active면 follow 15가 적용"이라는 주장은 거짓. 코드 확인 결과 `_car_follow_active()`는 lane_change trigger ready일 때 false 리턴, `lane_change_needed` 자체가 trigger를 요구. 두 신호는 동시에 active일 수 없음 → follow=15 fallback 발동 안 함.

**현실 시나리오**: 가까운 동적 차량이 막고 있는 상태에서 lane_change zone 진입 → 본 plan대로면 35가 적용됨 (15 아님).

**v1 결정 — 가드 추가하지 않음** (Simplicity First — "No features beyond what was asked"):
- lab 시나리오에선 정적 장애물 회피가 주 케이스, 동적 follow + lane_change zone 동시 발생 빈도 낮음.
- 가드 추가는 trigger ready 정의 변경 / 우선순위 재배치 → 변경 면적 큼.

**리스크 등록**: § 6 task 8 lab 모니터링 항목으로 명시. 실제 발생 빈도 있으면 별도 PR로 lane_change 분기 앞에 `if blocking_distance < threshold: target=15` 가드 추가.

### 5-5. blocking_suppress_after_lane_change_sec
가정 A6 동작 — 본 변경과 직접 충돌은 없으나 § 5-1 "hold 재연장 불가" 사유로 작용함.

---

## 6. 작업 분해

| # | 작업 | 검증 |
|---|------|------|
| 1 | `state_tracker.py` `build_longitudinal_decision()` 내 lane_change 분기 추가 | grep으로 분기 위치/순서 재확인 |
| 2 | `obstacle_roi_filter.yaml` / `_sim.yaml`의 `lane_change_max_hold_sec`: 2.0 → 4.0 | yaml diff, 두 파일 동일 값 |
| 3 | `colcon build --packages-select perception_2` | 빌드 성공 |
| 4 | sim에서 highway 진입 + lane_change 강제 트리거 | S1 (`reason=0`, `target_speed=35.0`) |
| 5 | `speed_dbg` / Ackermann 모니터 | S2, S3 (cmd settling/유지) |
| 6 | rosbag으로 lane_change 시작~`lane_change_needed=False` 시간 분포 측정 (lab ≥ 5회 + sim ≥ 10회) | 95th percentile 기록 → 4.0초 충분성 사후 판단; 부족 시 hold_sec 재조정 또는 § 9로 |
| 7 | hold 만료 후 highway 복귀 확인 | S4 |
| 8 | 실차 lab 테스트 (정적 장애물 회피 + § 5-4 리스크 모니터링) | S5 + S2/S3 모두 만족; § 5-4 시나리오 발생 빈도 기록 |

---

## 7. 검증 시나리오

### Golden path (sim → lab)
1. highway zone 진입 → `highway_mode=True`, cmd ≈ 40
2. 전방 정적 장애물 등장 → `lane_change_needed=True`
3. 확인 S1: 즉시 `target_speed=35.0`, `reason=0`
4. 확인 S2: ≤ 2.0초 안에 cmd ≤ 36
5. 확인 S3: hold 동안 cmd 38 이하 유지
6. 회피 완료 → `lane_change_needed=False` (hold 4초 만료)
7. 확인 S4: ≤ 1.0초 안에 cmd 40 복귀

### Edge

| 시나리오 | 기대 동작 | 비고 |
|---------|----------|-----|
| highway 밖 lane_change | cruise(35) 그대로, 변화 없음 | 영향 0 |
| lane_change 중 STOP 트리거 | cmd=0 (STOP 우선) | § 5-3 |
| lane_change 중 car_follow 활성 | 35 적용 (follow 15 아님) | § 5-4 모니터링 항목, 빈도 발생 시 별도 PR |
| lane_change 기동 > 4초 | 4초 시점 highway 부활 (회피 미완료 위험) | § 6 task 6 측정에서 빈도 확인. 임계 초과 시 hold_sec 상향 또는 § 9 |
| sim 45 → 35 ramp 0.8초 동안 cmd > 40 | filter overshoot로 S2 일시 미달 가능 | sim 한정. lab은 40 → 35라 마진 더 큼 |

---

## 8. 롤백

- 전체 롤백: `git revert <commit>`. 단일 커밋(코드 1 + yaml 2)이라 영향 격리.
- hold만 되돌림: yaml 두 파일에서 4.0 → 2.0. lane_change 분기 자체는 유지 가능.
- 분기만 비활성: `if False and st.lane_change_needed:` 한 줄로 일시 차단(긴급 lab 회피).

---

## 9. 향후 확장 (이번 범위 밖)

각 항목은 **명시적 trigger** 가 있을 때만 진행 (Simplicity First — Nothing speculative).

| Trigger | 확장 작업 |
|---------|---------|
| § 6 task 6 측정에서 lane_change 기동이 4초를 자주 초과 | 횡방향 완료 기반 hold로 이전. 신호 후보: 원본 path lateral offset 임계 이하 복귀 OR lane_change zone 이탈. 가정 A2 때문에 N 프레임 hysteresis 필요. 종료 조건 `(시간 만료) OR (완료 신호 N 연속)` |
| 35로도 lane_change가 빡빡 (영상/접촉 발생) | `lane_change_target_speed` 신설(예: 25.0). yaml 2 + `config.py` 동시 |
| § 5-4 시나리오(blocking 차 + lane_change zone 동시)가 lab에서 실제 발생 | lane_change 분기 앞에 `if blocking_distance < threshold: target=follow_target_speed` 가드 추가 |

---

## 10. 참고 위치

- 진단 분기: [state_tracker.py:498-576](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L498-L576)
- hold 로직: [state_tracker.py:416-435](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L416-L435)
- 컨트롤 floor: [global_control_node.cpp:2029-2075](src/control/src/global_control_node.cpp#L2029-L2075)
- ramp limit: [global_control_node.cpp:1435-1495](src/control/src/global_control_node.cpp#L1435-L1495) (`speed_cmd_max_down_per_s`)
- yaml hold_sec: [obstacle_roi_filter.yaml:121](src/perception_2/params/obstacle_roi_filter.yaml#L121), [obstacle_roi_filter_sim.yaml:118](src/perception_2/params/obstacle_roi_filter_sim.yaml#L118)
- yaml target_speed: [obstacle_roi_filter.yaml:147](src/perception_2/params/obstacle_roi_filter.yaml#L147), [obstacle_roi_filter_sim.yaml:144](src/perception_2/params/obstacle_roi_filter_sim.yaml#L144)
- LongitudinalCommand msg: [LongitudinalCommand.msg](src/msg/msg/LongitudinalCommand.msg)
