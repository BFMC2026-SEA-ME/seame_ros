# 정지선 위치 기반 STOP 발동 계획

작성일: 2026-05-05
작성자: jjangddung
대상 브랜치: main

본 plan은 CLAUDE.md 4원칙(Think Before Coding / Simplicity First / Surgical Changes / Goal-Driven Execution)에 맞춰 작성됨.

---

## 1. 문제 정의

### 1-1. 실차 증상 (lab)

stop sign / 정지선이 차량 ROI에 들어오는 순간 STOP 명령이 발동되어, 차가 **정지선보다 앞쪽 임의의 위치**에 멈춘다. 정지선 바로 뒤에서 멈추는 동작이 안 됨.

### 1-2. Root cause (코드 경로)

1. obstacle_roi_filter: ROI 안에서 stop sign이 감지되면 per-frame `stop_count++`, `stop_count >= cfg.stop_confirm_frames` 시 `stop_required=True`. ([state_tracker.py:304-317](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L304-L317))
2. `stop_required=True`이면 즉시 `_stop_active_until_ns = now + stop_hold_sec`로 latch가 설정됨. ([state_tracker.py:324-333](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L324-L333))
3. `build_longitudinal_decision()`이 `now < _stop_active_until_ns`이면 `COMMAND_STOP, target_speed=0`. ([state_tracker.py:531-537](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L531-L537))

→ STOP 트리거가 "sign이 ROI 안에 들어왔는가"에만 의존. **정지선 위치(path 상의 waypoint)와 무관.** 따라서 sign이 검출된 그 순간의 ego 위치에서 멈춤.

### 1-3. 시스템 노이즈 가정

- D455f / YOLO detection 깜빡임 → 기존 `stop_confirm_frames` 카운터가 흡수.
- global pose 흔들림 → path_progress_tracker가 nearest path index 기반(s 좌표)이라 zone 계산은 절대 좌표 노이즈에 덜 민감.

---

## 2. 가정 (Assumptions)

| # | 가정 | 근거/리스크 |
|---|------|-----------|
| A1 | stop sign이 검출되는 시점에 ego와 정지선 사이 거리는 일반적으로 1m 이상 (decel 가능한 범위) | lab 실측 안 됨. § 6 task 6에서 분포 측정 필요 |
| A2 | path 상의 정지선 waypoint 인덱스를 사람이 yaml에 입력 | BFMC 트랙은 사전 정의된 closed-loop이라 가능 |
| A3 | path_progress_tracker는 ego s 좌표를 안정적으로 추적함 (lane_change zone 계산도 같은 메커니즘) | 기존 인프라 재사용 |
| A4 | ego가 stop point를 통과(거리가 0 이하로 감) 후에는 STOP arm을 해제하여 뒤늦은 STOP 방지 | 위치 정확도 우선 |
| A5 | control 노드의 감속 능력(ramp + filter)이 `approach_threshold` 거리 안에 0까지 떨어뜨릴 수 있음 | `approach_threshold` 초기값 1.5m. 실측에서 부족하면 상향 |
| A6 | stop_node_indices에 등록되지 않은 정지선 sign이 검출되면 STOP 발동 안 함 (의도적) | 새 정지선 추가 시 yaml 갱신 필요. 빠지면 sign 감지돼도 안 멈춤 — § 5-3 fallback 정책 명시 |

---

## 3. 목표 및 성공 기준

### 3-1. 행동 목표
- stop sign 감지 + ego가 다음 정지선 waypoint에 `approach_threshold` 이내 접근 시 STOP 발동
- 차량이 정지선 직전(approach_threshold 보다 짧은 거리)에 정지
- ego가 정지선 통과 후 STOP arm 자동 해제 → cooldown 후 다음 정지선 대비

### 3-2. 측정 가능한 성공 기준

| # | 기준 | 측정 신호 |
|---|------|-----------|
| S1 | sign 감지 시점부터 ≤ 0.5초 안에 `stop_armed` 내부 플래그 True | obstacle_roi_filter 디버그 로그 |
| S2 | 차량 최종 정지 위치가 정지선 waypoint 기준 **0 ~ 0.3m 앞** (앞쪽으로만 허용, 뒤로 넘으면 실패) | 실차 측정 (마커 위치 vs 차량 코) |
| S3 | ego가 정지선 통과(s가 stop_node_s를 ≥ pass_tolerance 만큼 초과) 후 ≤ 0.5초 내 `stop_armed=False` | 디버그 로그 |
| S4 | hold 동안 STOP 명령이 oscillation 없이 유지 (cmd=0 유지, 깜빡임 없음) | `/longitudinal_command` echo |
| S5 | crosswalk / traffic light / pedestrian STOP과 동시 발동 시에도 행동 일관 (STOP 우선순위 유지) | sim edge 시나리오 |

---

## 4. 비목표

- 시간 기반(ETA) 트리거 도입 ❌ (가정 A3 환경에서 ego 속도 흔들림으로 chatter 위험 — § 1-3 P2/B2 검토 결과)
- traffic light STOP 통합 처리 ❌ (별개 메커니즘 유지)
- 동적 `approach_threshold` (속도 기반 스케일링) ❌ — 단일 값으로 시작, 측정 후 필요 시 § 9
- 새 ROS topic 추가 ❌ (기존 `/zone_states` 메시지 확장만)
- stop_node_indices를 path data에서 자동 추출 ❌ (사람이 yaml에 명시)

---

## 5. 변경 범위 (msg 1 + yaml 2 + 코드 2)

### 5-1. `src/msg/msg/ZoneStates.msg`

기존 5개 boolean에 거리 필드 1개 추가:

```
bool in_lane_change_zone
bool in_highway_zone
bool in_tunnel_zone
bool in_fog_zone
bool in_ramp_zone
float32 distance_to_next_stop_m   # 새로 추가. -1.0이면 다음 stop point 없음
```

msg rebuild 필요: `colcon build --packages-select msg seame_msgs ...` (전체 consumer 재빌드).

### 5-2. `src/Params/lab_lane_change.yaml` / `sim_lane_change.yaml`

```yaml
global_planning_node:
  ros__parameters:
    # ... 기존 필드 ...
    stop_node_indices: "12 78 134"   # 정지선 직전 path waypoint 인덱스 (공백 구분)
    stop_arm_approach_threshold_m: 1.5
    stop_arm_max_hold_sec: 6.0       # arm 후 이 시간까지 distance 진입 안 하면 자동 해제
    stop_pass_tolerance_m: 0.5       # 통과 판정 마진
```

`stop_arm_*` 파라미터는 obstacle_roi_filter가 사용 (§ 5-4) — yaml 위치는 path_progress_tracker쪽이지만 obstacle_roi_filter도 동일 yaml 읽도록 launch에서 주입. **혹은 obstacle_roi_filter용 yaml에 별도 추가**가 더 깔끔. 결정 시점: § 6 task 1.

### 5-3. `src/planning/src/global_planning.cpp` (path_progress_tracker)

`stop_node_indices` 파라미터 파싱 + `distance_to_next_stop_m` 계산:

```cpp
// 매 ego 위치 업데이트 시
double next_stop_s = -1.0;
for (int idx : stop_node_indices_) {
    double s_at_node = path_s_at_index(idx);
    if (s_at_node >= ego_s_ - stop_pass_tolerance_m) {
        if (next_stop_s < 0.0 || s_at_node < next_stop_s) {
            next_stop_s = s_at_node;
        }
    }
}
double distance_to_next_stop_m = (next_stop_s >= 0.0)
    ? (next_stop_s - ego_s_)
    : -1.0;
zone_states_msg.distance_to_next_stop_m = distance_to_next_stop_m;
```

기존 zone 계산 함수 옆에 호출 추가. closed-loop track이라 ego_s가 끝까지 가면 wrap되어 다음 lap의 stop point가 계산됨 (자연스럽게 동작).

**Fallback 정책 (가정 A6 관련)**: stop_node_indices에 없는 sign 감지 시 obstacle_roi_filter는 STOP 발동 안 함. 사용자에게 빠진 정지선 추가 책임을 명시.

### 5-4. `src/perception_2/scripts/obstacle_roi_filter/state_tracker.py`

기존 `stop_required` 즉시 발동 → **stop_armed 중간 단계** 도입:

```python
# state field 추가
stop_armed: bool = False
_stop_armed_start_ns: int = 0

# apply_hits 안, stop_required 계산 직전:
if stop_sign_required and not st.stop_armed:
    st.stop_armed = True
    st._stop_armed_start_ns = now_ns

if st.stop_armed:
    distance_m = float(st.distance_to_next_stop_m)  # /zone_states 구독으로 받음
    armed_elapsed_ns = now_ns - st._stop_armed_start_ns
    arm_max_ns = int(cfg.stop_arm_max_hold_sec * 1e9)

    # 통과 후: ego_s가 stop_node를 충분히 지났음 (distance가 음수 또는 -1)
    passed = distance_m < 0.0 or distance_m < -cfg.stop_pass_tolerance_m

    # 진입 임계: stop point 코앞
    in_approach = 0.0 <= distance_m <= cfg.stop_arm_approach_threshold_m

    if passed or armed_elapsed_ns > arm_max_ns:
        st.stop_armed = False
        st._stop_armed_start_ns = 0
        # stop_required는 발동 안 함
    elif in_approach:
        st.stop_required = True   # 기존 stop hold 발동 경로로 계속
```

**기존 sign-in-ROI → 즉시 STOP 경로는 제거**. `stop_required = stop_sign_required or st.traffic_light_stop_active` 라인을 `stop_required = (stop_armed AND in_approach) or st.traffic_light_stop_active`로 변경.

`obstacle_roi_filter.py`에 `/zone_states` 구독 추가하여 `distance_to_next_stop_m`를 `state.distance_to_next_stop_m`로 주입.

---

## 6. 엣지 케이스 처리

### 6-1. sign이 멀리서 감지 → arm 후 거리 만족 전 sign 사라짐
- `stop_arm_max_hold_sec=6.0`초 안에 approach 진입 안 하면 arm 자동 해제 (가정 A1 환경에서 6초면 1.5m 접근 충분).
- 해제 후 sign 다시 감지되면 재 arm.

### 6-2. arm 후 ego가 정지선 통과 (S2 위반 케이스)
- `passed=True` → arm 해제. 뒤늦은 STOP 발동 안 함. 차는 통과 → 다음 stop_node 대비.
- 단 통과는 실차에서 **이미 사고**에 가까운 상태. 측정 task 6에서 빈도 추적 필요.

### 6-3. 두 정지선이 가까이 있음
- `distance_to_next_stop_m`은 항상 가장 가까운 다음 stop point. 첫 stop 통과 → 자동으로 두 번째가 next.
- arm 해제 → cooldown 없이 즉시 새 sign 감지로 재 arm 가능.

### 6-4. crosswalk / pedestrian / traffic light STOP 동시
- `build_longitudinal_decision()` 분기 순서: pedestrian > traffic_light > stop_active > car_stop > crosswalk > car_follow > lane_change > highway > cruise.
- `stop_armed AND in_approach`로 발동된 stop_required는 "stop_active" 분기로 진입. 다른 STOP들이 우선이면 그것들이 먼저 발동, 문제없음.

### 6-5. closed-loop track의 lap wrap
- ego_s가 path 끝 → 처음으로 wrap. path_progress_tracker가 wrap 후 ego_s를 다시 시작하면, `next_stop_s` 계산은 자연스럽게 처음의 stop_node를 다시 가리킴.
- wrap 직전 마지막 stop_node 통과 → 다음 lap 첫 stop_node 거리가 path 길이만큼 큰 값으로 publish됨 → arm threshold 안 들어와서 STOP 안 함 (정상).

### 6-6. yaml에 stop_node가 비어있음
- `distance_to_next_stop_m = -1.0` 항상. arm 돼도 in_approach 영원히 False → arm_max_hold_sec 후 자동 해제. STOP 발동 안 함 (정상).

---

## 7. 작업 분해

| # | 작업 | 검증 |
|---|------|------|
| 1 | `ZoneStates.msg`에 `float32 distance_to_next_stop_m` 추가 + msg rebuild | `ros2 interface show seame_msgs/msg/ZoneStates`로 필드 확인 |
| 2 | `lab_lane_change.yaml` / `sim_lane_change.yaml`에 `stop_node_indices` + 3개 stop_arm_* 파라미터 추가 | yaml diff. lab/sim 인덱스는 트랙 데이터 기반으로 채움 |
| 3 | `global_planning.cpp` `path_progress_tracker`에 `distance_to_next_stop_m` 계산 + ZoneStates 발행 | `ros2 topic echo /zone_states`에서 필드 값이 ego 진행에 따라 단조 감소하는지 |
| 4 | `colcon build --packages-select msg seame_msgs planning` | 빌드 성공 |
| 5 | `obstacle_roi_filter` `/zone_states` 구독 + state_tracker에 stop_armed 로직 추가 | 빌드 + sim에서 sign 감지 → 디버그 로그로 stop_armed 천이 확인 |
| 6 | rosbag으로 sign 첫 감지 시점의 distance_to_next_stop_m 분포 측정 (sim ≥ 5회 + lab ≥ 5회) | 가정 A1 검증. 분포 결과로 `stop_arm_approach_threshold_m` / `stop_arm_max_hold_sec` 재조정 |
| 7 | sim에서 정지선 정확도 측정 | S2 (정지 위치 - stop_node 위치 ≤ 0.3m) |
| 8 | 실차 lab 테스트 | S2 + S5 |

---

## 8. 검증 시나리오

### Golden path (sim → lab)
1. 트랙 진행 → sign이 ROI 진입, `stop_count >= confirm_frames` → S1: `stop_armed=True`
2. ego가 stop_node에 접근 → `distance_to_next_stop_m`가 단조 감소
3. distance ≤ 1.5m → `stop_required=True` → `_stop_active_until_ns` set → STOP 명령 발동
4. 차량이 감속·정지 → S2: 정지 위치가 stop_node ±0.3m 안
5. stop_hold_sec(3s) 만료 → cmd 다시 cruise
6. 차가 stop_node 통과 → S3: `stop_armed=False`

### Edge

| 시나리오 | 기대 동작 | 검증 |
|---------|----------|-----|
| sign이 노이즈로 깜빡임 | confirm_frames 도달 안 하면 arm 안 됨. 도달하면 한 번 arm 후 안정 | sim에서 detection 강제 누락 |
| sign 감지 후 ego가 통과 | arm 해제, STOP 안 발동 (overshoot 시 사고 — task 6 측정 항목) | sim에서 감지 위치 임의 변경 |
| 두 stop_node 연속 | 첫 노드 통과 후 자동으로 두 번째가 next, 새 sign 감지로 재 arm | sim 시나리오 구성 |
| pedestrian + stop_armed 동시 | pedestrian STOP 우선 (분기 순서), stop_armed는 자체 흐름대로 진행 | sim |
| stop_node_indices empty (yaml 빠짐) | distance=-1 → 영원히 arm만 됐다가 timeout 해제. STOP 발동 안 함 | sim, A6 정책 검증 |

---

## 9. 롤백

- 전체 롤백: `git revert <commit>` — msg 변경 포함되어 있어 모든 consumer 재빌드 필요. 단일 commit 권장.
- 부분 롤백 (stop_armed 무력): `obstacle_roi_filter`에서 `stop_required = stop_armed and in_approach` → `stop_required = stop_sign_required` 한 줄 되돌림. msg 변경은 유지 가능.
- 긴급 비활성: yaml의 `stop_node_indices`를 빈 문자열로 → § 6-6 동작.

---

## 10. 향후 확장 (이번 범위 밖)

각 항목은 명시적 trigger가 있을 때만 진행 (Simplicity First — Nothing speculative).

| Trigger | 확장 작업 |
|---------|---------|
| § 7 task 6 측정에서 `approach_threshold=1.5m`로 정지 거리 부족 | 속도 의존 동적 임계: `threshold = base + k * v`. yaml에 base/k 추가 |
| traffic_light_stop도 정지선 정확도 필요 | 본 plan의 stop_armed 로직을 traffic_light 분기에 동일 적용 |
| 트랙 변경/추가 빈번 | `stop_node_indices`를 path data에 메타로 박아 자동 추출 |
| ego 속도가 매우 가변적이라 `pass_tolerance_m=0.5`로 부족 | 속도 기반 hysteresis 추가 |

---

## 11. 참고 위치

- 기존 STOP 트리거: [state_tracker.py:304-333](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L304-L333)
- STOP 분기: [state_tracker.py:513-545](src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L513-L545)
- ZoneStates 발행: [global_planning.cpp:3237-3246](src/planning/src/global_planning.cpp#L3237-L3246)
- path_progress_tracker zone 멤버십 계산: [global_planning.cpp:316-353](src/planning/src/global_planning.cpp#L316-L353)
- ZoneStates msg: [ZoneStates.msg](src/msg/msg/ZoneStates.msg)
- zone yaml: [lab_lane_change.yaml](src/Params/lab_lane_change.yaml), [sim_lane_change.yaml](src/Params/sim_lane_change.yaml)
