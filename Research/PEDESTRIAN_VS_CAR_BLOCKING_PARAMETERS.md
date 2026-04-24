# Pedestrian ROI vs car\_blocking\_window — 파라미터 완전 정리

> 작성일: 2026-04-24
> 대상 파일: [params/obstacle_roi_filter.yaml](../src/perception_2/params/obstacle_roi_filter.yaml), [config.py](../src/perception_2/scripts/obstacle_roi_filter/config.py)
> 목적: 두 ROI 의 5가지 차이를 **각각 어떤 파라미터** 가 만드는지, **어디서 정의**되고, **실차에서 어떤 방향으로 튜닝**해야 하는지 정리.
> 가정: `use_path_roi: true`, `use_tracked_objects: false` (lab.launch.py 현재 기준).

---

## 0. 5가지 차이 → 파라미터 매핑 한눈에 보기

| 차이 | Pedestrian 쪽 파라미터 | car\_blocking\_window 쪽 파라미터 |
|---|---|---|
| ① s 시작 | `s_min` (0.05) | `car_min_s_ahead_m` (0.15) |
| ② s 끝 | `path_stop_s_max` (0.8) | `car_blocking_s_max_m` (1.0) + `control_target_corridor_margin_m` |
| ③ d 반폭 | `lane_width_m` (0.35) + `path_stop_roi_margin_m` (0.08) | `car_current_lane_half_width_m` (0.14) + `car_width_overlap_margin_m` (0.02) + `car_box_width_m` (0.20) |
| ④ 판정 shape | (없음 — 점 판정) | `car_box_length_m` (0.40) + `car_box_width_m` (0.20) + yaw |
| ⑤ 게이트/지연 | (없음 — 1프레임 즉시) | `car_blocking_confirm_frames` (1) + `blocking_count_hold_sec` (0.40) + `path_in_lane_change_zone` (외부 토픽) |

공통으로 둘 다에 영향: `use_path_roi`, `path_stop_class_ids` vs `lane_change_class_ids` (대상 클래스 선정).

---

## 1. Pedestrian ROI 파라미터

Pedestrian 감지의 전체 경로: YOLO 검출 → path 투영 → `_lane_roi_hit` → `path_obstacle_hit` → STOP.

### 1.1 `s_min` — ROI s 시작 (ego 앞으로부터 몇 m 부터 검사)
- **위치**: [yaml L74](../src/perception_2/params/obstacle_roi_filter.yaml#L74), [config.py](../src/perception_2/scripts/obstacle_roi_filter/config.py) default
- **현재 값**: `0.05 m`
- **단위**: meter (path arc-length)
- **코드**: [evaluator.py:102](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L102) — `s_start_base = s_car + cfg.s_min`
- **의미**: ego 의 path 상 s 위치 `s_car` 에서 **앞으로 5 cm 부터** 판정 시작.
- **튜닝**:
  - ↑ 키우면: ego 코앞의 사람을 놓칠 위험 (너무 가까운 보행자 무시).
  - ↓ 줄이면: 자기 차 앞범퍼의 self-detection 잔상(있다면) 위험.
- **주의**: 이 파라미터는 **lane\_change 에도 공유됨** (evaluator 의 다른 클래스도 같은 s\_start 사용). pedestrian 전용은 아님.

### 1.2 `path_stop_s_max` — **Pedestrian 전용** ROI s 끝
- **위치**: [yaml L76](../src/perception_2/params/obstacle_roi_filter.yaml#L76)
- **현재 값**: `0.8 m`
- **단위**: meter (path arc-length)
- **코드**: [evaluator.py:104, 65](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L104) — `s_end_path_stop = s_car + cfg.path_stop_s_max`. `_lane_roi_hit` 에서 `class_id in path_stop_ids` 이면 `s_end = s_end_path_stop` 로 덮어씀.
- **의미**: 보행자는 ego 앞 **80 cm 안** 에 들어와야 STOP. 멀리 있는 보행자는 무시.
- **비교 대상**: 일반 `s_max` (1.2 m, [yaml L75](../src/perception_2/params/obstacle_roi_filter.yaml#L75)). Pedestrian 만 이 값을 대신 사용.
- **튜닝**:
  - ↑ 키우면: 더 멀리서 STOP. 반응은 빨라지지만 가끔 먼 보행자로 과민 정지.
  - ↓ 줄이면: 반응 늦어짐, 급정지 위험.
- **차이 ②** 의 직접 원인: car\_blocking\_window 는 1.0 m 까지, pedestrian 은 0.8 m 까지 — 차량 쪽이 더 멀리 본다.

### 1.3 `path_stop_roi_margin_m` — **Pedestrian 전용** d 추가 마진
- **위치**: [yaml L73](../src/perception_2/params/obstacle_roi_filter.yaml#L73)
- **현재 값**: `+0.08 m`
- **단위**: meter (lateral)
- **코드**: [evaluator.py:100, 66](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L100) — `half_w_path_stop = 0.5 * cfg.lane_width_m + cfg.path_stop_roi_margin_m`
- **의미**: pedestrian 의 d 반폭을 `차선 반폭 + 0.08 m = 0.175 + 0.08 = 0.255 m` 로 설정. **lane 밖으로 0.08 m 걸친 보행자도 포함**.
- **일반 `roi_margin_m` (−0.03, [yaml L72](../src/perception_2/params/obstacle_roi_filter.yaml#L72))** 과 **부호가 반대**: lane\_change 계통은 0.03m 좁히는 반면, pedestrian 은 0.08m 넓힌다.
- **튜닝**:
  - ↑ 키우면: 횡단보도 옆 인도 보행자까지 STOP 유발 (과민).
  - ↓ 줄이면: 차선 아슬아슬하게 걸친 보행자 놓침.
- **차이 ③** 의 원인: pedestrian d 반폭 0.255 m vs car\_blocking 0.16 m.

### 1.4 `lane_width_m` — **공통** 차선 폭 기준
- **위치**: [yaml L71](../src/perception_2/params/obstacle_roi_filter.yaml#L71)
- **현재 값**: `0.35 m`
- **의미**: path 좌우 polygon 계산의 기준 차선 폭. pedestrian d 반폭의 **절반 값이 base**.
- **주의**: 이걸 바꾸면 pedestrian / lane\_change (evaluator) / 좌우 lane band 전부 같이 바뀜. BFMC 트랙 실제 차선 폭 기준값이라 함부로 바꾸지 말 것.

### 1.5 `path_stop_class_ids` — Pedestrian 클래스 지정
- **위치**: [yaml L98](../src/perception_2/params/obstacle_roi_filter.yaml#L98)
- **현재 값**: `[11]` (PEDESTRIAN)
- **의미**: 이 ID 집합에 속한 class 만 `path_stop_s_max` / `path_stop_roi_margin_m` 로 판정되고, hit 시 `path_obstacle_hit=True` → STOP.
- **확장 예시**: 대회에서 "낙하물" 클래스를 추가해 같은 STOP 처리하려면 여기에 ID 추가.

### 1.6 (없음) Confirm / Hold 파라미터
- Pedestrian 은 **confirm 없음** — 1 프레임 hit 이 바로 `path_obstacle_active=True` → STOP ([state_tracker.py:296-301](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L296-L301)).
- **차이 ⑤** 의 "게이트 없음" 은 이 "아예 파라미터 자체가 없음" 때문.
- 관련 fallback: `detections_timeout_sec: 0.8` 로 **검출 피드 자체가 0.8초 끊기면 강제로 리셋** ([state_tracker.py:354-372](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L354-L372)).

---

## 2. car\_blocking\_window 파라미터

실제 lane\_change 트리거. 전체 경로: YOLO 검출 중 차량 클래스 → path 투영 → 박스 생성 → lane band 겹침 판정 → `blocking_candidate` → `front_blocking_count` → `blocking_confirmed` → (+zone) → `lane_change_needed`.

### 2.1 `car_min_s_ahead_m` — window s 시작
- **위치**: [yaml L106](../src/perception_2/params/obstacle_roi_filter.yaml#L106)
- **현재 값**: `0.15 m`
- **단위**: meter (path arc-length)
- **코드**: [obstacle_roi_filter.py:1034](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1034) — `blocking_window_start_s = ego_s + cfg.car_min_s_ahead_m`
- **의미**: ego 의 **앞범퍼/자기 그림자** 가 자기감지 되는 걸 피하기 위해 **15 cm 앞에서부터만** 차량 blocking 판정.
- **pedestrian 과 차이**: pedestrian 은 5 cm 부터 (사람은 자기감지 오탐이 덜함 + 코앞까지 놓치지 않기 위함).
- **튜닝**:
  - ↑ 키우면: 붙어있는 앞차 놓칠 위험.
  - ↓ 줄이면: 자기 차 범퍼 오탐 위험.
- **차이 ①** 의 원인.

### 2.2 `car_blocking_s_max_m` — window s 끝
- **위치**: [yaml L107](../src/perception_2/params/obstacle_roi_filter.yaml#L107)
- **현재 값**: `1.0 m`
- **단위**: meter (path arc-length)
- **코드**: [obstacle_roi_filter.py:1035](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1035) — `blocking_window_end_s = ego_s + cfg.car_blocking_s_max_m`
- **의미**: ego 앞 **1 m 까지** 의 차량만 blocking 후보. 그 너머는 "아직 준비할 필요 없는 먼 차" 로 판단.
- **튜닝**:
  - ↑ 키우면: 더 멀리서 lane\_change 준비 → 매끄러운 회피, 대신 과민.
  - ↓ 줄이면: 임박 시점에서야 회피 → 급격한 lane change.
- **차이 ②** 의 원인 (pedestrian 0.8 m vs 1.0 m).

### 2.3 `control_target_corridor_enable` + `control_target_corridor_margin_m` — end\_s 추가 클램프
- **위치**: [yaml](../src/perception_2/params/obstacle_roi_filter.yaml) (현재 `enable: false`), [config.py](../src/perception_2/scripts/obstacle_roi_filter/config.py) margin default
- **현재 값**: `enable=false`, `margin=0.25 m`
- **코드**: [obstacle_roi_filter.py:1036-1042](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1036-L1042) — 활성화되면 `blocking_window_end_s = min(end_s, control_lookahead_target_s + margin)`
- **의미**: 컨트롤이 현재 보고 있는 lookahead target 을 기준으로 **window 를 더 좁게 클램프**. 차량이 못 가는 영역의 앞차까지 보지 않게 함.
- **현재 비활성** 이라 이 경로는 실제로 안 쓰임.

### 2.4 `car_current_lane_half_width_m` — lane band 반폭
- **위치**: [yaml L110](../src/perception_2/params/obstacle_roi_filter.yaml#L110)
- **현재 값**: `0.14 m`
- **단위**: meter (lateral)
- **코드**: [obstacle_roi_filter.py:1025, 1251-1256](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1025-L1256) — `lane_half` 로 사용되어 `point_in_lane_band(d, 0, lane_half, overlap_margin)` 에 들어감.
- **의미**: 현재 차선 중심 d=0 에서 **±0.14 m** 를 "현재 차선 영역" 으로 본다. `lane_width_m=0.35` 의 **절반인 0.175 m 보다 좁게 설정** — 차선 중앙 정확히 차지한 차만 blocking 판정하려는 의도.
- **pedestrian 과 차이**: pedestrian 은 차선 반폭 + 추가 margin(넓게), 차량은 차선 반폭보다 살짝 좁게(엄격히).
- **튜닝**:
  - ↑ 키우면: 차선 가장자리 차량도 blocking 으로 보기 시작 → 과민 lane change.
  - ↓ 줄이면: 확실히 중앙인 차만 잡음.
- **차이 ③** 의 주요 원인.

### 2.5 `car_width_overlap_margin_m` — lane band overlap 허용
- **위치**: [config.py default](../src/perception_2/scripts/obstacle_roi_filter/config.py#L119) (yaml 에 없음 → default 사용)
- **현재 값**: `0.02 m`
- **코드**: [obstacle_roi_filter.py:1026, 1255](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1026-L1255) — `point_in_lane_band(..., overlap_margin)` 에 전달.
- **의미**: 차량 박스 **폭(`car_box_width_m`)이 lane band 와 겹치는 최소 길이**가 이 값을 넘으면 `in_current_lane=True`. 즉 "박스가 2 cm 이상 침범하면 내 차선으로 간주".
- **lane\_half 와 결합** 해서 효과적 반폭이 `0.14 + 0.02 = 0.16 m` 가 됨 (차이 ③ 요약값).

### 2.6 `car_box_length_m` / `car_box_width_m` — 판정 박스 크기
- **위치**: [config.py:106-107](../src/perception_2/scripts/obstacle_roi_filter/config.py#L106-L107) (yaml 없음 → default)
- **현재 값**: `length=0.40 m`, `width=0.20 m`
- **코드**: [obstacle_roi_filter.py:1243-1248](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1243-L1248) — `s_rear/s_front` 와 `d_left/d_right` 계산 → `point_in_lane_band` 에서 박스 겹침 판정에 사용.
- **의미**: YOLO 검출 중심을 박스 중심으로 간주하고, 이 크기의 rigid box 가 lane band 를 얼마나 침범하는지 봄. **차이 ④** 의 핵심 — pedestrian 의 "점 판정" 과 대비되는 "박스 겹침 판정" 이 여기서 나옴.
- **튜닝**:
  - `length` 키우면: 긴 차량 앞뒤 여유 커짐, 같은 중심 거리라도 더 먼 것까지 blocking 판단.
  - `width` 키우면: lane band 겹침 판정이 더 후해짐 → 가장자리 차량도 blocking.

### 2.7 `car_box_height_m` — 박스 높이 (z)
- **위치**: [config.py:108](../src/perception_2/scripts/obstacle_roi_filter/config.py#L108)
- **현재 값**: `0.18 m`
- **의미**: ROI 판정에는 거의 영향 없음 (2D s-d 판정). **시각화/디버그 마커** 에만 쓰임 ([obstacle_roi_filter.py:1024](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1024)).

### 2.8 `car_blocking_confirm_frames` — confirm 프레임 수
- **위치**: [yaml L111](../src/perception_2/params/obstacle_roi_filter.yaml#L111)
- **현재 값**: `1` (1프레임으로도 confirm)
- **코드**: [state_tracker.py:265-267](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L265-L267) — `blocking_confirmed = st.front_blocking_count >= max(1, cfg.car_blocking_confirm_frames)`
- **의미**: `front_blocking_count` 가 이 값 이상이어야 `blocking_confirmed=True`.
- **pedestrian 과 차이**: pedestrian 은 confirm 로직 자체가 없음 (즉시 hit→active).
- **튜닝**:
  - ↑ 키우면(2~3): false positive 1프레임 튐에 lane change 오발생 방지.
  - ↓ 줄이면: 없음(이미 최소).
- **차이 ⑤** 의 "confirm" 구성요소.

### 2.9 `blocking_count_hold_sec` — detection miss 후 count 유지 시간
- **위치**: [yaml L128](../src/perception_2/params/obstacle_roi_filter.yaml#L128)
- **현재 값**: `0.40 s`
- **코드**: [state_tracker.py:246-259](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L246-L259) — blocking 미검출 프레임이 와도 이 시간 안이면 `front_blocking_count` 를 `confirm_frames-1` 로 유지해 다음 hit 에 즉시 복귀.
- **의미**: 검출이 flicker(짧게 놓침) 해도 blocking 판정이 순간 풀리지 않게 하는 **hysteresis**.
- **튜닝**:
  - ↑ 키우면: 더 끈질기게 blocking 유지 (안정성 ↑, 반응성 ↓).
  - ↓ 줄이면: miss 즉시 해제 (반응성 ↑, flicker 취약).

### 2.10 `path_in_lane_change_zone` (flag, 외부 입력) — 두 번째 게이트
- **출처**: 외부 토픽 [`/in_lane_change_zone`](../src/perception_2/params/obstacle_roi_filter.yaml#L43) (Bool), timeout `lane_change_zone_bool_timeout_sec=0.5`
- **코드**: [state_tracker.py:176-178](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L176-L178) — `_lane_change_trigger_ready = path_state_zone_valid AND path_in_lane_change_zone`
- **의미**: lane change 가 허용된 zone 안에 있어야만 blocking\_confirmed 가 실제 lane\_change\_needed 로 이어짐. **Blocking 자체는 zone 밖에서도 감지되지만 lane\_change 는 zone 안에서만**.
- **파라미터는 아니지만** 차이 ⑤ 의 "zone 게이트" 구성요소.

### 2.11 `lane_change_class_ids` — lane\_change 대상 클래스
- **위치**: [yaml L92](../src/perception_2/params/obstacle_roi_filter.yaml#L92)
- **현재 값**: `[12]`
- **주의**: 이건 **evaluator 쪽 dead signal 용**. `_extract_vehicle_obstacles` 는 별도로 "차량" 검출 기준을 가짐. yaml 에 `car_detection_class_ids` 가 명시 안 돼 있으니 [config.py](../src/perception_2/scripts/obstacle_roi_filter/config.py) default 참고 필요. (실사용 class ID 추적은 이번 문서 범위 밖.)

### 2.12 `car_max_projection_distance_m` — 횡방향 투영 허용치
- **위치**: [yaml L104](../src/perception_2/params/obstacle_roi_filter.yaml#L104)
- **현재 값**: `0.5 m`
- **코드**: [obstacle_roi_filter.py:1046, 1092](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1046-L1092) — 투영된 d 가 이 값 이상이면 fallback projection.
- **의미**: "내 path 에서 ±0.5 m 이상 떨어진 차량" 은 다른 차선/옆 도로로 취급해 primary projection 을 버림.
- **ROI 영역과는 무관** — projection 의 유효성 필터일 뿐. 실제 blocking 판정은 여전히 `car_current_lane_half_width_m` 기준.

### 2.13 `car_projection_use_path_order` + `car_projection_backtrack_m` + `car_projection_forward_m`
- **위치**: [yaml L112-114](../src/perception_2/params/obstacle_roi_filter.yaml#L112-L114)
- **현재 값**: `true`, `0.20 m`, `6.00 m`
- **의미**: path 투영 시 "ego 의 s 위치 기준 뒤 0.2m ~ 앞 6m 구간 세그먼트만 후보" 로 제한해 topology 어긋난 엉뚱한 곳으로 투영되지 않게 함. ROI 크기와는 별개의 **투영 안정성** 장치.

---

## 3. 공통 / 인프라 파라미터 (pedestrian·car\_blocking 모두에 영향)

### 3.1 `use_path_roi`
- **위치**: [yaml L50](../src/perception_2/params/obstacle_roi_filter.yaml#L50)
- **현재 값**: `true`
- **영향**:
  - pedestrian: path ↔ `in_base_link_roi` 스위치.
  - crosswalk: projection on/off.
  - car\_blocking\_window: **pipeline 전체 on/off** (false 면 `_extract_vehicle_obstacles` 아예 호출 안 됨 — [obstacle_roi_filter.py:2435-2439](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L2435-L2439)).
  - evaluator 의 class 12 lane\_change\_hit: path ↔ rect 스위치 (결과는 dead signal).

### 3.2 `near_path_enabled` + `near_path_backtrack_m` + `near_path_forward_m` + `near_path_resample_ds` + `near_path_min_span_m`
- **의미**: global path 를 ego ± 구간으로 자르고 resample 한 **near path 캐시**. pedestrian/crosswalk/car\_blocking 의 모든 s-d projection 입력.
- **값**: `true / 0.5 / 6.0 / 0.05 / 0.8 m`.
- ROI "크기" 를 바꾸지 않지만, **projection 정확도/연산량** 을 결정. near path 너무 짧으면 ROI 가 clip 될 수 있음.

### 3.3 `detections_timeout_sec: 0.8`
- Detection 피드가 0.8s 이상 끊기면 pedestrian count / crosswalk / blocking count **모두 리셋**. 안전 fallback.

### 3.4 `publish_rate_hz: 20.0`
- 메인 타이머 주기. ROI 자체와 무관하지만 pedestrian STOP, lane\_change 명령 퍼블리시 주기 결정.

---

## 4. 튜닝 가이드 — 증상 → 건드릴 파라미터

### 4.1 "보행자를 너무 가까이 와서야 STOP 한다"
→ `path_stop_s_max` 를 0.8 → 1.0 으로 ↑.
→ 부수적으로: pedestrian 검출이 너무 작게(원거리 사람) 나오는지 YOLO 쪽도 확인.

### 4.2 "차선 밖에 서 있는 보행자도 STOP 되어 과민하다"
→ `path_stop_roi_margin_m` 을 0.08 → 0.05 로 ↓.

### 4.3 "앞차가 가까이 오고 있는데 lane\_change 가 늦게 발동"
→ `car_blocking_s_max_m` 를 1.0 → 1.3 으로 ↑.
→ 또는 `car_blocking_confirm_frames` 를 줄이기(이미 1이라 더 못 줄임).
→ `blocking_count_hold_sec` 를 늘려 flicker 중에도 카운트 유지.

### 4.4 "lane\_change 가 오탐으로 너무 자주 트리거됨"
→ `car_blocking_confirm_frames` 를 1 → 2~3 으로 ↑.
→ `car_current_lane_half_width_m` 를 0.14 → 0.12 로 ↓ (차선 정가운데만 잡게).
→ zone 범위(`/in_lane_change_zone`) 자체가 너무 넓지 않은지 edge\_tracker 쪽도 확인.

### 4.5 "자기 차 앞범퍼를 보행자/차로 오탐"
→ pedestrian: `s_min` 을 0.05 → 0.10 으로 ↑ (단 너무 올리면 코앞 사람 놓침).
→ car\_blocking: `car_min_s_ahead_m` 를 0.15 → 0.20 으로 ↑.

### 4.6 "검출이 1프레임 튀었는데 5초 STOP/lane\_change 발생"
→ pedestrian 은 confirm 없음 → yaml 로는 해결 불가. evaluator 나 state\_tracker 에 confirm 로직 추가하는 코드 수정 필요.
→ car\_blocking 은 `car_blocking_confirm_frames` 2~3 으로.

### 4.7 "detection 피드 끊겨도 이전 lane\_change 상태가 너무 오래 남는다"
→ `detections_timeout_sec` 를 0.8 → 0.5 로 ↓.

---

## 5. 수치 요약표 (lab 현재 값, 복붙용)

```yaml
# --- Pedestrian ROI 전용 ---
path_stop_class_ids: [11]
path_stop_s_max: 0.8            # s 끝 (ego + 0.8 m)
path_stop_roi_margin_m: 0.08    # d 반폭 추가 (→ 총 0.255 m)

# --- Pedestrian 과 lane_change evaluator 공유 ---
s_min: 0.05                     # s 시작 (ego + 0.05 m)
s_max: 1.2                      # 일반 s 끝 (pedestrian 제외)
lane_width_m: 0.35              # 차선 폭 기준
roi_margin_m: -0.03             # 일반 d 반폭 추가 (pedestrian 제외)

# --- car_blocking_window 전용 ---
car_min_s_ahead_m: 0.15         # window s 시작 (ego + 0.15 m)
car_blocking_s_max_m: 1.0       # window s 끝 (ego + 1.0 m)
car_current_lane_half_width_m: 0.14   # lane band 반폭
# car_width_overlap_margin_m: 0.02     # (config.py default)
# car_box_length_m: 0.40               # (config.py default)
# car_box_width_m:  0.20               # (config.py default)
# car_box_height_m: 0.18               # (config.py default)
car_blocking_confirm_frames: 1  # confirm 프레임 수
blocking_count_hold_sec: 0.40   # miss 시 hysteresis
car_max_projection_distance_m: 0.5    # 투영 유효 d 임계
car_projection_use_path_order: true
car_projection_backtrack_m: 0.20
car_projection_forward_m: 6.00
control_target_corridor_enable: false
control_target_corridor_margin_m: 0.25

# --- 공통 (둘 다 영향) ---
use_path_roi: true
near_path_enabled: true
near_path_backtrack_m: 0.5
near_path_forward_m: 6.0
near_path_resample_ds: 0.05
near_path_min_span_m: 0.8
detections_timeout_sec: 0.8
publish_rate_hz: 20.0

# --- lane_change 게이트 (외부) ---
lane_change_zone_bool_topic: /in_lane_change_zone
lane_change_zone_bool_timeout_sec: 0.5
```

---

## 6. 주의사항

1. **yaml 에 없고 config.py default 만 있는 값**은 튜닝 시 yaml 에 명시적으로 추가하는 것이 권장 — 나중에 default 바뀌면 조용히 동작이 변함.
2. **`lane_width_m` / `s_min`** 은 pedestrian 전용이 아니라 **공통**이므로 바꿀 때 lane\_change evaluator / 좌우 lane band 전체 영향 확인.
3. **pedestrian 의 confirm 로직이 없다** 는 점은 튜닝으로 해결 못 함. false positive 가 실차에서 문제되면 state\_tracker 에 `pedestrian_confirm_frames` 같은 로직을 신규 추가하는 코드 수정이 필요.
4. **`lane_change_class_ids` vs 실제 차량 검출용 class ID** 는 다를 수 있음 — evaluator 의 class 12 는 dead signal 이므로, 실제 lane\_change 에 영향을 주는 차량 클래스 정의는 `_extract_vehicle_obstacles` 가 사용하는 쪽을 별도 추적 필요.
5. 모든 "거리 파라미터" 의 단위는 **meter (path arc-length 또는 lateral)**. 시간은 **second**, 프레임은 **정수**. 혼동 주의.