# car_blocking_window (lane_change) vs pedestrian ROI 비교

> 작성일: 2026-04-24
> 가정: [lab.launch.py](../src/perception_2/launch/lab.launch.py) 로 실행 중.
>   - obstacle\_roi\_filter 가 쓰는 yaml: [params/obstacle_roi_filter.yaml](../src/perception_2/params/obstacle_roi_filter.yaml) (lab.launch.py:81-82).
>   - `use_tracked_objects: false` → legacy 경로(`_extract_vehicle_obstacles`)가 차량 blocking 을 담당.
> 질문: **lane\_change 감지용 `car_blocking_window`** 와 **pedestrian 감지 ROI** 가 같은가?

---

## 0. 결론 먼저

**다르다.** 두 ROI 는 **둘 다 path 기반(s, d)** 이지만 **dimension, 입력 데이터, 판정 방식, consumer 가 전부 다르다**.

추가로 발견된 구조: lane\_change 관련 ROI 는 사실 **2개** 가 공존한다.
- (A) `evaluator._lane_roi_hit(class_id=12)` — **계산되지만 실제 트리거에 쓰이지 않음** (legacy/debug 성).
- (B) `car_blocking_window` (`_extract_vehicle_obstacles`) — **실제로 `lane_change_needed` 를 결정**하는 ROI.

따라서 실제 비교는 **(B) car\_blocking\_window vs pedestrian path ROI** 가 의미 있음.

---

## 1. Pedestrian ROI (복기)

입력: YOLO 검출 bbox 의 (x,y) → path 투영 → (s\_p, d\_p).
판정: [evaluator.py:60-74](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L60-L74) `_lane_roi_hit`
```python
if class_id in path_stop_ids:        # [11] PEDESTRIAN
    s_end = s_end_path_stop
    half_w = half_w_path_stop
in_s = s_start <= s_p <= s_end
in_cur = in_s and abs(d_p) <= half_w
path_stop_hit = class_id in path_stop_ids and in_cur
```

yaml 값 대입:
- **s 시작**: `ego_s + s_min` = `ego_s + 0.05`
- **s 끝**: `ego_s + path_stop_s_max` = `ego_s + 0.80`
- **d 반폭**: `0.5 * lane_width_m + path_stop_roi_margin_m` = `0.175 + 0.08 = 0.255`
- **판정 점**: 검출 중심의 (s\_p, d\_p) 단순 포함

→ 결과: `path_obstacle_active=True` → longitudinal STOP ([state_tracker.py:454-460](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L454-L460)).

---

## 2. car_blocking_window (lane_change 실제 트리거)

입력: YOLO 검출 중 차량 클래스(`car_detection_class_ids`) → 3D box(길이 0.40m, 폭 0.20m) 투영 → (s\_obs, d\_obs) + box 범위.
판정: [obstacle_roi_filter.py:1034-1044, 1249-1273](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1034-L1273)
```python
blocking_window_start_s = ego_s + cfg.car_min_s_ahead_m     # 0.15
blocking_window_end_s   = ego_s + cfg.car_blocking_s_max_m  # 1.0
# 코리도어 제약이 있으면 end_s = min(end_s, corridor_end_s)

in_current_lane = point_in_lane_band(
    d_for_lane, center=0.0,
    half=cfg.car_current_lane_half_width_m,           # 0.14
    overlap_margin=cfg.car_width_overlap_margin_m,    # 0.02
)
# point_in_lane_band 는 "d 점" 이 아니라 "box d_left ~ d_right 가 lane 밴드와 겹치는가" 검사

blocking_candidate = (
    in_current_lane
    and blocking_window_start_s <= s_center <= blocking_window_end_s
)
```

yaml/default 값 대입:
- **s 시작**: `ego_s + 0.15`
- **s 끝**: `ego_s + 1.00` (코리도어 있으면 더 짧아질 수 있음)
- **d 판정**: 차량 박스 폭 0.20 m 이 **lane 반폭 0.14 + overlap 0.02 = 0.16 m** 밴드와 겹치는지
- **판정 점**: 검출 중심 (s, d) + **차량 박스 전체 영역**

→ 결과: `blocking_candidate=True` → `front_blocking_count++` → `blocking_confirmed`
→ [state_tracker.py:294](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L294):
```python
st.lane_change_needed = bool(blocking_confirmed and lane_change_trigger_ready)
```
`lane_change_trigger_ready` = `path_in_lane_change_zone` ([state_tracker.py:176-178](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L176-L178)) — **zone 안에 있고 + blocking 이 confirm 됐을 때만** lane\_change 발동.

---

## 3. Side-by-side 비교

| 항목 | pedestrian path ROI | car\_blocking\_window |
|---|---|---|
| **소스 파일** | [evaluator.py:60-74](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L60-L74) | [obstacle_roi_filter.py:1034-1273](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1034-L1273) |
| **대상 클래스** | `path_stop_class_ids=[11]` (PEDESTRIAN) | `car_detection_class_ids` (차량) |
| **s 시작** | `ego_s + 0.05` | `ego_s + 0.15` |
| **s 끝** | `ego_s + 0.80` | `ego_s + 1.00` (코리도어시 더 짧음) |
| **s 폭** | **0.75 m** | **0.85 m** |
| **d 반폭** | `0.175 + 0.08 = 0.255 m` | `0.14 + 0.02 = 0.16 m` + 박스 width overlap |
| **판정 객체** | 검출 중심 1점 | 차량 3D 박스(길이 0.40, 폭 0.20) |
| **판정 방식** | 점 포함 (`abs(d_p) ≤ half_w`) | 박스 vs lane band 겹침 (`point_in_lane_band`) |
| **confirm frames** | 없음 (1프레임 hit → STOP) | `car_blocking_confirm_frames=1` + `blocking_count_hold_sec=0.40`s 로 반복 간 유지 |
| **게이트 (zone)** | 없음 | `path_in_lane_change_zone` (lane\_change zone 안이어야 함) |
| **Trigger 플래그** | `path_obstacle_active` | `front_blocking_vehicle_active` → `front_blocking_count` → `blocking_confirmed` |
| **Decision** | longitudinal **STOP** (target=0.0) | lateral **LANE\_CHANGE** |
| **Reason 코드** | `LONGITUDINAL_REASON_PEDESTRIAN=1` | `LATERAL_REASON_OBSTACLE` |
| **퍼블리시 경로** | `/longitudinal_cmd` | `/locked_obstacle_state` + `/lateral_cmd` |

### 핵심 차이 5가지
1. **s 끝이 다르다**: pedestrian 0.8 m, car\_blocking 1.0 m. 보행자는 **더 가까이** 와야 STOP, 차량은 **더 멀리서** lane\_change 준비 시작.
2. **s 시작이 다르다**: pedestrian 0.05 m (ego 코앞부터), car\_blocking 0.15 m. 차량은 너무 가까운 것(본인 앞범퍼 수준)은 배제해 self-detect 를 피함.
3. **d 반폭이 다르다**: pedestrian **0.255 m** (넓음, 도로 가장자리도 포함), car\_blocking **0.16 m** (좁음, 현재 차선만). 보행자는 "내 차선 바깥쪽에 걸친 사람" 도 잡지만 차량은 "정확히 내 차선에 있을 때만" blocking.
4. **판정 shape 가 다르다**: pedestrian 은 **점** 판정, car\_blocking 은 **박스 겹침** 판정. 차량은 YAW/길이/폭을 반영해 lane band 와 실제로 겹치는지 본다.
5. **게이트/지연이 다르다**: pedestrian 은 **1프레임 즉시 STOP**, car\_blocking 은 **zone 안 + confirm** 이라는 두 단계 게이트.

---

## 4. 주의 — 비슷해 보이는 다른 ROI 가 하나 더 있음 (혼동 주의)

`evaluator._lane_roi_hit` 는 같은 함수에서 **class 11(보행자)** 와 **class 12(차량?)** 를 **동일한 경로** 로 돌린다. 즉 `lane_change_class_ids=[12]` 에 대해서도 path 기반 ROI 를 계산한다:
- s 시작: `ego_s + 0.05`
- s 끝: `ego_s + s_max` = `ego_s + 1.20` (pedestrian 과 달리 `path_stop_s_max` 축소 안 됨)
- d 반폭: `0.175 - 0.03 = 0.1475`

이 결과는 `hits.lane_change_hit` 로 나가서 [state_tracker.py:286](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L286) `st.lane_change_count` 에 쌓이지만,
**`_lane_change_trigger_ready()` 도 `lane_change_needed` 세팅 로직도 `lane_change_count` 를 보지 않는다** ([state_tracker.py:294](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L294) 는 `blocking_confirmed` 만 씀).

→ 결론: **evaluator 의 lane\_change ROI 는 실질적으로 dead signal**. lab 런타임에서 lane\_change 를 실제로 켜는 건 **오로지 `car_blocking_window`**.

(이 부분은 리팩토링 여지 — 의도적이라면 주석으로 명시, 아니라면 정리 필요. 이 문서 범위 밖.)

---

## 5. 시각적 요약 (ego 기준, 단위 m)

```
          d
          ▲
     0.26 ┤      ┌──────────── pedestrian ROI (d ±0.255) ────────────┐
     0.16 ┤  ┌───┼──── car_blocking_window (d ±0.16 + box overlap) ──┼───┐
          │  │   │                                                    │   │
          ├──┼───┼────────────────────────────────────────────────────┼───┼─► s
          │  │   │                                                    │   │
    -0.16 ┤  └───┼────────────────────────────────────────────────────┼───┘
    -0.26 ┤      └────────────────────────────────────────────────────┘
             ego  ego           ego                              ego
             +0.05 +0.15         +0.80                             +1.00
             └─── pedestrian ────┘
             └──────── car_blocking_window ─────────────────────────────┘
```

- 겹치는 구간: s ∈ [ego+0.15, ego+0.80], d ∈ [-0.16, 0.16]
- car\_blocking 만 있는 구간: s ∈ [ego+0.80, ego+1.00] 전체 + d ∈ ([-0.255,-0.16) ∪ (0.16,0.255]) 없음(pedestrian 이 더 넓음)
- pedestrian 만 있는 구간: s ∈ [ego+0.05, ego+0.15], d ∈ ([-0.255,-0.16) ∪ (0.16,0.255])

---

## 6. 답변 요약 (사용자 질문에 대한 직접 답)

1. **같지 않다.**
2. Pedestrian 감지 ROI: `ego_s + [0.05, 0.80] × ±0.255 m` (path 기반, 점 판정, 즉시 STOP).
3. car\_blocking\_window: `ego_s + [0.15, 1.00] × ±0.16 m + 박스 겹침` (path 기반, 박스 판정, confirm+zone 게이트, lane\_change 트리거).
4. 둘 다 path(s,d) 기반이라는 **공통점은 있음** — use\_path\_roi=true 라서. 하지만 yaml 파라미터가 **독립적**으로 정의되어 있어 임의로 다르게 튜닝 가능(의도된 설계).
5. 같은 클래스의 객체가 두 ROI 모두에 들어갈 일은 없다: class 11 은 pedestrian ROI 만, 차량 클래스는 car\_blocking\_window 만 거친다 (evaluator 의 class 12 lane\_change ROI 는 dead signal).

---

## 7. 참고 — lab.launch.py 기준 현재 yaml 값 요약

| 파라미터 | 값 | 어디에 영향 |
|---|---|---|
| `use_path_roi` | `true` | pedestrian, evaluator lane\_change 모두 path 기반으로 |
| `use_tracked_objects` | `false` | car\_blocking\_window 는 `_extract_vehicle_obstacles` (legacy path) 로 동작 |
| `s_min` / `s_max` | `0.05` / `1.2` | evaluator 기본 ROI 경계 |
| `path_stop_s_max` | `0.8` | pedestrian 전용 s 끝 |
| `path_stop_roi_margin_m` | `0.08` | pedestrian d 반폭 추가 |
| `roi_margin_m` | `-0.03` | 일반 lane\_change d 반폭 (evaluator dead signal 쪽) |
| `lane_width_m` | `0.35` | d 반폭 기준 lane 폭 |
| `car_min_s_ahead_m` | `0.15` | car\_blocking\_window s 시작 |
| `car_blocking_s_max_m` | `1.0` | car\_blocking\_window s 끝 |
| `car_current_lane_half_width_m` | `0.14` | car\_blocking\_window lane band 반폭 |
| `car_width_overlap_margin_m` | `0.02` | car\_blocking\_window lane band overlap |
| `car_box_length_m` / `car_box_width_m` | `0.40` / `0.20` | car\_blocking\_window 박스 크기 |
| `car_blocking_confirm_frames` | `1` | blocking confirm 프레임 수 |
| `blocking_count_hold_sec` | `0.40` | detection miss 시 blocking count 유지 시간 |
