# Crosswalk 속도 보정 지속시간 + Pedestrian 감지 ROI 방식 분석

> 작성일: 2026-04-24
> 대상: [src/perception_2/scripts/obstacle_roi_filter/](../src/perception_2/scripts/obstacle_roi_filter/) + [params/obstacle_roi_filter.yaml](../src/perception_2/params/obstacle_roi_filter.yaml)
> 두 질문:
>   1. Crosswalk 감지 시 속도 보정이 **얼마나 오래 유지**되는가?
>   2. Pedestrian 감지 로직은 현재 **path 기반** 인가 **직사각형 ROI** 인가?

---

## 0. 결론 요약

- **Crosswalk 속도 보정 지속시간**: **시간 OR 거리** 두 조건 중 **먼저 만족되는 쪽에서 release**. 현재 설정값 기준 대략 **5초 또는 표지판 s+1.0m 통과 시점** 중 빠른 쪽.
  - 시간 hold: `crosswalk_max_hold_sec = 5.0s`
  - 거리 release: `crosswalk_release_s = s_sign + 1.0m` (또는 fallback `car_s + 1.5m`)
  - 감지가 반복되면 **두 조건 모두 `max()`로 연장**되므로 표지판을 계속 보는 동안 사실상 무한 연장 가능.
- **Pedestrian 감지 로직**: **현재 production 설정으로는 `use_path_roi: true`** → **path 기반 s-d ROI**. 단, 소스에는 직사각형 fallback 경로(`in_base_link_roi`) 가 그대로 남아있고 `use_path_roi=false` 면 그 쪽이 쓰인다. **"두 ROI 가 동시에 돌지 않고 flag 에 따라 하나만 선택"** 되는 구조.

---

## 1. Crosswalk 속도 보정: 전체 lifecycle

### 1.1 Pipeline 한 줄 요약

```
[class_id=5 검출] → in_sign_rect → crosswalk_hit
→ crosswalk_count++ → (≥ confirm_frames) → crosswalk_required
→ crosswalk_active = True
   ├─ _crosswalk_active_until_ns  ← max(기존, now + 5s)
   └─ _crosswalk_release_s         ← max(기존, s_sign + 1.0m)
→ build_longitudinal_decision(): target_speed = crosswalk_target_speed (20.0)
→ /longitudinal_cmd 퍼블리시
→ apply_crosswalk_progress(): timed_out OR progressed → active=False
```

### 1.2 Start — 감지 → active 진입

#### 1.2.1 Sign rect 판정 (직사각형 ROI)
[evaluator.py:222-225](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L222-L225)
```python
if class_id in crosswalk_ids and sign_rect_hit:
    crosswalk_hit = True
    event_hit = True
    crosswalk_points.append((x, y))
```

[roi_checks.py:6-7](../src/perception_2/scripts/obstacle_roi_filter/roi_checks.py#L6-L7)
```python
def in_sign_rect(x, y, cfg) -> bool:
    return (0.0 <= x <= cfg.sign_roi_x_m) and (abs(y) <= 0.5 * cfg.sign_roi_y_m)
```

**현재 설정 (yaml)**:
- `sign_roi_x_m: 0.45` — 전방 **0.45 m 안쪽** 에 진입해야 crosswalk 판정
- `sign_roi_y_m: 1.4` — 좌우 **±0.7 m** 폭
- `crosswalk_class_ids: [5]`

> 해석: sign ROI 가 매우 타이트 (전방 45cm). 멀리 보이는 표지판은 무시되고, **차량이 표지판 바로 앞까지 와야** crosswalk 상태가 켜진다. 이는 "crosswalk 를 지나가는 동안만" 속도 보정이 돌도록 하려는 설계로 보임.

#### 1.2.2 Confirm frames
[state_tracker.py:288, 302-304](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L288-L304)
```python
st.crosswalk_count = st.crosswalk_count + 1 if hits.crosswalk_hit else 0
...
st.crosswalk_required = st.crosswalk_count >= max(1, cfg.crosswalk_confirm_frames)
```

**현재 설정**: `crosswalk_confirm_frames: 1` → **단 1프레임** 만 검출되어도 즉시 `crosswalk_required=True`.
즉 감지기 잡음에 매우 민감한 상태. 잘못 한 프레임 잡히면 5초간 서행.

#### 1.2.3 Active 세팅 (hold 타이머 + release s 등록)
[state_tracker.py:317-335](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L317-L335)
```python
if st.crosswalk_required:
    hold_ns = int(max(0.0, cfg.crosswalk_max_hold_sec) * 1e9)   # 5.0s
    st.crosswalk_active = True
    st._crosswalk_active_until_ns = max(
        st._crosswalk_active_until_ns, now_ns + hold_ns
    )
    candidate_release_s = crosswalk_release_s  # projection 결과
    if candidate_release_s is None and st._has_car_s:
        candidate_release_s = st.car_s + cfg.crosswalk_fallback_distance_m  # 1.5m
    if candidate_release_s is not None:
        if st._crosswalk_release_s < 0.0:
            st._crosswalk_release_s = candidate_release_s
        else:
            st._crosswalk_release_s = max(
                st._crosswalk_release_s, candidate_release_s
            )
```

여기서 `crosswalk_release_s` 는 [projection.py:77-136](../src/perception_2/scripts/obstacle_roi_filter/projection.py#L77-L136) 이 계산: **표지판의 각 검출점을 path 에 투영** → `s_sign + crosswalk_release_margin_m(=1.0m)` 중 **가장 먼 값**. Projection 실패 시 **fallback: `car_s + 1.5m`**.

### 1.3 Effect — target\_speed 가 실제로 퍼블리시되는 곳

[state_tracker.py:486-492](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L486-L492) — `build_longitudinal_decision()`
```python
if st.crosswalk_active:
    return LongitudinalDecision(
        command=LONGITUDINAL_COMMAND_CHANGE,  # = "속도 변경"
        reason=LONGITUDINAL_REASON_CROSSWALK,
        highway_mode=st.highway_mode,
        target_speed=float(cfg.crosswalk_target_speed),   # yaml: 20.0
    )
```

`crosswalk_target_speed: 20.0` — 단위는 yaml 상 주석 없음. `highway_target_speed`/`cruise_target_speed` 와 동일 단위일 것(프로젝트 내 cm/s 또는 PWM duty 추정). 값 그대로 downstream control 에 위임.

**중요한 우선순위**: `build_longitudinal_decision` 의 분기 순서는 [state_tracker.py:454-506](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L454-L506):
1. `path_obstacle_active` → **STOP** (pedestrian on path 등)
2. `traffic_light_stop_active` → STOP
3. `stop_active_until_ns` (stop sign hold) → STOP
4. `locked_obstacle_stop_active` → STOP
5. `crosswalk_active` → **CHANGE(target = 20.0)** ← 여기
6. `highway_mode` → CHANGE(highway target)
7. else → CRUISE

즉 **crosswalk 속도 보정은 "stop 류가 하나도 없을 때만"** 적용. pedestrian 이 path ROI 안에 잡히는 순간 즉시 STOP 이 crosswalk CHANGE 를 덮어쓴다.

### 1.4 Release — 언제 풀리는가 (핵심)

[state_tracker.py:395-416](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L395-L416) — `apply_crosswalk_progress()`
```python
def apply_crosswalk_progress(self, now_ns: int) -> None:
    st = self.state
    if not st.crosswalk_active:
        return

    timed_out = (
        st._crosswalk_active_until_ns > 0
        and now_ns >= st._crosswalk_active_until_ns
    )
    progressed = (
        st._has_car_s
        and st._crosswalk_release_s >= 0.0
        and st.car_s >= st._crosswalk_release_s
    )
    if not timed_out and not progressed:
        return

    st.crosswalk_active = False
    st.crosswalk_required = False
    st._crosswalk_release_s = -1.0
    st._crosswalk_active_until_ns = 0
```

**Release 조건: `timed_out OR progressed` — 둘 중 먼저 만족되는 쪽.**

현재 설정에서 실제 지속시간은 케이스별로 다음과 같다:

| 시나리오 | 지속시간 | Release 사유 |
|---|---|---|
| 표지판 1프레임만 잡히고 더 안 보임, 차량 정차 | **5.0s** 후 | timed_out |
| 표지판 여러 프레임 지속, 차량 20km/h 서행 (20 값을 cm/s 로 가정 0.2m/s) | 표지판 s + 1.0m 까지 도달 시간 | progressed |
| 표지판 연속 감지 중 차량이 빠르게 지남 | **표지판 통과 + 1m 지점** 도달 시 | progressed (5s 보다 대체로 빠름) |
| 표지판 미투영 (projection 실패), 차량 전진 | **car\_s 기준 1.5m** 전진 시 | progressed (fallback) |
| 표지판 연속 감지 + 정차 (적색등으로 멈춤) | **무한 연장** 가능. 매 프레임 hold 가 `max()` 로 5s 리셋됨 | 결국 path\_obstacle(STOP) 이 덮어쓰면서 무효화 |

### 1.5 Re-trigger / 누적 동작

감지가 끊기지 않고 계속 들어오면:
- `_crosswalk_active_until_ns = max(old, now+5s)` → 타임아웃이 **매 프레임 5초 뒤로 밀림** (실질 무한 연장).
- `_crosswalk_release_s = max(old, new)` → release s 가 **더 멀리만 이동**. 차량이 표지판을 완전히 지나 새 감지가 없을 때까지 release 가 계속 뒤로 간다.

반대로 감지가 한 번 끊기면:
- `crosswalk_count = 0` 으로 즉시 리셋 ([state_tracker.py:288](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L288)).
- 하지만 `crosswalk_active` 는 `apply_crosswalk_progress` 가 release 조건을 체크할 때까지 유지.
- 결과: 감지가 flicker 하더라도 **active 상태는 5초 또는 release\_s 도달까지 유지**.

### 1.6 Detection timeout (전체 검출 피드 끊김)

[state_tracker.py:354-372](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L354-L372) — `apply_detection_timeout()`
```python
if (now_ns - last_det_ns) > int(cfg.detections_timeout_sec * 1e9):
    st.crosswalk_count = 0
    st.crosswalk_required = False
    ...
```
하지만 이 함수는 `crosswalk_active=False` 로 돌리지 **않음** — `apply_crosswalk_progress` 의 timed\_out/progressed 로만 꺼진다. 즉 **detection node 자체가 죽어도 crosswalk active 는 최대 5초 더 살아있을 수 있다**.

### 1.7 종합: "얼마나 오래 보정되는가" 답변

1. **감지 1회만** (차량 거의 정지): **5초**.
2. **감지 지속 + 정상 주행**: **표지판 s + 1m 까지 도달 시점** (일반적으로 5초보다 빠름).
3. **감지 지속 + 정차**: **감지가 끊길 때까지 → 그 후 최대 5초**.
4. **감지는 연속, 차량은 매우 느림**: 실질적으로 **계속 활성** (timeout 이 매 프레임 재설정됨).
5. **path\_obstacle(pedestrian on path)이 뜨면**: crosswalk active 는 내부적으로 유지되지만 **longitudinal 출력은 STOP 이 우선** (speed 20 으로 퍼블리시 안 됨).

---

## 2. Pedestrian 감지 로직: path 기반 vs 직사각형 ROI

### 2.1 한 줄 결론

- **코드 상으로는 둘 다 구현**되어 있고, **`use_path_roi` 플래그 하나로 배타 선택**.
- **현재 production yaml: `use_path_roi: true`** → 실제 운영은 **path 기반 (s-d)**.
- 같은 검출이 path ROI 와 base\_link 직사각형에 동시 들어가는 경우는 없음 — 둘이 코드 분기로 분리됨.

### 2.2 설정 진입점

[config.py:52](../src/perception_2/scripts/obstacle_roi_filter/config.py#L52) default: `use_path_roi: bool = False`
[params/obstacle_roi_filter.yaml](../src/perception_2/params/obstacle_roi_filter.yaml):
```yaml
use_path_roi: true        # ← production 값
path_stop_class_ids: [11] # PEDESTRIAN
path_stop_s_max: 0.8      # path ROI 종점 (전방 s, meter)
path_stop_roi_margin_m: 0.08
lane_width_m: 0.35
s_min: 0.05
bl_x_min: 0.0             # 직사각형 fallback 용
bl_x_max: 1.5
bl_y_half: 0.3
```

### 2.3 Evaluator flow (production 경로)

[evaluator.py:88-108](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L88-L108)
```python
use_path_roi = bool(cfg.use_path_roi)
...
if use_path_roi:
    car_proj = project_vehicle_to_path(path_cache, pf_pose, cfg, last_car_seg)
    if car_proj is None:
        return None
    s_car, car_seg = car_proj

half_w_base = max(0.0, 0.5 * cfg.lane_width_m + cfg.roi_margin_m)
half_w_path_stop = max(0.0, 0.5 * cfg.lane_width_m + cfg.path_stop_roi_margin_m)
if use_path_roi:
    s_start_base = float(s_car) + cfg.s_min          # 0.05
    s_end_base = float(s_car) + cfg.s_max            # 1.2
    s_end_path_stop = float(s_car) + cfg.path_stop_s_max  # 0.8
else:
    s_start_base = cfg.s_min
    s_end_base = cfg.s_max
    s_end_path_stop = cfg.path_stop_s_max
```

즉 `use_path_roi=True` 면 "ego 의 path 상 위치 `s_car`" 를 기준으로 **ego 앞 0.05m ~ 0.8m 구간 + 좌우 ±(0.35/2 + 0.08) = ±0.255m** 가 pedestrian path ROI.

### 2.4 Pedestrian 에 특화된 ROI 축소

[evaluator.py:38-75](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L38-L75) — `_lane_roi_hit()`
```python
s_start = s_start_base
s_end = s_end_base
half_w = half_w_base
if class_id in path_stop_ids:      # class 11 (PEDESTRIAN)
    s_end = s_end_path_stop        # 1.2 → 0.8 로 단축
    half_w = half_w_path_stop      # margin -0.03 → +0.08 로 더 넓힘

in_s = s_start <= s_p <= s_end
in_cur = in_s and abs(d_p - 0.0) <= half_w
...
path_stop_hit = class_id in path_stop_ids and in_cur
```

**결정적 관찰**:
- **pedestrian 은 lane\_change 등 다른 클래스 대비 s 상한이 짧다** (0.8m < 1.2m) — 멀리 있는 사람은 무시. "앞 80cm 안 에 들어오면 즉시 STOP" 설계.
- **횡방향 폭은 오히려 넓다** (`path_stop_roi_margin_m=+0.08`, 일반 `roi_margin_m=-0.03`). pedestrian 은 lane 가장자리 약간 벗어나 있어도 감지.

### 2.5 Hit → STOP 까지의 flow

[evaluator.py:198-200](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L198-L200)
```python
if path_stop_hit_now:
    path_obstacle_hit = True
    event_hit = True
```

[state_tracker.py:296-301](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L296-L301)
```python
st.path_obstacle_active = bool(hits.path_obstacle_hit)
...
if st.path_obstacle_active:
    st.stop_required = True
```

[state_tracker.py:454-460](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L454-L460)
```python
if st.path_obstacle_active:
    return LongitudinalDecision(
        command=LONGITUDINAL_COMMAND_STOP,
        reason=LONGITUDINAL_REASON_PEDESTRIAN,
        highway_mode=st.highway_mode,
        target_speed=0.0,
    )
```

즉 **pedestrian path hit → 즉시 STOP (confirm frame 없음)**. Crosswalk 와 달리 `_count >= confirm_frames` 로직이 아니라 **그 프레임 hit 이면 바로 active**.

### 2.6 직사각형 fallback (`use_path_roi=false`) — 현재 미사용이지만 코드 존재

[roi_checks.py:20-21](../src/perception_2/scripts/obstacle_roi_filter/roi_checks.py#L20-L21)
```python
def in_base_link_roi(x, y, cfg) -> bool:
    return (cfg.bl_x_min <= x <= cfg.bl_x_max) and (abs(y) <= cfg.bl_y_half)
```

현재 설정: `bl_x_min=0.0, bl_x_max=1.5, bl_y_half=0.3` — base\_link 기준 **전방 0~1.5m, ±0.3m** 직사각형.

[evaluator.py:208-212](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L208-L212) — `use_path_roi=false` 시 이 ROI 가 pedestrian 에 대해서도 동일하게 적용. 하지만 yaml 에서 `true` 이므로 **실제로 이 경로는 현재 실차에서 돌지 않는다**.

### 2.7 roi\_checks.py 에 있는 4개 rect ROI vs path ROI 정리

| 함수 | 대상 | 형태 | 현재 pedestrian 에 쓰이나? |
|---|---|---|---|
| `in_sign_rect` | crosswalk/stop/highway sign | 직사각형 (0.45 × 1.4m) | ✘ sign 전용 |
| `in_park_sign_rect` | parking sign | 직사각형 (1.4 × 1.4m) | ✘ |
| `in_lights_rect` | traffic light | 직사각형 | ✘ |
| `in_base_link_roi` | lane\_change/pedestrian (fallback) | 직사각형 (1.5 × 0.6m) | ✘ (use\_path\_roi=true 이므로) |
| `_lane_roi_hit` (evaluator.py 내부) | lane\_change/pedestrian (primary) | **path 기반 (s, d)** | ✔ |

### 2.8 그래서 "path 기반이냐, 직사각형이냐" 최종 답

- **Pedestrian 은 현재 production 에서 path 기반 (s-d ROI)**.
- 구체 shape: **ego 의 path s 위치 기준 앞 0.05m ~ 0.8m, lane 중심선 ± 0.255m** (lane 경계보다 조금 바깥까지 포함).
- 직사각형 ROI 는 sign/light 계통 전용이며, pedestrian 직사각형 fallback 은 코드에 있으나 flag off 상태.

---

## 3. 두 질문을 엮은 관찰

1. **Crosswalk 감지(sign ROI) 는 직사각형** 인데 **Pedestrian 감지는 path 기반** — ROI 체계가 이원화됨. 이는 sign 은 "정지된 물체의 위치"(직사각형이 자연스러움), pedestrian 은 "도로 주행 방향 기준"(path 가 자연스러움) 이라는 설계 선택.
2. **Crosswalk target\_speed=20 보정은 pedestrian STOP 에 항상 덮여쓰여짐**. 즉 "crosswalk 서행 중 사람이 뛰어들면 즉시 STOP" 은 자동으로 보장되지만, **"crosswalk 위에 서 있는 사람" 과 "path 위 사람" 을 구별하려는 목적** (이전 문서 주제) 에서는 둘 다 `path_obstacle_hit` 로 귀결되어 같은 STOP 이 된다. 분류 로직을 추가하지 않으면 "crosswalk 위 사람" 도 결국 SToP 명령.
3. **Release 가 OR 조건** 인 점은 실차에서 유리: 느리게 지나도 5초 후 풀리고, 빨리 지나면 1m 앞에서 풀림. 다만 **`crosswalk_confirm_frames=1`** 은 false positive 한 프레임으로도 5초 서행이 걸리므로 튜닝 여지 있음.
4. **sign\_roi\_x\_m=0.45** 가 너무 타이트해 "미리 서행" 은 되지 않고 "표지판 바로 앞에서 급 서행" 이 됨. 부드러운 감속을 원하면 이 값을 키워야 하는데, 그러면 지속시간도 같이 늘어나므로 `crosswalk_max_hold_sec` / `release_margin_m` 동반 조정 필요.

---

## 4. 권장 튜닝/설계 개선 포인트 (분석 파생)

1. **`crosswalk_confirm_frames: 1 → 2~3`**: sign FP 1프레임에 5초 서행되는 것은 과도. 2~3프레임 요구가 안전.
2. **`sign_roi_x_m: 0.45 → 0.8~1.0`** (튜닝): 부드러운 감속을 위해 조기 감지. 단 설치 위치상 표지판이 전방 방향을 벗어난 경우 오히려 놓칠 수도 있어 실차 시험 필요.
3. **Crosswalk 위 pedestrian 분류 도입 (이전 분석 문서 참고)**: 현재 구조에서는 `evaluator.py` 에서 `path_stop_hit_now` 를 True 로 올릴 때 crosswalk\_active 여부와 s 좌표를 함께 보고 `LONGITUDINAL_REASON_CROSSWALK` vs `LONGITUDINAL_REASON_PEDESTRIAN` 을 분리할 수 있다. 다만 **build\_longitudinal\_decision 의 분기 순서 상 path\_obstacle 이 먼저** 이므로 분기 위에 "pedestrian on crosswalk → CHANGE 유지" 같은 rule 을 넣어야 함.
4. **`apply_detection_timeout` 에 `crosswalk_active=False` 를 추가**하면 detection 피드 끊김 시 최대 5초 stale 을 막을 수 있음. 단 현재 동작이 **의도적 보수 정책** 일 수 있으므로 변경 전 의도 확인 필요.
5. **직사각형 fallback 경로 제거 vs 유지**: 현재 `use_path_roi=true` 고정이라 `in_base_link_roi` 분기는 dead code 에 가까움. 완전히 제거하면 evaluator 가 단순해지지만, pf\_pose/global\_pose 장애 시 fallback 으로 쓸 수 있다는 장점도 있다 — 지우기보다 주석으로 "fallback only" 로 표시 권장.

---

## 5. 참고 — 관련 설정값 요약 (현재 yaml)

| 항목 | 값 | 의미 |
|---|---|---|
| `use_path_roi` | `true` | pedestrian/lane\_change 를 path 기반 ROI 로 평가 |
| `s_min` | 0.05 | path ROI 시작 (ego 앞) |
| `s_max` | 1.2 | 일반 path ROI 종점 |
| `path_stop_s_max` | 0.8 | **pedestrian 전용** path ROI 종점 |
| `lane_width_m` | 0.35 | path 좌우 폭 계산 기준 |
| `roi_margin_m` | -0.03 | 일반 ROI 좌우 margin |
| `path_stop_roi_margin_m` | 0.08 | pedestrian ROI 좌우 margin (넓음) |
| `sign_roi_x_m` / `sign_roi_y_m` | 0.45 / 1.4 | sign 직사각형 (전방/좌우 전체폭) |
| `bl_x_min`/`bl_x_max`/`bl_y_half` | 0 / 1.5 / 0.3 | base\_link 직사각형 (fallback) |
| `crosswalk_class_ids` | `[5]` | 표지판 class |
| `path_stop_class_ids` | `[11]` | pedestrian class |
| `crosswalk_confirm_frames` | 1 | 필요 연속 감지 수 |
| `crosswalk_max_hold_sec` | 5.0 | 시간 기반 release |
| `crosswalk_release_margin_m` | 1.0 | s\_sign + 1.0m 에서 release |
| `crosswalk_fallback_distance_m` | 1.5 | projection 실패 시 car\_s + 1.5m |
| `crosswalk_target_speed` | 20.0 | crosswalk active 동안 target speed |
