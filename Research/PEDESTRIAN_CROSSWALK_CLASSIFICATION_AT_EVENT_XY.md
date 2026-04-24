# /obstacle_roi/event_xy 에서 Pedestrian 분류 (CROSSWALK vs ROAD) 설계

> 작성일: 2026-04-24
> 목적: `/obstacle_roi/event_xy` 발행 시점에서 **pedestrian (class\_id=11)** 을 **횡단보도 근처 보행자** 와 **일반 도로 보행자** 로 구별해 이름/필드를 달리 발행.
> 전제: downstream 에서 이 토픽을 실제로 소비 중 (사용자 확인).

---

## 0. 한 줄 요약

- **분류 지점**: `_publish_roi_events` 에서 발행 직전. evaluator 가 아닌 **publish 시점**에 하는 것이 유리 (state\_tracker 의 hold/release 상태 활용 가능).
- **분류 기준**: `state_tracker.crosswalk_active` 가 True 이면서 **pedestrian 의 path s** 가 **sign projection s 근처 window** 안에 들어오면 `CROSSWALK_PEDESTRIAN`, 아니면 기본 `PEDESTRIAN`.
- **메시지 포맷**: 호환성 유지를 위해 **class\_name 을 확장** (`PEDESTRIAN` → `PEDESTRIAN_ON_CROSSWALK` / `PEDESTRIAN_ON_ROAD`) 하거나 **CSV 4번째 필드** 추가 중 택1. 아래 Option A 권장.

---

## 1. 현재 파이프라인 복기

```
YOLO detections
  └─► evaluator.evaluate_detections()
        ├─ _lane_roi_hit(class 11 = PEDESTRIAN)
        │   → path_stop_hit_now 시 path_obstacle_hit = True (STOP)
        │   → event_hit = True → event_candidates.append((class_id=11, x, y))
        └─ crosswalk(class 5) → crosswalk_hit=True, crosswalk_points 수집
            → estimate_crosswalk_release_s() 로 s_release 계산

  └─► state_tracker.update_hits()
        → crosswalk_active 유지 (5초 hold or s 진행 release)
        → _crosswalk_release_s 저장

  └─► _publish_roi_events()
        → event_candidates 순회 → map frame 변환 → cooldown/격자 dedupe
        → "class_name,x,y" String 발행
```

**핵심 관찰**:
1. pedestrian 검출의 `s_p, d_p` 는 `_lane_roi_hit` 안에서 이미 계산됨 ([evaluator.py:167-172](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L167-L172)) — **재투영 불필요**.
2. crosswalk active 상태와 release\_s 는 **state\_tracker 에 이미 5초 hold** 되어 있음 ([state_tracker.py:317-335](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L317-L335)) — pedestrian 검출 프레임에 표지판이 가려져도 유지됨.
3. 현재 `DetectionEventCandidate` 는 `(class_id, x, y)` 만 저장 — **s 를 전달하지 않음**. 분류를 하려면 여기에 s 를 얹어야 함.

---

## 2. 분류 지점 선택: publish 시점이 유리한 이유

| 지점 | 장점 | 단점 |
|---|---|---|
| evaluator 안에서 분류 | pedestrian 분기 바로 옆 | 그 프레임의 crosswalk 검출만 보여 신뢰도 떨어짐. hold 로직 없음. |
| **publish 시점 (`_publish_roi_events`)** | **state\_tracker.crosswalk\_active** 와 **`_crosswalk_release_s`** 를 그대로 사용 → **5초 hold 자동 포함** | `DetectionEventCandidate` 에 s 를 실어 보내는 확장 필요 |

→ **publish 시점 선택**. evaluator 는 "s 를 담아만" 주고 분류 책임은 publish 쪽이 지도록 분리.

---

## 3. 분류 규칙 (알고리즘)

### 3.1 입력
- `cand.class_id == 11` (PEDESTRIAN)
- `cand.s` (path arc-length; evaluator 에서 추가 저장)
- `state_tracker.crosswalk_active` (bool)
- `state_tracker._crosswalk_release_s` (m) — `s_sign + crosswalk_release_margin_m(=1.0)` 또는 fallback `car_s + 1.5`

### 3.2 판정 로직

```python
def classify_pedestrian(cand, state, cfg):
    if cand.class_id != 11:
        return None  # 분류 대상 아님
    if not state.crosswalk_active:
        return "PEDESTRIAN_ON_ROAD"
    if cand.s is None:
        return "PEDESTRIAN_ON_ROAD"  # s 없으면 안전측 ROAD
    if state._crosswalk_release_s < 0.0:
        return "PEDESTRIAN_ON_ROAD"

    # s_sign ≈ release_s - crosswalk_release_margin_m
    s_center = state._crosswalk_release_s - cfg.crosswalk_release_margin_m
    half_window = cfg.crosswalk_pedestrian_window_m  # 신규 파라미터

    if (s_center - half_window) <= cand.s <= (s_center + half_window):
        return "PEDESTRIAN_ON_CROSSWALK"
    return "PEDESTRIAN_ON_ROAD"
```

### 3.3 파라미터 권장값
- `crosswalk_pedestrian_window_m`: **1.0 ~ 1.5 m**.
  - Sign 좌표 오차(투영 jitter) + 실제 횡단보도 폭을 흡수.
  - 작게(0.5) 하면 횡단보도 바로 위 사람만 on\_crosswalk 로 잡음 → 횡단보도 입구 대기 보행자는 road 로 분류.
  - 크게(2.0) 하면 횡단보도 근처 인도까지 on\_crosswalk → 과민.
- 초기 튜닝: **1.0 m**로 시작.

### 3.4 (선택) 횡방향 d 검사 추가
횡단보도와 너무 멀리 떨어진(차선 밖 인도) 보행자 포함을 막고 싶으면:
```python
if abs(cand.d) > cfg.crosswalk_pedestrian_lateral_window_m:  # e.g., 0.5 m
    return "PEDESTRIAN_ON_ROAD"
```
초기에는 **미적용 권장** (s 만으로도 충분히 구분되는 경우가 대부분 — 실차 로그로 확인 후 필요 시 도입).

---

## 4. 메시지 포맷 결정

### Option A (권장): class\_name 자체를 확장
```
"PEDESTRIAN_ON_ROAD,12.345,-3.210"
"PEDESTRIAN_ON_CROSSWALK,12.345,-3.210"
```
- **장점**: CSV 필드 수 그대로 3개. downstream 의 split 로직 변경 불필요. class\_name 매칭만 업데이트.
- **단점**: `CUSTOM_CLASS_NAMES` 리스트에 있는 원래 `"PEDESTRIAN"` 과 다른 문자열이므로 downstream 이 `startswith("PEDESTRIAN")` 같은 prefix 매치를 쓰면 안전하고, 정확 매치 쓰면 이쪽에서만 수정.

### Option B: 4번째 필드 추가
```
"PEDESTRIAN,12.345,-3.210,ON_CROSSWALK"
"PEDESTRIAN,12.345,-3.210,ON_ROAD"
```
- **장점**: 원래 class\_name 유지 → prefix 비교 안전. Pedestrian 외 클래스는 여전히 3 필드.
- **단점**: **CSV 필드 수가 가변** → downstream 파서가 split 후 길이 체크 필요. 혼동 유발.

### Option C: 필드 수 고정, 모든 event 에 subtype 컬럼
```
"PEDESTRIAN,12.345,-3.210,ON_CROSSWALK"
"CROSSWALK,12.345,-3.210,-"
"STOPSIGN,12.345,-3.210,-"
```
- 모든 event 에 subtype 필드 추가, pedestrian 외엔 `-` 기본값.
- 가장 형식적으로 깔끔하나 **모든 downstream 영향**.

### 권장: **Option A**
- Prefix 매칭 권장: `name.startswith("PEDESTRIAN")` 로 기존 로직 최대한 보존.
- downstream 이 "PEDESTRIAN\_ON\_CROSSWALK" 만 특별 처리하고 나머지는 "PEDESTRIAN" 과 동일하게 처리하면 OK.

---

## 5. 구현 단계

### Step 1. evaluator: `DetectionEventCandidate` 확장
[evaluator.py:14-19](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L14-L19)
```python
@dataclass
class DetectionEventCandidate:
    class_id: int
    x: float
    y: float
    s: Optional[float] = None   # 추가
    d: Optional[float] = None   # 추가
```

그리고 [evaluator.py:256-262](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L256-L262) 의 append 에서:
```python
event_candidates.append(
    DetectionEventCandidate(
        class_id=class_id,
        x=x, y=y,
        s=s_p, d=d_p,   # _lane_roi_hit 분기에서 이미 계산됨
    )
)
```
`s_p, d_p` 는 pedestrian/lane\_change 같은 `needs_lane_roi` 분기에선 값이 있고, 그 외(stop sign, crosswalk sign)는 None 으로 남음 — 분류가 pedestrian 에만 돌므로 무해.

### Step 2. config.py / yaml: 신규 파라미터
```python
# config.py
crosswalk_pedestrian_window_m: float = 1.0
# crosswalk_pedestrian_lateral_window_m: float = 0.5  # 선택 (도입 유보)
```
```yaml
# params/obstacle_roi_filter.yaml
crosswalk_pedestrian_window_m: 1.0
```

### Step 3. obstacle\_roi\_filter.py: publish 시점 분류 로직
[obstacle_roi_filter.py:2168-2197](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L2168-L2197) 순회 안에서:
```python
class_name = (
    CUSTOM_CLASS_NAMES[cand.class_id]
    if 0 <= cand.class_id < len(CUSTOM_CLASS_NAMES)
    else str(cand.class_id)
)

# ▼ pedestrian 분류 추가
if cand.class_id == 11:  # PEDESTRIAN
    class_name = self._classify_pedestrian_name(cand)

x_out = round(float(map_x), 3)
...
```
헬퍼:
```python
def _classify_pedestrian_name(self, cand) -> str:
    st = self.state_tracker.state
    if not st.crosswalk_active or cand.s is None or st._crosswalk_release_s < 0.0:
        return "PEDESTRIAN_ON_ROAD"
    s_center = st._crosswalk_release_s - self.cfg.crosswalk_release_margin_m
    window = self.cfg.crosswalk_pedestrian_window_m
    if (s_center - window) <= float(cand.s) <= (s_center + window):
        return "PEDESTRIAN_ON_CROSSWALK"
    return "PEDESTRIAN_ON_ROAD"
```

### Step 4. 쿨다운/격자 dedupe 키 고려
[obstacle_roi_filter.py:2174-2187](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L2174-L2187) 은 **class\_id + 격자 좌표** 로 중복 억제. class\_name 을 바꿔도 `class_id==11` 그대로이므로 dedupe 키 영향 없음. 바람직 — 같은 보행자가 분류만 바뀌어 떨거나 두 번 발행되지 않음.

만약 분류별로 분리 발행(예: 분류 바뀌는 순간은 즉시 발행)하고 싶다면 dedupe 키에 name 추가:
```python
near_key = (class_id, class_name, qx + dx, qy + dy)
```

---

## 6. Failure 모드 / 엣지 케이스

| 케이스 | 결과 | 처리 |
|---|---|---|
| Pedestrian 검출됐는데 path 투영 실패 (`s_p is None`) | ON\_ROAD 로 안전측 분류 | 현재 로직이 그렇게 함 — 추가 처리 불필요 |
| crosswalk\_active=False (표지판 한 번도 안 본 상태) | 항상 ON\_ROAD | 의도대로 |
| 표지판 FP 한 프레임에 crosswalk\_active 튐 → 5초 hold | 그동안 근처 보행자 전부 ON\_CROSSWALK 로 분류 | `crosswalk_confirm_frames` 를 1→2~3 으로 올리면 개선 (기존 튜닝 항목) |
| 보행자의 s 가 sign 보다 훨씬 앞/뒤 | window 밖이면 ON\_ROAD | 정상 |
| 연속 횡단보도 2개 (e.g., 양방향 도로) | state\_tracker 는 `max(release_s)` 만 저장 → 더 먼 쪽 1곳만 분류 기준으로 사용 | 1차 구현 OK. 필요 시 `list[s_sign_i]` 로 확장 |
| 보행자가 횡단보도 바깥 인도에서 차선 쪽으로 걸어옴 | s 는 sign 근처이지만 d 가 큼 → 지금 로직은 ON\_CROSSWALK 로 잡힘 | `crosswalk_pedestrian_lateral_window_m` 추가로 제한 가능 (Step 2.3) |

---

## 7. 검증 / 테스트 전략

1. **단위 로직 검증** (mock state):
   - `crosswalk_active=False, s=None/any` → ON\_ROAD
   - `crosswalk_active=True, release_s=3.0, s=2.0, window=1.0` → ON\_CROSSWALK (s\_center=2.0)
   - `crosswalk_active=True, release_s=3.0, s=0.5, window=1.0` → ON\_ROAD
2. **실차/rosbag 검증**:
   - 사람 모형을 횡단보도 위에 두고 표지판 인식 시 `/obstacle_roi/event_xy` 에 **`PEDESTRIAN_ON_CROSSWALK`** 이 찍히는지 echo.
   - 횡단보도 없는 일반 직선 구간에서 사람 모형 놓고 → `PEDESTRIAN_ON_ROAD` 확인.
   - 표지판 한 번 본 뒤 가린 상태에서 → 5초 hold 동안 여전히 CROSSWALK 로 분류되는지 (hold 동작 확인).
3. **Regression**: 표지판 전혀 없는 lab 주행 1바퀴 → 모든 보행자 이벤트가 `PEDESTRIAN_ON_ROAD` 로만 나오는지.

---

## 8. downstream 측에 필요한 변경 (사용자 쪽)

현재 downstream 이 class\_name 을 어떻게 처리 중인지에 따라:
- **정확 매치 (`name == "PEDESTRIAN"`)** 를 쓰고 있었으면: `"PEDESTRIAN_ON_ROAD"` / `"PEDESTRIAN_ON_CROSSWALK"` 분기 추가 필요.
- **Prefix 매치 (`name.startswith("PEDESTRIAN")`)** 를 쓰고 있었으면: 기존 로직 유지 + 필요 시 추가 세분화 로직만 얹기.
- **정규식/enum 매핑** 이 있으면: 두 새 이름을 등록.

→ downstream 파서에 "PEDESTRIAN" prefix 기반 분기로 먼저 호환 유지하고, 이후 세분화 로직 추가하는 순서 권장.

---

## 9. 파라미터 요약 (신규)

| 파라미터 | 기본값 | 용도 |
|---|---|---|
| `crosswalk_pedestrian_window_m` | 1.0 m | pedestrian s 가 sign 투영 s ± window 안이면 on\_crosswalk 분류 |
| `crosswalk_pedestrian_lateral_window_m` *(선택)* | 0.5 m | d 제한 추가 (기본 미적용) |

기존 파라미터 중 영향을 주는 것:
- `crosswalk_release_margin_m` (1.0): `s_center = release_s - margin` 계산에 그대로 사용.
- `crosswalk_confirm_frames` (1 → 2~3 권장): false positive 한 프레임에 5초 동안 분류 오염 방지.
- `crosswalk_max_hold_sec` (5.0): hold 지속시간. 분류 "기억" 기간과 동일.
- `sign_roi_x_m` (0.45): 표지판 자체의 감지 거리 제한 — 이게 타이트하면 차량이 표지판 근처 와야 crosswalk\_active 가 켜짐 → 먼 거리 보행자는 road 로 분류됨. 필요 시 확대.

---

## 10. 구현 순서 권장 (작은 patch)

1. **Patch 1**: `DetectionEventCandidate` 에 s/d 필드 추가 + evaluator 에서 채워 넣기 + config 에 `crosswalk_pedestrian_window_m` 추가. 분류 로직은 아직 없음 — **기존 동작 동일**.
2. **Patch 2**: `_publish_roi_events` 에서 pedestrian 분류 로직 적용. downstream 파서는 아직 prefix 기반 유지해서 호환.
3. **Patch 3 (downstream)**: `PEDESTRIAN_ON_CROSSWALK` 분기 처리 추가.
4. **Patch 4 (튜닝)**: `crosswalk_confirm_frames` 2~3 로 올리기, `crosswalk_pedestrian_window_m` 실차 조정.

각 patch 커밋 뒤 실차 1바퀴로 회귀 확인.

---

## 11. 이전 분석 문서와의 연결

- [CROSSWALK_PEDESTRIAN_CLASSIFICATION_ANALYSIS.md](CROSSWALK_PEDESTRIAN_CLASSIFICATION_ANALYSIS.md) — 분류 방식 선택(A vs B vs Hybrid). 이번 문서가 **B안(sign 기반)의 구체 구현** 에 해당.
- [CROSSWALK_HOLD_AND_PEDESTRIAN_ROI_ANALYSIS.md](CROSSWALK_HOLD_AND_PEDESTRIAN_ROI_ANALYSIS.md) — state\_tracker 의 crosswalk\_active hold/release 동작 상세. 본 설계가 그 state 를 그대로 재활용.
- [PEDESTRIAN_VS_CAR_BLOCKING_PARAMETERS.md](PEDESTRIAN_VS_CAR_BLOCKING_PARAMETERS.md) — pedestrian path ROI 파라미터 정리. 본 설계는 그 ROI 안에 들어온 pedestrian 에 한해 분류 추가.
