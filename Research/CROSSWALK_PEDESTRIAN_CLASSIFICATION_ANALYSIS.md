# 횡단보도 위 pedestrian vs 도로 위 pedestrian 구별 방식 분석

> 작성일: 2026-04-24
> 범위: [src/perception_2/scripts/obstacle_roi_filter/](../src/perception_2/scripts/obstacle_roi_filter/)
> 질문: 같은 "pedestrian" 검출이라도 **횡단보도 위** 인지 **일반 도로** 인지에 따라 정지/서행/무시 처리를 다르게 해야 한다. 어떤 기준으로 구별해야 안정적인가?
>   - A안: **자동차(ego) 위치** 를 기준으로 구별
>   - B안: **횡단보도 표지판 감지** → 그 뒤 장애물을 crosswalk pedestrian 으로 분류

---

## 0. 결론 먼저

- **권장: B안(표지판 기반) 을 1차로 쓰고, A안(맵 zone) 은 "fallback/검증"** 로 덧붙이는 **Hybrid**.
  - 이유 1: 프로젝트에 **이미 표지판 기반 crosswalk 검출(class\_id=5) 과 arc-length projection 이 production code 로 존재**한다. 즉 B안 은 "신규 구현" 이 아니라 "기존 자산 재활용".
  - 이유 2: CLAUDE.md 원칙 — "global pose 는 흔들릴 수 있으므로 절대적으로 신뢰하지 않는다". A안 단독은 global pose 신뢰도에 결과가 직결.
  - 이유 3: BFMC 트랙은 고정이라 map zone 을 **backup** 으로 두면 sign 놓쳤을 때의 회복이 쉽다. A안을 1차로 쓰기엔 graphml 에 아직 crosswalk zone 메타데이터가 없다.
- **A안을 1차 기준으로 쓰면 위험**: global\_pose 노이즈 + graphml 재-annotation 비용 + ROI 경계 튜닝이 동시에 문제.
- **B안만으로 운영해도 1차 테스트는 가능**하지만, 표지판 occlusion 케이스(다른 차량/사람 가림)에서 misclassify 가 발생 → hybrid 로 마감.

---

## 1. 현재 코드 자산 정리 (이게 결론을 좌우한다)

### 1.1 이미 있는 것
| 자산 | 위치 | 역할 |
|---|---|---|
| CROSSWALK class (class\_id=5) | [config.py:99](../src/perception_2/scripts/obstacle_roi_filter/config.py#L99) | YOLO 검출 클래스 |
| PEDESTRIAN class (class\_id=11) | [obstacle_roi_filter.py:66-80](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L66-L80) | 보행자 클래스 |
| `estimate_crosswalk_release_s()` | [projection.py:77-108](../src/perception_2/scripts/obstacle_roi_filter/projection.py#L77-L108) | 표지판 → path arc-length 투영 |
| `project_detection_to_path()` | [projection.py:46-74](../src/perception_2/scripts/obstacle_roi_filter/projection.py#L46-L74) | 임의 검출 (x,y) → (s,d) |
| `sign_roi` (sign\_roi\_x\_m, sign\_roi\_y\_m) | [roi_checks.py:6-7](../src/perception_2/scripts/obstacle_roi_filter/roi_checks.py#L6-L7) | 전방 고정 ROI (base\_link) |
| `crosswalk_release_margin_m = 1.0` | [config.py:87](../src/perception_2/scripts/obstacle_roi_filter/config.py#L87) | 표지판 통과 후 release 거리 |
| `crosswalk_max_hold_sec = 5.0` | [config.py:138](../src/perception_2/scripts/obstacle_roi_filter/config.py#L138) | 표지판 lost 후 홀드 시간 |
| `LONGITUDINAL_REASON_PEDESTRIAN=1` / `LONGITUDINAL_REASON_CROSSWALK=4` | [state_tracker.py:1-18](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L1-L18) | **이미 두 이유를 분리 운영 중** |
| `pf_pose` (`/global_pose`) 구독 | [obstacle_roi_filter.py:293](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L293) | ego pose → path frame 변환 |

> **핵심 관찰**: 코드는 이미 "crosswalk 검출 → release\_s 계산 → hold/release 상태기계" 까지 완성돼 있다. 다만 **pedestrian 을 "crosswalk 위인지" 로 분류하는 소비자** 가 없다. `crosswalk_release_s` 는 지금은 "차량 자체가 멈췄다 출발하는 release gate" 로만 쓰임 ([evaluator.py 경로 참고](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py)).

### 1.2 없는 것
- `/home/dongmin/seame/seame_ros/src/perception/maps/lab_track_v1.graphml` 에 **crosswalk zone 메타데이터 없음**. 현재 graphml 은 (x,y) 노드와 edge topology 뿐.
- Map 기반 zone yaml/csv 도 현재 없음. `/in_lane_change_zone` 같은 외부 bool 은 있으나 crosswalk 용은 없음.
- Pedestrian 의 "path 상 s 좌표" 와 "가장 가까운 crosswalk s 좌표" 를 직접 비교하는 로직 없음 (이게 B안 핵심).

---

## 2. A안: 자동차 위치 기준 분류

### 2.1 아이디어
- Map(graphml 또는 yaml)에 **crosswalk zone** 을 (s\_start, s\_end) 또는 (x, y, radius) 로 사전 등록.
- 매 tick 마다 `ego_s` (ego 의 path arc-length) 가 crosswalk zone 안에 있는지 판정.
- Zone 내부에서 검출된 pedestrian = "crosswalk 위 pedestrian"; 외부 = "도로 pedestrian".

### 2.2 구현 난이도
- 저장소: `lab_track_v1.graphml` 에 `<data key="is_crosswalk">true</data>` 같은 속성을 node/edge 에 추가하거나, 별도 `crosswalks.yaml` 로 관리.
- 런타임: 이미 `pf_pose` 가 path frame 으로 투영되므로 `ego_s` 는 값싸게 얻어짐. zone 비교는 리스트 lookup.

### 2.3 장점
- **표지판 가림(occlusion) 에 강함**: 다른 차량/사람/카메라 각도 문제와 무관.
- **검출 실패 의존 없음**: sign detector FN/FP 와 분리.
- 정적 데이터라 디버그가 쉽다 — rviz 에서 zone 고정 polygon 으로 그려볼 수 있음.
- 한 번 annotation 끝나면 **매우 안정**.

### 2.4 단점 / 리스크
1. **Global pose 노이즈에 직결**. CLAUDE.md 가 명시적으로 경계하는 지점. `pf_pose` 가 순간 1–2m 점프하면 pedestrian 이 zone 안/밖을 왔다갔다 → 분류 flip.
   - 완화: state\_tracker 에 confirm\_frames 추가, hysteresis (`in_zone_enter_hys` / `in_zone_exit_hys`) 분리 필요. 기존 `crosswalk_confirm_frames` 처럼.
2. **Map annotation 비용**: BFMC 트랙마다 crosswalk 좌표를 측정해 입력해야 함. 트랙 바뀌면 재작업. 대회 규정에 트랙 crosswalk 위치 좌표가 제공되면 비용 0. 안 주어지면 실측 필요.
3. **Path 가 crosswalk 영역을 통과하지 않으면 zone 판정이 어색**. 예: crosswalk 가 path 오른쪽으로 1m 떨어져 있는데 pedestrian 이 거기 서 있으면, ego\_s 기반 단순 비교로는 놓친다. **(s, d) 모두 검사해야 해서 결국 pedestrian 의 path 투영이 필요** → B안과 로직이 수렴.
4. **Zone 안에 차량이 "근처에 있다" 와 "한참 멀리서 보인다" 가 구별 안 됨**. 예: ego 가 zone 100m 전에 있어도 zone 자체는 계속 "crosswalk 영역" 이라 전방 pedestrian 이 zone 좌표에 있으면 crosswalk 로 분류. 이게 원하는 동작이긴 한데, **ego 위치 기준** 이라는 말과 실제로는 충돌 (ego 위치는 거의 안 쓰고 zone + pedestrian 의 map 좌표만 씀).

> 💡 **중요**: "자동차 위치 기준" 이라는 표현이 오해를 부르는데, 사실 이 방식의 본질은 **"map 에 crosswalk zone 을 박아놓고 pedestrian 이 그 zone 안이냐"** 다. ego 위치는 "ego 가 그 zone 을 지나갔는지 확인해서 release 하는 용도" 로만 기능.

### 2.5 failure 모드
| 상황 | 결과 |
|---|---|
| pf\_pose jump 1m | zone 경계 근처 pedestrian 이 flip |
| 트랙 재배치 (zone 위치 달라짐) | 분류 완전 오류 |
| Crosswalk 근처 도로에 서 있는 pedestrian (대기 중) | zone 설정에 따라 "도로" 혹은 "crosswalk" — 어느 쪽이든 논란의 여지 |

---

## 3. B안: 표지판 감지 → 장애물 분류

### 3.1 아이디어
- Camera 로 **crosswalk 표지판(class\_id=5)** 검출 → `estimate_crosswalk_release_s()` 로 **path 위 s\_crosswalk\_center 확정**.
- 매 pedestrian 검출에 대해서도 path 투영해 **s\_ped** 얻기.
- `|s_ped - s_crosswalk_center| < crosswalk_window_m` 이면 → **"crosswalk pedestrian"**. 그 외 → **"도로 pedestrian"**.
- Hold 정책: 표지판을 지나간 뒤에도 `crosswalk_max_hold_sec` (현재 5.0s) 동안 "최근 crosswalk 위치" 를 유효로 유지 → 표지판이 FOV 밖으로 나가도 분류 기준 유지.

### 3.2 구현 난이도
- **이미 있는 부품** 으로 거의 커버:
  - `estimate_crosswalk_release_s_from_points` 가 point 하나당 projection 을 돌려준다. 이 함수의 "best" 선택 부분만 바꿔 **s 중심값(혹은 range)** 을 별도 state 로 보관.
  - Pedestrian 분류기는 `evaluator` 에 hook 한 줄: `if abs(s_ped - s_cw) < W: reason = CROSSWALK else: reason = PEDESTRIAN`.
- 추가 config:
  - `crosswalk_window_m` (표지판 s 기준 앞/뒤 몇 m 를 crosswalk 영역으로 볼지, 예: 1.5m)
  - `crosswalk_lateral_window_m` (path 좌표계 d 방향 허용 폭, 예: 1.0m — 횡단보도 옆 인도 서 있는 사람 포함 여부)

### 3.3 장점
- **기존 코드 재활용 99%**. projection, sign\_roi, release\_margin, max\_hold\_sec 전부 그대로.
- **map 에 의존하지 않음** → 트랙 재배치 시 annotation 0.
- **로컬 센서 기반** 이라 global\_pose 가 조금 밀려도 s 좌표는 camera 기준이라 상대적으로 robust.
- state\_tracker 에 이미 `LONGITUDINAL_REASON_CROSSWALK` 분기가 있어서 downstream (longitudinal\_command) 변경 최소화.

### 3.4 단점 / 리스크
1. **표지판 occlusion / miss**. 표지판을 아직 못 봤거나, 근접해 FOV 밖이면 B안 단독은 pedestrian 을 "도로" 로 분류. 특히 카메라 가까이 가면 판 자체가 frame out 되는 것이 전형적 실수 케이스.
   - 완화: `crosswalk_max_hold_sec` 5.0s 가 이미 존재. 더 올리거나, **"pedestrian 이 path 앞에 갑자기 등장했는데 어디서도 crosswalk 감지 기록이 없다"** 는 케이스에 대한 safe-fallback 필요.
2. **표지판 False Positive** (벽지/포스터/반사) → 엉뚱한 s 좌표에 crosswalk 판정 → 그 근처 pedestrian 을 "crosswalk" 로 오분류. 반대로 안전측(정지) 이라 위험도는 낮음.
3. **D455f depth 노이즈**: 표지판 bbox center 의 3D 위치가 흔들리면 s\_crosswalk 가 진동. → 이미 `crosswalk_confirm_frames=1` 이 있으나 실차에선 2–3 으로 올리는 튜닝 필요 가능.

### 3.5 failure 모드
| 상황 | 결과 |
|---|---|
| 표지판 occlusion (다른 차에 가림) | 첫 감지 전이면 "도로" 오분류. 한 번이라도 감지 후면 hold 로 커버. |
| 표지판 FN (검출기 성능) | 동일 |
| 표지판을 지나친 직후 FOV out | hold 5s 동안 유지 → OK |
| Crosswalk 두 개 연속 (트랙에 2개) | 현재 release 로직이 `best` 하나만 잡음 — **"가장 가까운 것 하나" 기준 분류 가능**. 두 개 이상 동시 관리 원하면 list state 필요. |

---

## 4. C안(권장): Hybrid — B 1차 + A fallback/검증

### 4.1 아이디어
- **1차 판정: B안**. 표지판 검출 + hold 로 매 pedestrian 의 (s, d) 와 비교해 CROSSWALK/PEDESTRIAN 분류.
- **2차 강화: A안 (lightweight)**. graphml 또는 `crosswalks.yaml` 에 알려진 crosswalk s 구간을 등록해두고 **B안이 hold 도 만료된 상태에서** pedestrian 의 s 가 그 구간과 겹치면 "crosswalk" 로 상향 조정.
- **상호 검증**: B안이 판정한 s\_crosswalk 가 map 등록값과 ± N m 안에서 일치하는지 로그. 불일치가 쌓이면 annotation 오류 or sign detector 오작동 경보.

### 4.2 왜 Hybrid 가 실차에 유리한가
- **안전측으로 수렴**. B 놓쳤을 때 A 가 받아주고, A 좌표가 부정확하면 B 가 교정.
- **디버깅 쉬움**. 두 판정의 불일치 로그만 보면 어느 쪽 문제인지 바로 판별.
- **실차 안정성 우선** 이라는 CLAUDE.md 기조와 일치: "복구 가능하고 디버깅 쉬운 구조".
- 구현 비용 적음: B 는 수정 최소, A 는 static lookup 만 추가.

### 4.3 단계적 도입 순서
1. **Step 1**: B안 최소 구현. `state_tracker` 에 `last_crosswalk_s`, `last_crosswalk_stamp` 저장. evaluator 의 pedestrian 분류 분기 한 줄 추가. **실차 1회** 로 동작 확인.
2. **Step 2**: B안 튜닝. `crosswalk_window_m` / `crosswalk_lateral_window_m` / confirm frames / hold sec 조절.
3. **Step 3**: **실패 케이스 수집**. 표지판을 언제 놓치는지 rosbag 남기기. 실패가 실제로 문제될 때만 A 도입.
4. **Step 4 (필요시)**: `crosswalks.yaml` 또는 graphml `is_crosswalk` 속성 추가. loader + zone lookup 구현. B 의 hold 만료 시 백업으로만 사용.

> "하지 않기" 도 의사결정이다. Step 3 에서 B 만으로 충분히 안정적이면 A 는 도입하지 않는 게 최선 (복잡도 최소).

---

## 5. 제안 구현 스케치 (Step 1 기준)

### 5.1 State 확장
```python
# state_tracker.py
class StateTracker:
    def __init__(...):
        ...
        self._last_crosswalk_s: Optional[float] = None
        self._last_crosswalk_stamp: Optional[Time] = None
```

### 5.2 Projection 결과 활용 변경
`estimate_crosswalk_release_s_from_points` 는 release 용 "가장 먼 s + margin" 을 돌려주는데, 분류 용으로는 **중심 s 범위** 가 필요. 기존 함수는 건드리지 말고, 옆에 하나 추가:

```python
# projection.py
def estimate_crosswalk_center_s(
    crosswalk_points, path_cache, pf_pose, cfg, car_seg
) -> Optional[Tuple[float, float]]:
    """Return (s_min, s_max) of projected crosswalk sign points, no margin."""
    s_values = []
    for (x, y) in crosswalk_points:
        proj = project_detection_to_path(path_cache, pf_pose, cfg, car_seg, x, y)
        if proj is not None:
            s_values.append(proj[0])
    if not s_values:
        return None
    return (min(s_values), max(s_values))
```

### 5.3 Evaluator 분류 분기
```python
# evaluator.py (개념)
def classify_pedestrian(det_sd, state: StateTracker, cfg):
    s_ped, d_ped = det_sd
    cw = state.get_crosswalk_s_range(now)   # hold 만료되면 None
    if cw is not None:
        s_min, s_max = cw
        window = cfg.crosswalk_window_m
        lat   = cfg.crosswalk_lateral_window_m
        if (s_min - window) <= s_ped <= (s_max + window) and abs(d_ped) <= lat:
            return LONGITUDINAL_REASON_CROSSWALK
    return LONGITUDINAL_REASON_PEDESTRIAN
```

### 5.4 소비 측 행동 분기 (별도 작업)
현재 downstream(longitudinal\_command) 에서 두 reason 을 어떻게 처리하는지 확인 후:
- CROSSWALK: `crosswalk_target_speed=20` 로 **서행** 혹은 **정지 후 판단**.
- PEDESTRIAN: 긴급 정지.

이건 별도 컨트롤 로직 결정이라 이 문서 범위 밖.

---

## 6. 비교 요약표

| 항목 | A안 (vehicle/map zone) | B안 (sign detection) | C안 (Hybrid) |
|---|---|---|---|
| **기존 코드 재활용** | 낮음 (zone loader 신규) | **매우 높음** (projection/hold 이미 있음) | 높음 |
| **graphml 변경 필요** | ✔ | ✘ | 선택 |
| **global\_pose 노이즈 민감도** | **높음** | 중간 | 중간 (상호 보정) |
| **표지판 occlusion 대응** | ✔ 강함 | 약함 (hold 로 완화) | ✔ 강함 |
| **표지판 FP 대응** | ✔ | 약함 | 중간 |
| **트랙 변경 재작업** | 필요 | 불필요 | zone 만 갱신 |
| **디버깅 난이도** | 낮음 (정적) | 중간 (시간 의존) | 중간 |
| **CLAUDE.md "작은 patch 우선" 부합** | 중간 (신규 모듈) | **높음** | 중간 |
| **오탐 시 안전측인가** | 대체로 ✔ | ✔ (hold 로 연장) | ✔ |
| **1차 구현 작업량** | 중간 | **작음** | 중간 |

---

## 7. 최종 권장

1. **Step 1 으로 B안만 먼저 구현**. 이미 `class_id=5` 검출과 `estimate_crosswalk_release_s` 가 있으므로 state\_tracker 에 s-range hold 추가 + evaluator 에 분류 분기 한 개 추가 수준.
2. **실차 1바퀴** 돌려서 misclassify 로그 수집. 문제는 거의 확실히 **"표지판 뒤늦게 감지 → pedestrian 이 먼저 등장"** 케이스일 것.
3. 문제가 실제로 발생해야만 **A안 annotation** 추가 (Step 4).
4. **"ego 위치 기준" 이라는 표현이 직관적으로 떠오르는 함정을 주의**: 본질은 ego 위치가 아니라 **map 에 박은 zone 이 필요하다** 는 뜻이고, zone annotation 비용과 pose 노이즈 비용이 같이 생긴다. 반대로 sign 기반은 **차가 어디 있든 상관없이 path 위 crosswalk s** 를 얻어 pedestrian 의 path 투영과 비교하는 방식이라, 실제로는 sign 방식이 더 **"로컬 센서-일관적"** 이다.

---

## 8. 추가로 확인하면 좋은 것들

- `evaluator.py` 에서 `LONGITUDINAL_REASON_CROSSWALK` 가 현재 어떤 조건으로 세팅되는지 최신 로직 확인 (현재는 release gate 용).
- `/home/dongmin/seame/seame_ros/src/perception/maps/lab_track_v1.graphml` 의 d2 key 및 attr.name 에 crosswalk 관련 속성이 혹시 숨어있는지 재확인.
- BFMC 대회 규정 문서에 track crosswalk 위치 (x,y) 가 제공되는지 — 제공되면 Step 4 비용이 대폭 감소해 Hybrid 가 거의 공짜.
- Pedestrian 검출기가 "crosswalk 위 서 있는 마네킹" 을 PEDESTRIAN 으로 잘 잡는지(검출 성능 자체) — 이것부터 불안정하면 분류 논쟁이 의미 없음.
