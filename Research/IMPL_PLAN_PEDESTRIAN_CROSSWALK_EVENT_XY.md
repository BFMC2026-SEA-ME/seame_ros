# 구현 계획 — `/obstacle_roi/event_xy` 에 Pedestrian 분류 (Option A, 단순 규칙)

> 작성일: 2026-04-24
> 대상: [src/perception_2/scripts/obstacle_roi_filter/](../src/perception_2/scripts/obstacle_roi_filter/)
> 선행 문서: [PEDESTRIAN_CROSSWALK_CLASSIFICATION_AT_EVENT_XY.md](PEDESTRIAN_CROSSWALK_CLASSIFICATION_AT_EVENT_XY.md)
> 변경점: 이전 문서에서 제안한 s-window 체크를 **제거**하고 `crosswalk_active` 단순 규칙으로 확정.

---

## 0. 한 줄 요약

두 개의 patch:
1. **Patch A** (선행, 분류 품질 개선): **crosswalk 전용 sign ROI 분리**. 현재 `sign_roi_x_m=0.45` 는 stop/highway 표지판과 공유되어 crosswalk 만 넓힐 수 없음. `crosswalk_sign_roi_x_m` / `crosswalk_sign_roi_y_m` 신규 파라미터와 `in_crosswalk_sign_rect` 함수를 추가해 crosswalk 만 더 먼 거리에서 감지하도록 분리.
2. **Patch B** (메인, 분류 발행): `/obstacle_roi/event_xy` 발행 직전, **class\_id == 11** (PEDESTRIAN) 일 때 `state.crosswalk_active` 값에 따라 class\_name 을 `PEDESTRIAN_ON_CROSSWALK` / `PEDESTRIAN_ON_ROAD` 로 치환.

Patch A 는 Patch B 없이도 가치가 있고(crosswalk\_active 가 더 일찍 켜져 기존 서행 로직의 반응 개선), Patch B 는 Patch A 결과를 자연스럽게 이어받음.

---

## 1. 분류 규칙 (확정)

```python
if class_id != 11:
    # 기존 이름 그대로 (CROSSWALK, STOPSIGN, CAR, ...)
    name = CUSTOM_CLASS_NAMES[class_id]
else:
    if state.crosswalk_active:
        name = "PEDESTRIAN_ON_CROSSWALK"
    else:
        name = "PEDESTRIAN_ON_ROAD"
```

- 파라미터 추가 없음.
- `DetectionEventCandidate` 확장 없음.
- 쿨다운/격자 dedupe 키 변경 없음 (`class_id=11` 그대로).

---

## 2. 수정 대상 파일 정리

### Patch A — Crosswalk sign ROI 분리

| 파일 | 위치 | 변경 유형 |
|---|---|---|
| [config.py](../src/perception_2/scripts/obstacle_roi_filter/config.py) | ~L82, ~L318 | 필드 2개 + 로더 2줄 추가 |
| [params/obstacle_roi_filter.yaml](../src/perception_2/params/obstacle_roi_filter.yaml) | sign\_roi 근방 | 2줄 추가 |
| [roi_checks.py](../src/perception_2/scripts/obstacle_roi_filter/roi_checks.py) | EOF | 함수 1개 추가 (4줄) |
| [evaluator.py](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py) | L10, L152~, L165, L222 | import 수정 + 변수 추가 + 기존 `sign_rect_hit` 의 **crosswalk 경로만** 교체 |
| [projection.py](../src/perception_2/scripts/obstacle_roi_filter/projection.py) | L8, L97 | import 수정 + 1줄 교체 |

### Patch B — Event 분류 발행

| 파일 | 위치 | 변경 유형 |
|---|---|---|
| [obstacle_roi_filter.py](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py) | 2188~2192 | 분류 로직 추가 (6~8줄) |

**Patch A+B 합쳐 총 5 파일, 약 20줄 남짓**입니다.

---

## 3. 상세 코드 변경

### Patch A — Crosswalk sign ROI 분리

#### 3.A.1 `config.py` — 파라미터 필드 추가
기존 `sign_roi_x_m`, `sign_roi_y_m` 근방 ([config.py:81-83](../src/perception_2/scripts/obstacle_roi_filter/config.py) 부근) 에:
```python
sign_roi_x_m: float = 0.45
sign_roi_y_m: float = 1.4
# NEW — crosswalk 전용 (보행자 분류 timing 확보 위해 더 먼 거리에서 감지)
crosswalk_sign_roi_x_m: float = 1.0
crosswalk_sign_roi_y_m: float = 1.4
```
로더 ([config.py:318 근방](../src/perception_2/scripts/obstacle_roi_filter/config.py)) 에 2줄 추가:
```python
crosswalk_sign_roi_x_m=float(gp("crosswalk_sign_roi_x_m")),
crosswalk_sign_roi_y_m=float(gp("crosswalk_sign_roi_y_m")),
```

#### 3.A.2 `params/obstacle_roi_filter.yaml` — 값 추가
기존 sign\_roi 관련 블록 근방:
```yaml
sign_roi_x_m: 0.45
sign_roi_y_m: 1.4
# 신규: crosswalk 전용 sign ROI (더 넓게 잡아 pedestrian 분류 timing 확보)
crosswalk_sign_roi_x_m: 1.0
crosswalk_sign_roi_y_m: 1.4
```
**초기 튜닝 값 권장**: `x=1.0, y=1.4`. 실차 1바퀴 후 0.8 ~ 1.5 사이 조정.

#### 3.A.3 `roi_checks.py` — 함수 추가
[roi_checks.py:22](../src/perception_2/scripts/obstacle_roi_filter/roi_checks.py) 끝에 추가:
```python
def in_crosswalk_sign_rect(x: float, y: float, cfg) -> bool:
    return (0.0 <= x <= cfg.crosswalk_sign_roi_x_m) and (
        abs(y) <= 0.5 * cfg.crosswalk_sign_roi_y_m
    )
```

#### 3.A.4 `evaluator.py` — crosswalk 경로만 신규 함수 사용
import 수정 ([evaluator.py:10](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L10)):
```python
from .roi_checks import (
    in_base_link_roi,
    in_crosswalk_sign_rect,   # 추가
    in_lights_rect,
    in_park_sign_rect,
    in_sign_rect,
)
```

변수 추가 ([evaluator.py:152](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L152) 근방) — 기존 `sign_rect_hit = in_sign_rect(...)` 바로 아래:
```python
sign_rect_hit = in_sign_rect(x, y, cfg)
crosswalk_sign_rect_hit = in_crosswalk_sign_rect(x, y, cfg)   # 추가
park_sign_rect_hit = in_park_sign_rect(x, y, cfg)
```

**crosswalk 전용 두 사용처만 교체**:
- [evaluator.py:165](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L165) `needs_crosswalk_projection`:
  ```python
  needs_crosswalk_projection = (
      use_path_roi and class_id in crosswalk_ids and crosswalk_sign_rect_hit
  )
  ```
- [evaluator.py:222-223](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L222-L223):
  ```python
  if class_id in crosswalk_ids and crosswalk_sign_rect_hit:
      crosswalk_hit = True
      ...
  ```

**다른 class 는 건드리지 않음** — stop(L214), highway\_enter(L242), highway\_exit(L246), 일반 event fallback(L252), debug\_out in\_rect(L284) 은 **기존 `sign_rect_hit` 유지**.

#### 3.A.5 `projection.py` — crosswalk 수집에도 신규 함수 사용
import 수정 ([projection.py:8](../src/perception_2/scripts/obstacle_roi_filter/projection.py#L8)):
```python
from .roi_checks import in_crosswalk_sign_rect
```
라인 교체 ([projection.py:97](../src/perception_2/scripts/obstacle_roi_filter/projection.py#L97)):
```python
if not in_crosswalk_sign_rect(x, y, cfg):
    continue
```

이제 evaluator 의 `crosswalk_hit` 판정과 projection 의 crosswalk\_points 수집이 **같은 기준** 을 사용하게 됨 (원래 그랬어야 하는 형태로 일관성 회복).

#### 3.A.6 Patch A 부작용 / 확인 사항

- **crosswalk\_active 가 더 일찍 켜진다** → 기존 `crosswalk_target_speed=20` 서행 구간이 길어짐. 원하면 `crosswalk_max_hold_sec` / `crosswalk_release_margin_m` 를 같이 조정할지 판단 필요.
- 실차 실험으로 **"너무 일찍 서행 시작하지 않는지"** 확인.
- 기존 stop\_sign 감지 거리(45cm) 는 그대로 — stop 동작 회귀 없음.
- 다른 표지판 detection\_event 발행 타이밍도 그대로.

---

### Patch B — Event 분류 발행

#### 3.B.1 `obstacle_roi_filter.py` — `_publish_roi_events` 메소드 안

**위치**: [obstacle_roi_filter.py:2186-2197](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L2186-L2197)

**Before**:
```python
            self._event_last_pub_ns[(class_id, qx, qy)] = now_ns
            class_name = (
                CUSTOM_CLASS_NAMES[cand.class_id]
                if 0 <= cand.class_id < len(CUSTOM_CLASS_NAMES)
                else str(cand.class_id)
            )
            x_out = round(float(map_x), 3)
            y_out = round(float(map_y), 3)
            out = String()
            out.data = f"{class_name},{x_out:.3f},{y_out:.3f}"
            self.detection_event_pub.publish(out)
            published += 1
```

**After**:
```python
            self._event_last_pub_ns[(class_id, qx, qy)] = now_ns
            class_name = (
                CUSTOM_CLASS_NAMES[cand.class_id]
                if 0 <= cand.class_id < len(CUSTOM_CLASS_NAMES)
                else str(cand.class_id)
            )
            # Pedestrian 은 crosswalk 상태에 따라 세분화해 발행.
            # crosswalk_active 는 표지판 감지 + 5s hold / release_s 진행으로 유지되는
            # 상태이므로 "표지판을 최근에 확인한 구간" 에서의 보행자를 ON_CROSSWALK 로 분류.
            if cand.class_id == 11:
                if self.state.state.crosswalk_active:
                    class_name = "PEDESTRIAN_ON_CROSSWALK"
                else:
                    class_name = "PEDESTRIAN_ON_ROAD"
            x_out = round(float(map_x), 3)
            y_out = round(float(map_y), 3)
            out = String()
            out.data = f"{class_name},{x_out:.3f},{y_out:.3f}"
            self.detection_event_pub.publish(out)
            published += 1
```

### 3.2 주의할 참조 경로 — `self.state.state`

현재 코드에서 StateTracker 는 [obstacle_roi_filter.py:193](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L193) 에서:
```python
self.state = StateTracker()
```
로 저장되어 있고, StateTracker 내부에 다시 `self.state: FilterState` 가 있어 필드 접근 경로가 **`self.state.state.crosswalk_active`** 가 됩니다. 이름이 혼동스럽지만 **기존 구조 유지**. 새로 바꾸지 않음 (scope 벗어남).

검증: 같은 파일 안 [obstacle_roi_filter.py:2542 근방](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py) 에서도 `self.state.state.` 패턴이 사용됨 확인.

### 3.3 상수화 여부

`"PEDESTRIAN_ON_CROSSWALK"` / `"PEDESTRIAN_ON_ROAD"` 문자열을 모듈 상단 상수로 분리할지:

- **1차 구현은 하드코딩**. 사용처가 한 곳 뿐.
- downstream 에서 이 이름을 enum 매칭하면, 상수 이름 일치 원칙상 여기도 모듈 상단에 선언해두는 편이 장기적으로 낫다. 그러나 이 change 는 추후 정리로 미뤄도 무해.

권장: `_publish_roi_events` 바로 위 파일 상수 영역에 추가:
```python
# Publisher-side subclass names for PEDESTRIAN (class_id=11).
PEDESTRIAN_NAME_ON_CROSSWALK = "PEDESTRIAN_ON_CROSSWALK"
PEDESTRIAN_NAME_ON_ROAD = "PEDESTRIAN_ON_ROAD"
```
그리고 위 분기에서 상수 참조. **후속 단계 패치**로 분리하거나, 한 번에 포함해도 됨.

---

## 4. 변경하지 **않는** 것 (주의해서 유지)

| 항목 | 이유 |
|---|---|
| `CUSTOM_CLASS_NAMES[11] = "PEDESTRIAN"` | vehicle obstacle `class_name` 생성 등 **다른 용도**([obstacle_roi_filter.py:1278](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L1278))에서 사용 중. 바꾸면 locked\_obstacle\_state 의 class\_name 도 바뀌어 downstream 호환 깨짐. |
| `DetectionEventCandidate` | s/d 추가 불필요 (단순 규칙이라 s 필요 없음) |
| `evaluator.py` | 변경 없음. `event_candidates` 생성 로직 그대로 |
| `state_tracker.py` | 변경 없음. `crosswalk_active` 이미 존재, 그대로 참조 |
| dedupe 키 `(class_id, qx, qy)` | class\_id 는 11 그대로이므로 유지. class\_name 이 도중에 바뀌어도 격자 중복 억제 정상 동작 |
| `publish_detection_event_topic` / topic 이름 / QoS | 그대로 |

---

## 5. 분류 전이 타이밍 — 주의할 케이스

현재 dedupe 는 "같은 class\_id + 같은 격자 셀" 에 대해 `detection_event_cooldown_sec` 안 재발행 skip. 시나리오:

1. 보행자 A 가 격자 (q1, q2) 에 있고 `crosswalk_active=False` → `PEDESTRIAN_ON_ROAD` 발행.
2. 쿨다운 안에 crosswalk\_active 가 True 로 바뀜 → 보행자 A 는 **같은 격자** 에 있으므로 **재발행 skip**. 분류 업데이트가 downstream 에 즉시 전달되지 않음.
3. 쿨다운 만료 or 보행자가 다른 격자 이동 시 → 업데이트.

**영향 정도**: cooldown 기본값이 작으면(1~2초 미만) 실질 지연 미미. 대회 동작에는 거의 무영향. 필요 시 dedupe 키에 class\_name 을 포함하는 옵션이 있으나 **추가 발행 부담 증가** 트레이드오프가 있어 **1차 구현은 포함하지 않음**.

대응 옵션(후순위):
```python
near_key = (class_id, class_name, qx + dx, qy + dy)  # class_name 포함
```
— 이 방식은 "같은 격자에서 분류만 바뀐 경우" 를 별도 이벤트로 발행. 단점: 분류가 crosswalk\_active 경계에서 깜빡이면 이벤트 두 배.

---

## 6. 테스트 / 검증 플랜

### 6.1 단위/통합 sanity (실차 전)
- colcon build → launch `lab.launch.py`.
- `ros2 topic echo /obstacle_roi/event_xy` 띄워놓기.
- **Case 1**: 횡단보도 없는 직선 구간 + 보행자 모형 →
  모든 이벤트가 `PEDESTRIAN_ON_ROAD,...` 로만 나오는지.
- **Case 2**: 횡단보도 표지판 + 그 위 보행자 →
  차가 표지판에 접근하는 순간부터 `PEDESTRIAN_ON_CROSSWALK,...` 로 전환되는지.
- **Case 3**: 표지판 지나고 5초 / 1.0m 지난 뒤 보행자 등장 →
  `PEDESTRIAN_ON_ROAD,...` 로 돌아오는지.

### 6.2 회귀 확인 (다른 토픽 영향 없어야 함)
- `/longitudinal_cmd` 의 `reason` / `target_speed` 거동 기존과 동일한지.
- `/planning/locked_obstacle_state` 메시지 불변인지.
- `/obstacle_roi/event_xy` 의 **PEDESTRIAN 외 class (CROSSWALK, STOPSIGN, CAR, ...) 이름 불변** 인지.

### 6.3 로그 보조 (임시)
최초 검증 시 RCLCPP 레벨 디버그 로그 한 줄 추가해도 무해:
```python
if cand.class_id == 11:
    self.get_logger().debug(
        f"ped classify: active={self.state.state.crosswalk_active} -> {class_name}",
        throttle_duration_sec=0.5,
    )
```
안정되면 제거.

---

## 7. Rollback 전략

변경이 한 파일 한 블록이라 rollback 은 `git revert <commit>` 한 번으로 끝.
만약 downstream 호환 문제로 즉시 원복이 필요하면:
- **가장 빠른 임시 조치**: 분기 안에서 두 이름을 모두 `"PEDESTRIAN"` 으로 fallback 하게 해 downstream 에 **기존 이름만 발행**하도록 복귀. yaml 토글로 만들 수도 있음:
  ```python
  if cand.class_id == 11:
      if self.cfg.publish_pedestrian_crosswalk_subtype:
          class_name = "PEDESTRIAN_ON_CROSSWALK" if self.state.state.crosswalk_active else "PEDESTRIAN_ON_ROAD"
      # else: 그대로 "PEDESTRIAN"
  ```
  이 flag 를 config 에 넣으면 재컴파일 없이 원복 가능. **실차 테스트 안정화 전까지는 이 flag 권장**.

---

## 8. 커밋 시퀀스 권장

### Patch A (선행 — crosswalk sign ROI 분리)
- 파일 5개 변경 (위 3.A.1~3.A.5).
- 커밋 메시지 예:
  ```
  perception_2: split crosswalk sign ROI from generic sign ROI

  Crosswalk detection previously shared sign_roi_x_m=0.45 with stop/
  highway signs. Introduce crosswalk_sign_roi_x/y_m (default 1.0/1.4)
  and in_crosswalk_sign_rect(); use it only in evaluator crosswalk
  branches and projection.estimate_crosswalk_release_s to allow
  earlier crosswalk_active trigger without affecting other signs.
  ```
- **실차 검증 체크포인트**: crosswalk 접근 시 `crosswalk_active` 가 기존보다 일찍 켜지는지 `ros2 topic echo` 로 확인. 서행 구간이 너무 길게 느껴지면 `crosswalk_max_hold_sec` 혹은 `crosswalk_sign_roi_x_m` 조정.

### Patch B (메인 — event\_xy 분류)
- `obstacle_roi_filter.py` 에 분류 분기 추가 (위 3.B.1).
- 선택: config.py / yaml 에 `publish_pedestrian_crosswalk_subtype: bool = true` flag 도입해 런타임 토글 가능하게 함.
- 커밋 메시지 예:
  ```
  perception_2: classify pedestrian on /obstacle_roi/event_xy

  Split PEDESTRIAN events into PEDESTRIAN_ON_CROSSWALK and
  PEDESTRIAN_ON_ROAD based on state.crosswalk_active at publish time.
  Other classes untouched. No message format change (CSV width same).
  ```

### Patch C (선택, 후속 정리)
- 두 문자열을 모듈 상단 상수로 분리.
- 상수 이름 사용처 일관성 정리.
- downstream 매칭 로직이 업데이트되어 안정화된 뒤 toggle flag 제거.

### 순서 권장
**downstream 파싱 업데이트 → Patch A → 실차 튜닝 → Patch B → 실차 검증 → Patch C.**
Patch A 와 B 를 한 번에 섞지 말고 **각각 독립 커밋**으로 해서 회귀 시 원인 분리가 쉽도록.

---

## 9. downstream 측 대응 (사용자 쪽 코드)

현재 downstream 에서 `/obstacle_roi/event_xy` 를 어떻게 파싱 중인지 확인 필수:

### 만약 정확 매치를 쓰고 있다면
```python
if name == "PEDESTRIAN":
    ...
```
→ 다음과 같이 업데이트:
```python
if name == "PEDESTRIAN" or name == "PEDESTRIAN_ON_ROAD":
    # 기존 도로 보행자 로직
    ...
elif name == "PEDESTRIAN_ON_CROSSWALK":
    # 신규 횡단보도 보행자 로직
    ...
```
(과도기에는 `"PEDESTRIAN"` 케이스도 남겨두면 perception 쪽 rollback 시 호환)

### 만약 prefix 매치라면
```python
if name.startswith("PEDESTRIAN"):
    ...
```
→ 기존 로직 유지하면서 세분화 분기만 추가:
```python
if name.startswith("PEDESTRIAN"):
    on_crosswalk = name.endswith("ON_CROSSWALK")
    ...
```

### 순서 권장
1. **downstream 먼저** prefix 매칭 혹은 두 이름 동시 허용으로 만들기.
2. **perception 변경** 적용.
3. 안정화 후 downstream 에 정식 분기.

이 순서면 perception 과 downstream 커밋이 섞여도 **어느 시점에 stop/lane 거동이 깨지지 않음**.

---

## 10. 체크리스트

### Perception 쪽
- [ ] `obstacle_roi_filter.py` _publish_roi_events 분기 추가
- [ ] (선택) `publish_pedestrian_crosswalk_subtype` config flag 추가 + default true
- [ ] colcon build 통과
- [ ] `lab.launch.py` 구동 후 `ros2 topic echo /obstacle_roi/event_xy` 로 두 이름 관찰

### Downstream 쪽 (사용자 코드)
- [ ] 현재 파싱 방식(정확 매치 vs prefix) 확인
- [ ] 호환 매칭으로 업데이트 (perception 변경 전/동시 배포)
- [ ] 신규 `PEDESTRIAN_ON_CROSSWALK` 분기 처리 로직 추가

### 실차 검증
- [ ] 일반 도로 — ON\_ROAD 만 발행
- [ ] 횡단보도 접근 — 표지판 감지 시점 ON\_CROSSWALK 로 전환
- [ ] 횡단보도 통과 후 5초 이내 or 1m 주행 후 — ON\_ROAD 복귀
- [ ] pedestrian 외 class 이름 기존과 동일
- [ ] longitudinal/lateral cmd 거동 회귀 없음

---

## 11. 파라미터 튜닝 포인트 (선택적, 분류 품질 개선 시)

이 변경은 yaml 값 변경을 **강제하지 않습니다**. 단, 분류 품질이 아쉬우면:

| 현재 값 | 조정 시 효과 |
|---|---|
| `crosswalk_confirm_frames: 1` → 2 또는 3 | 표지판 FP 1~2프레임에 5초 ON\_CROSSWALK 오분류 감소 |
| `sign_roi_x_m: 0.45` → 0.8 | 더 먼 거리의 표지판도 감지 → 먼 거리 보행자도 ON\_CROSSWALK 로 포함 가능. 단 hold 시간 연장 필요할 수 있음 |
| `crosswalk_max_hold_sec: 5.0` → 7.0 | 표지판 놓친 뒤 ON\_CROSSWALK 유지 길어짐 |

위 3개는 **분류 로직과 독립**된 기존 파라미터이므로 이번 patch 와 분리해서 튜닝 가능.

---

## 12. 참고 — 관련 문서

- 분류 방식 선택 배경: [CROSSWALK_PEDESTRIAN_CLASSIFICATION_ANALYSIS.md](CROSSWALK_PEDESTRIAN_CLASSIFICATION_ANALYSIS.md)
- crosswalk\_active hold/release 동작 상세: [CROSSWALK_HOLD_AND_PEDESTRIAN_ROI_ANALYSIS.md](CROSSWALK_HOLD_AND_PEDESTRIAN_ROI_ANALYSIS.md)
- pedestrian ROI 파라미터 전체: [PEDESTRIAN_VS_CAR_BLOCKING_PARAMETERS.md](PEDESTRIAN_VS_CAR_BLOCKING_PARAMETERS.md)
- 이번 변경의 설계 기반: [PEDESTRIAN_CROSSWALK_CLASSIFICATION_AT_EVENT_XY.md](PEDESTRIAN_CROSSWALK_CLASSIFICATION_AT_EVENT_XY.md)
