# Path-Based Sign Detection — 상세 계획

## 0. 목표 한 줄

> 모든 교통 표지판의 **감지 거리**와 stop sign 의 **감속/정지 행동 거리**를 base_link XY가 아닌 **path 진행거리 s (Frenet)** 로 측정하도록 전환. 곡선/직선 구간 차이에 의한 동작 거리 불일치 제거.

추가 목표:
- 표지판을 "봤다" 고 판단하는 detection gate 와, stop sign 때문에 실제 감속/정지를 시작하는 action gate 를 분리한다.
- `sign_roi_x_m` 하나를 키우면 stop 감속 거리뿐 아니라 다른 sign 감지 거리까지 같이 커지는 문제를 제거한다. 이 문제는 path mode 뿐 아니라 **XY mode (use_path_sign_roi=False, 즉 기존 total_system.launch.py) 에서도 동일** 하게 존재하므로 양쪽 모두 분리한다.
- 기존 `total_system.launch.py` 는 기본값/기존 yaml 기준으로 동작 호환을 유지한다. XY mode 거리 튜닝은 새 파라미터를 yaml 에 명시했을 때만 바뀐다.

런치 변경 제약:
- `launch/total_system.launch.py` 는 **수정하지 않음** (현재 XY 동작 유지).
- 새 런치파일 `launch/total_system_path_sign.launch.py` 를 신규 생성, 여기서만 path-sign 모드를 활성화.

---

## 1. 현재 동작 정리 (코드 근거)

`perception_2/scripts/obstacle_roi_filter/evaluator.py` 의 `evaluate_detections()` 가 표지판/장애물 모든 분류를 처리한다. 클래스별 현재 게이팅 방식:

| 클래스 ID | 의미 | 현재 게이팅 | 거리 측정 | 비고 |
|-----------|------|-------------|----------|------|
| 12 | lane_change | **path s/d** (`_lane_roi_hit`) | path s | 이미 path 기반 |
| 11 | path_stop (보행자) | **path s/d** (`_lane_roi_hit`) | path s | 이미 path 기반 |
| 5  | crosswalk 표지 | XY (`in_crosswalk_sign_rect`) + 게이팅 후 path 투영 | hybrid | release_s 는 path, 게이팅은 XY |
| 2  | stop | **XY** (`in_sign_rect`) | base_link x | **변경 대상** |
| 9  | lights | **XY** (`in_lights_rect`) | base_link x | **변경 대상** |
| 4  | park | **XY** (`in_park_sign_rect`) | base_link x | **변경 대상** |
| 1  | highway enter | **XY** (`in_sign_rect`) | base_link x | **변경 대상** |
| 7  | highway exit | **XY** (`in_sign_rect`) | base_link x | **변경 대상** |
| car | 차량 | **path s/d** (`project_vehicle_to_path`) | path s | 이미 path 기반 |

핵심 함수:
- `evaluator.py:171-174` — XY rect 체크 4종 (sign / lights / crosswalk_sign / park_sign).
- `evaluator.py:221-258` — stop/lights/crosswalk/park/highway 분기. 모두 `*_rect_hit` (XY) 기준.
- `evaluator.py:224-225` — `stop_sign_min_x` (base_link x) 기록 → state_tracker 의 slowdown/stop 분기 입력.
- `state_tracker.py:370-382` — `cfg.stop_sign_slowdown_stop_x_m` 와 `stop_sign_min_x` 비교 → STOP latch 진입.
- `roi_checks.py:6-23` — `sign_roi_x_m / lights_roi_x_m / park_sign_roi_x_m / crosswalk_sign_roi_x_m / sign_roi_y_m` 사용.

이미 갖춰진 path 도구:
- `projection.py:83-113` `project_detection_to_path(...)` → 임의 detection (x,y) 를 (s, d, seg) 로 변환.
- `projection.py:17-80` `project_vehicle_to_path(...)` → ego 의 s_car 산출. evaluator 가 매 프레임 호출.
- `path_utils.py:233-368` `project_point_to_sd(...)` → 핵심 nearest-segment 투영 (heading guard 포함).

즉 **표지판도 동일 helper를 그대로 재사용** 할 수 있다. 신규 helper는 거의 필요 없음.

---

## 2. 문제 원인 (왜 곡선 구간에서 인식/행동 거리가 흔들리나)

곡선 구간에서 표지판이 lane 의 안쪽/바깥쪽 어디에 있느냐에 따라 같은 호 거리(s) 라도 base_link 의 x 좌표가 크게 달라진다.

예: 곡률 반경 R=1.5m, 표지판이 lane 가장자리 ±0.30m 에 위치.
- 안쪽 곡선: 동일한 호 거리 1.0m 인 표지판이 base_link x ≈ **0.85m** 로 가까이 보임 → slowdown/stop 트리거 과조기 발화.
- 바깥쪽 곡선: 동일한 호 거리 1.0m 인 표지판이 base_link x ≈ **1.10m** 로 멀게 보임 → ROI 가까스로 진입 또는 누락.

직선 구간에서는 s ≈ x 라 영향이 없지만, 곡선 + lane 변경 직후처럼 차량 heading 이 path 와 다른 순간에는 **같은 표지판도 x 거리가 흔들려서** trigger latch 거리가 매번 다르게 잡힌다. 이게 사용자가 체감한 "회전/직진에서 동작 거리가 계속 달라지는" 증상의 정량적 원인이다.

해결책: 거리 측정을 base_link x → path s 로 통일하면 곡률에 무관하게 일정한 호 거리에서 trigger 가 발화한다.

추가로 현재 구조에서는 stop sign 감속 시작 거리와 generic sign 감지 거리가 사실상 같은 축에 묶여 있다. `sign_roi_x_m` 을 늘려 stop sign 을 더 일찍 감속시키면, highway/unknown sign/event 후보도 더 먼 거리에서 같이 들어온다. path 기반 전환 시에는 이 결합을 그대로 옮기지 않고, class별 sign detection 거리와 stop action 거리를 별도 파라미터로 분리한다.

---

## 2.5 XY mode 자체의 ROI 공유 문제 (use_path_sign_roi=False 에서도 해결 필요)

위 path 분리는 XY mode 에도 그대로 적용한다. 즉 path 기반 전환과는 **독립적으로** `sign_roi_x_m` 공유 문제를 풀어야 한다.

현재 XY mode 의 게이트는 4 종:

| helper | 사용 class | x 파라미터 | y 파라미터 |
|--------|------------|------------|------------|
| `in_sign_rect`           | stop(2), highway_enter(1), highway_exit(7), generic event sign | `sign_roi_x_m` | `sign_roi_y_m` |
| `in_lights_rect`         | lights(9)         | `lights_roi_x_m`        | `sign_roi_y_m` |
| `in_park_sign_rect`      | park(4)           | `park_sign_roi_x_m`     | `park_sign_roi_y_m` |
| `in_crosswalk_sign_rect` | crosswalk sign(5) | `crosswalk_sign_roi_x_m`| `crosswalk_sign_roi_y_m` |

문제 지점은 첫 줄이다. 한 변수 `sign_roi_x_m=1.5` 가 아래 역할을 동시에 떠맡고 있다.
- stop sign 을 detection 후보로 인정하는 거리.
- stop sign 때문에 slowdown 을 시작하는 거리.
- highway enter / highway exit / generic event sign 의 trigger range (one-shot event 라 1.5m 까지 멀리서 발화될 필요 없음).

결과: stop 감속을 부드럽게 하려고 `sign_roi_x_m` 을 키우면 highway/generic 도 같이 멀리서 trigger 되고, 반대로 highway 의 과조기 trigger 를 줄이려고 `sign_roi_x_m` 을 줄이면 stop slowdown 감속 마진이 사라진다. 두 요구가 서로 충돌하지만 같은 변수로 묶여 있어 동시 만족이 불가능.

→ 해결: XY mode 에서도 stop detection / stop slowdown-start / stop latch / highway_enter / highway_exit / generic 의 x 한계치를 분리한다. 기존 `sign_roi_x_m` 과 `stop_sign_slowdown_stop_x_m` 은 backward compatibility 용으로 유지하되, 새 구현에서는 명시적 파라미터를 우선 사용한다.

---

## 3. 변경 범위 (Surgical)

CLAUDE.md "Surgical Changes" 원칙에 따라 **최소 surface area** 로 한정. 새 helper 추가 대신 기존 `project_detection_to_path` 재사용.

### 3.1 신규 파라미터 (config.py + obstacle_roi_filter.yaml)

**Feature flag**:
- `use_path_sign_roi: bool = False` — 기본 false. true 시 sign 계열 게이팅만 path 기반으로 전환.

**Class별 sign detection gate (s)**:

이 파라미터들은 "해당 class의 표지판 후보를 봤다" 고 인정하는 최대 거리다. stop sign 감속/정지 행동 거리가 아니다.

| 파라미터 | 대상 class | 1차 기본값 | 기존 XY 등가 |
|----------|------------|------------|--------------|
| `stop_sign_detection_s_max_m` | stop (2) | `1.2` | `sign_roi_x_m` |
| `traffic_light_detection_s_max_m` | lights (9) | `0.6` | `lights_roi_x_m` |
| `parking_sign_detection_s_max_m` | park (4) | `0.95` | `park_sign_roi_x_m` |
| `crosswalk_sign_detection_s_max_m` | crosswalk sign (5) | `0.7` | `crosswalk_sign_roi_x_m` |
| `highway_enter_sign_detection_s_max_m` | highway enter (1) | `1.2` | `sign_roi_x_m` |
| `highway_exit_sign_detection_s_max_m` | highway exit (7) | `1.2` | `sign_roi_x_m` |
| `generic_sign_detection_s_max_m` | configured behavior set 밖의 event sign | `1.2` | `sign_roi_x_m` |

**Class 공통 lateral gate (d)**:
- `sign_detection_d_half_m: float = 0.8` — 1차는 공통 half width 로 시작. 현재 `sign_roi_y_m/2 = 0.8` 과 동일.
- park/crosswalk 처럼 d 폭까지 따로 튜닝할 필요가 생기면 `parking_sign_detection_d_half_m`, `crosswalk_sign_detection_d_half_m` 를 2차로 추가한다. 1차 구현에서는 파라미터 수를 과하게 늘리지 않는다.

**Stop sign action gate (s)**:

이 파라미터들은 stop sign detection 과 별도다. stop sign 후보가 detection gate 안에 들어와도, 아래 action 거리 안에 들어오기 전에는 감속/정지 제어에 쓰지 않는다.

| 파라미터 | 의미 | 1차 기본값 | 제약 |
|----------|------|------------|------|
| `stop_sign_slowdown_start_s_m` | 이 거리 이내부터 선형 감속 시작 | `0.85` | `<= stop_sign_detection_s_max_m` |
| `stop_sign_stop_s_m` | 이 거리 이내부터 STOP latch 후보 | `0.55` | `<= stop_sign_slowdown_start_s_m` |

즉 stop sign 처리 흐름은 아래처럼 분리된다.

```text
ds = sign_s - ego_s

0.00 ~ stop_sign_stop_s_m              : STOP latch 후보
stop_sign_stop_s_m ~ slowdown_start_s  : slowdown active
slowdown_start_s ~ detection_s_max     : sign detected only, no speed action
detection_s_max 초과                   : ignore
```

**s 시작 하한** (뒤쪽 표지판 제외):
- 기존 `s_min = 0.15` 재사용. 표지판도 ego 보다 앞에 있어야 trigger.

**XY mode 의 class별 ROI 분리 (위 2.5 절 해결)**:

XY mode 에서도 `in_sign_rect` 를 공유하던 class 들을 분리한다. y 한계치는 1차에서 공통 (`sign_roi_y_m`) 유지.

| 파라미터 | 대상 class | 1차 기본값 | 비고 |
|----------|------------|------------|------|
| `stop_sign_roi_x_m`         | stop (2) detection | 기존 yaml 의 `sign_roi_x_m` 와 동일 값으로 명시 | stop sign 을 "봤다" 고 인정하는 거리. action 거리 아님. |
| `highway_enter_roi_x_m`     | highway enter (1) | `1.5` (호환) → 추후 0.8 로 튜닝 권장 | 1차는 기존 동작 유지. one-shot event 라 후속 튜닝 여지. |
| `highway_exit_roi_x_m`      | highway exit (7)  | `1.5` (호환) → 추후 0.8 로 튜닝 권장 | 동일. |
| `generic_sign_roi_x_m`      | configured set 밖의 event sign | `1.5` (호환) | event publish 전용. |

**XY mode 의 stop action gate**:

| 파라미터 | 의미 | 1차 기본값 | 제약 |
|----------|------|------------|------|
| `stop_sign_slowdown_start_x_m` | XY mode 에서 이 x 이내부터 선형 감속 시작 | 기존 yaml 의 `sign_roi_x_m` 와 동일 값으로 명시 | `<= stop_sign_roi_x_m` |
| `stop_sign_stop_x_m` | XY mode 에서 이 x 이내부터 STOP latch 후보 | 기존 `stop_sign_slowdown_stop_x_m` 와 동일 값으로 명시 | `<= stop_sign_slowdown_start_x_m` |

기존 `stop_sign_slowdown_stop_x_m` 는 이름이 애매하므로 새 코드에서는 `stop_sign_stop_x_m` 를 우선 사용한다. 1차 구현에서는 기존 yaml 과 호환되도록 두 값을 같은 값으로 명시하고, 다음 사이클에서 기존 이름 deprecation 을 검토한다.

호환성 원칙:
- `obstacle_roi_filter.yaml` 과 `obstacle_roi_filter_sim.yaml` 에 새 XY 파라미터를 **명시적으로 추가**한다. 현재 `declare_params()` 구조는 dataclass default 를 먼저 등록하므로, yaml 누락 여부를 단순히 알기 어렵다. "누락 시 sign_roi_x_m 복사" 같은 암묵 fallback 은 1차 구현에서 사용하지 않는다.
- production yaml 은 기존 `sign_roi_x_m=1.5`, `stop_sign_slowdown_stop_x_m=0.7` 기준으로 `stop_sign_roi_x_m=1.5`, `stop_sign_slowdown_start_x_m=1.5`, `stop_sign_stop_x_m=0.7` 을 명시한다.
- sim yaml 은 기존 `sign_roi_x_m=1.2`, `stop_sign_slowdown_stop_x_m=0.5` 기준으로 `stop_sign_roi_x_m=1.2`, `stop_sign_slowdown_start_x_m=1.2`, `stop_sign_stop_x_m=0.5` 을 명시한다.
- highway/generic 을 더 짧게 보고 싶으면 이후 yaml 에 해당 class 값만 줄인다. stop slowdown 마진과 독립적으로 조정된다.
- `lights_roi_x_m / park_sign_roi_x_m / crosswalk_sign_roi_x_m` 는 이미 분리되어 있으므로 손대지 않는다.

**list 기반 파라미터는 1차에서 채택하지 않음**:
- 대안: `path_sign_detection_specs: [class_id, s_max, d_half, ...]` 형태의 flat list.
- 제외 이유: ROS 2 파라미터에서 dict/list-of-dict 사용이 번거롭고, class별 의미가 고정된 현재 범위에서는 명시적 파라미터가 검증/튜닝/launch override 모두 더 안전하다.
- sign class 가 계속 늘어나면 2차에서 flat list 로 일반화한다.

> **주의**: 위 등가 수치들은 1차 추정치다. 곡선 구간에서 x ≠ s 이므로 직선 구간 기준 동작을 보존하려면 직선 trial 데이터로 한 번 튜닝이 필요하다. 6절 검증 단계에서 다룬다.

### 3.2 코드 변경 — 파일별

**A. `config.py`** (725 라인)
- 위 신규 파라미터들을 `ObstacleRoiFilterConfig` dataclass 필드로 추가 (path 계열 + XY class별 분리 계열 모두).
- `load_config()` 에서:
  - path 계열 파라미터는 명시적으로 읽어 dataclass 생성자에 전달.
  - XY class별 파라미터 (`stop_sign_roi_x_m / highway_enter_roi_x_m / highway_exit_roi_x_m / generic_sign_roi_x_m`) 와 XY stop action 파라미터 (`stop_sign_slowdown_start_x_m / stop_sign_stop_x_m`) 도 명시적으로 읽어 dataclass 생성자에 전달.
  - yaml 누락 여부 기반 fallback 은 구현하지 않는다. 대신 production/sim yaml 에 새 값을 명시해 기존 동작을 보존한다.
- `validate_config()` 에 아래 제약 추가:
  - 모든 `*_detection_s_max_m >= 0`
  - 모든 `*_roi_x_m >= 0`
  - `sign_detection_d_half_m >= 0`
  - `0 <= stop_sign_stop_s_m <= stop_sign_slowdown_start_s_m <= stop_sign_detection_s_max_m`
  - `0 <= stop_sign_stop_x_m <= stop_sign_slowdown_start_x_m <= stop_sign_roi_x_m`

**B. `roi_checks.py`** (현재 23 라인)
- 신규 helper 추가 (호 거리 + 측면 d 게이팅 단일 헬퍼):
  ```python
  def in_sign_path_range(s_p, d_p, s_car, s_min, s_max, d_half):
      if s_p is None or d_p is None or s_car is None:
          return False, None
      ds = s_p - s_car
      return (s_min <= ds <= s_max) and (abs(d_p) <= d_half), ds
  ```
- XY mode 의 class별 ROI 분리를 위해 x 한계치를 인자로 받는 helper 1개 추가:
  ```python
  def in_sign_rect_xmax(x, y, x_max, y_half_max):
      return (0.0 <= x <= x_max) and (abs(y) <= y_half_max)
  ```
- 기존 `in_sign_rect / in_lights_rect / in_park_sign_rect / in_crosswalk_sign_rect` 는 **그대로 유지** (다른 호출자 / 다른 모듈 호환). evaluator.py 내부에서만 `in_sign_rect_xmax` 로 마이그레이션.

**C. `evaluator.py`** (332 라인) — 핵심 변경 지점
- 현재 `path_available` 은 `cfg.use_path_roi` 에 묶여 있다. path-sign flag 만 켜도 sign projection 이 가능해야 하므로 내부 개념을 분리한다.
  ```python
  path_projection_available = (
      (cfg.use_path_roi or cfg.use_path_sign_roi)
      and bool(path_cache)
      and pf_pose is not None
  )
  lane_path_mode = cfg.use_path_roi and path_projection_available
  path_sign_mode = cfg.use_path_sign_roi and path_projection_available
  ```
  ego projection 실패 시 두 mode 모두 false 로 fallback 한다.
- `evaluate_detections` 루프 (라인 161-272) 내부에서, `path_sign_mode` 이면 각 sign 분기를 path 게이팅으로 교체.
- 추가되는 sign 투영은 반드시 `if path_sign_mode:` 가드 **안쪽에서만** 호출. flag=False 일 때 sign 투영 비용/캐시 영향이 0 이어야 함.
- 분기별 거리 비교를 `ds = s_p - s_car` 로 통일.
- `stop_sign_min_x` (라인 224-225) 와 별도로 `stop_sign_min_ds` 를 기록 → `EvaluationResult` 에 필드 추가.
  - `stop_sign_min_ds` 는 absolute `s_p` 가 아니라 ego 기준 앞쪽 거리다.
  - state_tracker 는 이 값을 stop action gate 와 비교한다.
- `path_projection_available=False` 이거나 ego projection 실패한 프레임은 XY 경로로 **자동 fallback** (기존 로직 그대로 호출).
- class별 detection s_max 를 사용한다. 공용 `sign_s_max_m` 은 만들지 않는다.
- 패턴 (path mode):
  ```python
  if path_sign_mode:
      proj = project_detection_to_path(...)
      if proj is not None:
          s_p, d_p, _ = proj
          hit, ds = in_sign_path_range(
              s_p, d_p, s_car, cfg.s_min,
              cfg.stop_sign_detection_s_max_m,
              cfg.sign_detection_d_half_m,
          )
          if class_id in stop_ids and hit:
              stop_sign_hit = True          # detection only
              stop_sign_min_ds = min(...)
              event_hit = True
  else:
      if class_id in stop_ids and stop_sign_rect_hit:
          stop_sign_hit = True
          stop_sign_min_x = min(...)
  ```
- lights / park / crosswalk / highway enter / highway exit / generic event 도 각각 자기 detection s_max 를 사용한다.
- **XY 분기 (else 쪽) 도 class별 ROI 사용** — 더 이상 단일 `sign_rect_hit` 한 변수를 공유하지 않는다. 라인 171-174 의 rect 계산을 class별 변수로 확장:
  ```python
  y_half = 0.5 * cfg.sign_roi_y_m
  stop_sign_rect_hit          = in_sign_rect_xmax(x, y, cfg.stop_sign_roi_x_m,         y_half)
  highway_enter_rect_hit      = in_sign_rect_xmax(x, y, cfg.highway_enter_roi_x_m,     y_half)
  highway_exit_rect_hit       = in_sign_rect_xmax(x, y, cfg.highway_exit_roi_x_m,      y_half)
  generic_sign_rect_hit       = in_sign_rect_xmax(x, y, cfg.generic_sign_roi_x_m,      y_half)
  lights_rect_hit             = in_lights_rect(x, y, cfg)
  park_sign_rect_hit          = in_park_sign_rect(x, y, cfg)
  crosswalk_sign_rect_hit     = in_crosswalk_sign_rect(x, y, cfg)
  ```
- 라인 221-258 의 XY 분기에서:
  - stop → `stop_sign_rect_hit`
  - highway_enter → `highway_enter_rect_hit`
  - highway_exit → `highway_exit_rect_hit`
  - generic event publish (라인 262) → `generic_sign_rect_hit`
- stop sign 의 XY detection hit 는 `stop_sign_roi_x_m` 까지 인정하지만, slowdown/STOP 여부는 state_tracker 의 `stop_sign_slowdown_start_x_m / stop_sign_stop_x_m` 가 결정한다.
- production/sim yaml 에 새 XY 값을 기존 값과 동일하게 명시하므로, 값 튜닝 전에는 동작 동일.
- 기존 path 기반 분기 (car / lane_change / path_stop) 는 이 if/else 바깥이라 **영향 없음**.

**D. `state_tracker.py`** (738 라인)
- `cfg.use_path_sign_roi` 면 STOP 분기 (라인 370-382 부근) 에서 `stop_sign_min_ds` 를 action gate 와 비교한다.
- path mode 에서는 detection gate 와 action gate 를 분리한다:
  ```python
  stop_ds = hits.stop_sign_min_ds
  stop_in_full_range = (
      hits.stop_sign_hit
      and stop_ds is not None
      and stop_ds <= cfg.stop_sign_stop_s_m
  )
  stop_in_slowdown_range = (
      hits.stop_sign_hit
      and stop_ds is not None
      and cfg.stop_sign_stop_s_m < stop_ds <= cfg.stop_sign_slowdown_start_s_m
  )
  ```
- `build_longitudinal_decision()` 의 slowdown ratio 도 mode 별 action gate 기준으로 계산한다.
  - XY: `(stop_sign_slowdown_x - stop_sign_stop_x_m) / (stop_sign_slowdown_start_x_m - stop_sign_stop_x_m)`
  - path: `(stop_sign_slowdown_ds - stop_sign_stop_s_m) / (stop_sign_slowdown_start_s_m - stop_sign_stop_s_m)`
- 이를 위해 `FilterState` 에 `stop_sign_slowdown_ds: float = 0.0` 추가. 기존 `stop_sign_slowdown_x` 는 XY fallback 용으로 유지.
- XY mode 에서도 detection/action gate 를 분리한다:
  ```python
  stop_x = hits.stop_sign_min_x
  stop_in_full_range = (
      hits.stop_sign_hit
      and stop_x is not None
      and stop_x <= cfg.stop_sign_stop_x_m
  )
  stop_in_slowdown_range = (
      hits.stop_sign_hit
      and stop_x is not None
      and cfg.stop_sign_stop_x_m < stop_x <= cfg.stop_sign_slowdown_start_x_m
  )
  ```
- XY mode slowdown ratio 도 `sign_roi_x_m` 대신 `stop_sign_slowdown_start_x_m` 기준으로 계산한다.
  - 기존 호환값: `stop_sign_slowdown_start_x_m == stop_sign_roi_x_m == sign_roi_x_m`
  - 튜닝 후: stop detection 거리와 slowdown 시작 거리가 독립적으로 움직인다.
- hold / cooldown / confirm frame 로직은 변경하지 않는다.

**E. `obstacle_roi_filter.yaml`** (params)
- 신규 파라미터 추가 (`use_path_sign_roi: false` 기본 + path 계열 + XY class별).
- XY class별 (`stop_sign_roi_x_m / highway_enter_roi_x_m / highway_exit_roi_x_m / generic_sign_roi_x_m`) 과 XY stop action (`stop_sign_slowdown_start_x_m / stop_sign_stop_x_m`) 은 production/sim yaml 에 **명시적으로 추가**한다. 각 yaml 의 기존 `sign_roi_x_m`, `stop_sign_slowdown_stop_x_m` 값과 동일하게 맞춰 기존 동작을 보존한다.
- 향후 highway/generic 을 더 짧은 거리로 튜닝하려면 yaml 에 해당 키만 따로 적는다 (예: `highway_enter_roi_x_m: 0.8`). 이 변경은 total_system.launch.py 도 그대로 받아간다 (= XY mode 동작도 개선).

**F. `obstacle_roi_filter.py` (main node)**
- 신규 cfg 키는 `config.py` 에서 로딩되므로 node wiring 변경은 원칙적으로 없음.
- `blocking_reference_path_topic` 비어 있을 때 warning 조건은 `cfg.use_path_roi or cfg.use_path_sign_roi` 기준으로 본다.
- 단, debug JSON 에 path mode sign 판정 확인용으로 `sign_ds`, `path_sign_hit`, `stop_action_range` 정도를 추가할 수 있다. 이 debug topic 은 내부 진단용이며 downstream schema 로 보지 않는다.

### 3.3 변경 NOT 예정

- 토픽 schema / 발행 메시지 payload — 동일 유지.
- `vehicle_logic.py`, `path_utils.py`, `projection.py` — 수정 없음.
- 기존 `launch/total_system.launch.py` — 수정 없음.
- 다운스트림 consumer (`/obstacle_roi/event_xy`, `/parking/sign`, `/perception/state`) — payload 동일 → 변경 불필요.

### 3.4 성능 / 지연 방지 전략

path-sign mode 는 sign 후보마다 `project_detection_to_path()` 호출이 늘어난다. Python loop projection 이므로 아래 guard 를 구현 기준으로 둔다.

- `path_sign_mode=False` 인 프레임에서는 sign projection 을 절대 호출하지 않는다.
- sign 관련 class 만 projection 한다.
  - stop / lights / park / crosswalk / highway enter / highway exit / generic event 후보.
  - lane_change / path_stop 은 기존 lane ROI projection 흐름 유지.
- detection 하나당 projection 은 최대 1회만 수행한다. 한 번 얻은 `(s_p, d_p, ds)` 를 class별 gate 판정에 재사용한다.
- projection 전 cheap prefilter 를 둔다.
  - 예: `x < -0.2` 이거나 `hypot(x, y) > max_detection_s + sign_detection_d_half_m + 0.5` 인 detection 은 path-sign projection skip.
  - prefilter 는 최종 판정이 아니라 broad-phase 이므로 false negative 가 생기지 않도록 넉넉하게 잡는다.
- `evaluate_detections()` latency 를 계측한다.
  - path-sign on/off 각각에서 평균/최대 처리 시간을 비교.
  - 20Hz 기준 callback budget 은 50ms 이므로, `evaluate_detections()` 가 10ms 이상 지속되면 throttled warn/debug 로 확인 가능하게 한다.
- debug logging 은 detection 별 info 로그를 금지한다. 필요 시 throttled summary 만 사용한다.

---

## 4. 신규 런치파일

### 4.1 파일 위치 / 이름

`launch/total_system_path_sign.launch.py`

### 4.2 구현 전략

**채택: IncludeLaunchDescription + path-sign 전용 roi_filter_params_file**

`total_system.launch.py` 는 이미 `roi_filter_params_file` launch argument 를 제공한다. 따라서 전체 launch 파일을 복제하지 않고, 새 launch 파일은 기존 total_system 을 include 하면서 obstacle_roi_filter parameter file 만 path-sign 전용 yaml 로 넘긴다.

장점:
- `total_system.launch.py` 무수정.
- 전체 launch 복제로 인한 drift 위험 제거.
- 기존 노드 순서 / delay / EKF / parking include 를 그대로 재사용.
- path-sign 파라미터만 `src/perception_2/params/obstacle_roi_filter_path_sign.yaml` 에 격리하고, 설치 후에는 `perception_2` package share 의 `params` 경로에서 참조한다.

### 4.3 런치파일 구조

```
launch/total_system_path_sign.launch.py
├── IncludeLaunchDescription(total_system.launch.py)
├── launch_arguments:
│   └── roi_filter_params_file:=<perception_2_share>/params/obstacle_roi_filter_path_sign.yaml
└── 그 외 인자(engine_path/use_rviz/planning_mode 등)는 total_system 과 동일하게 forward
```

CLI 사용성을 기존 total_system 과 맞추려면 새 launch 에서 기존 total_system 의 user-facing `DeclareLaunchArgument` 를 얇게 재선언하고, 같은 이름의 `LaunchConfiguration` 을 include launch_arguments 로 넘긴다. 노드 정의는 복제하지 않는다. 검증은 `ros2 launch seame_ros total_system_path_sign.launch.py --show-args` 로 기존 주요 인자 노출 여부를 확인한다.

신규 yaml:

```
src/perception_2/params/obstacle_roi_filter_path_sign.yaml
├── 기존 obstacle_roi_filter.yaml 내용 기반
├── use_path_sign_roi: true
├── class별 *_detection_s_max_m 값
├── stop_sign_slowdown_start_s_m / stop_sign_stop_s_m 값
└── XY class별/action gate 값도 기존 yaml 과 동일하게 명시
```

설치 주의:
- `obstacle_roi_filter_path_sign.yaml` 이 `perception_2` install/share `params` 에 포함되도록 package install 규칙을 확인/수정한다.
- launch 에서 source tree 절대경로를 직접 쓰지 않는다.

1차 path-sign override 값:

```yaml
use_path_sign_roi: true

stop_sign_detection_s_max_m: 1.2
stop_sign_slowdown_start_s_m: 0.85
stop_sign_stop_s_m: 0.55

traffic_light_detection_s_max_m: 0.6
parking_sign_detection_s_max_m: 0.95
crosswalk_sign_detection_s_max_m: 0.7
highway_enter_sign_detection_s_max_m: 1.2
highway_exit_sign_detection_s_max_m: 1.2
generic_sign_detection_s_max_m: 1.2
sign_detection_d_half_m: 0.8

# XY mode compatibility values are also present in this yaml.
# They should match the base obstacle_roi_filter.yaml unless intentionally tuned.
stop_sign_roi_x_m: 1.5
stop_sign_slowdown_start_x_m: 1.5
stop_sign_stop_x_m: 0.7
highway_enter_roi_x_m: 1.5
highway_exit_roi_x_m: 1.5
generic_sign_roi_x_m: 1.5
```

실행:
```bash
ros2 launch seame_ros total_system_path_sign.launch.py
```
나머지 인자 (engine_path / use_rviz / planning_mode 등) 모두 total_system 과 동일하게 노출.

---

## 5. 구현 단계 (작업 순서)

1. **config + roi_checks 확장** — 신규 파라미터/헬퍼만 추가. flag 기본 false 로 동작 변경 0.
   - 검증: `load_config()` 로 신규 cfg 키가 로드되는지 확인.
   - 검증: production/sim yaml 에 새 XY 키가 기존 `sign_roi_x_m`, `stop_sign_slowdown_stop_x_m` 와 동일한 호환값으로 명시되어 있는지 확인.
   - 검증: `validate_config()` 제약이 잘못된 값을 잡는지 확인.

2. **evaluator.py XY mode class별 ROI 분리** — `use_path_sign_roi=False` 인 기존 경로에서 stop / highway_enter / highway_exit / generic 의 rect hit 를 각자 변수로 분리.
   - flag 와 무관한 작업. 이 단계만으로도 기존 total_system 의 ROI 공유 문제 해소.
   - 검증 (unit): `stop_sign_roi_x_m=1.5`, `highway_enter_roi_x_m=0.8` 설정 시 detection x=1.0 인 highway_enter 는 미트리거, stop 은 트리거.
   - 검증 (sim): production/sim yaml 에 신규 XY 키를 기존 값과 동일하게 명시한 상태 → 기존 trigger 시퀀스 100% 동일.

3. **evaluator.py path-sign 분기** — `use_path_sign_roi=True` 이면 class별 path detection gate.
   - 검증 (unit): stop sign `ds=1.0` → `stop_sign_hit=True`, `stop_sign_min_ds=1.0`.
   - 검증 (unit): traffic light `ds=1.0`, `traffic_light_detection_s_max_m=0.6` → 미트리거.
   - 검증 (unit): stop sign `ds=1.3`, `stop_sign_detection_s_max_m=1.2` → 미트리거.
   - 검증 (sim): 기존 sim 에서 flag=false 로 회귀 통과.

4. **state_tracker.py stop sign action gate 분리**.
   - 검증 (unit): `stop_sign_min_ds=0.4` and `stop_sign_stop_s_m=0.55` → STOP latch.
   - 검증 (unit): `stop_sign_min_ds=0.7` and `stop_sign_slowdown_start_s_m=0.85` → slowdown only.
   - 검증 (unit): `stop_sign_min_ds=1.0` and `stop_sign_detection_s_max_m=1.2` → detected only, no slowdown/stop.
   - 검증 (unit): path mode slowdown ratio 가 `stop_sign_stop_s_m` 와 `stop_sign_slowdown_start_s_m` 기준으로 계산되는지 확인.

5. **path-sign 전용 yaml + 신규 런치파일 생성** — total_system include + `roi_filter_params_file` override.
   - 검증 (sim): `total_system_path_sign.launch.py` 실행 시 obstacle_roi_filter 에 `use_path_sign_roi=True` 와 class별 path-sign params 가 로드되는지 확인.

6. **곡선 구간 트리거 거리 측정** — 6절 검증.

7. **projection 성능 계측** — path-sign on/off 에서 `evaluate_detections()` 처리 시간 비교.
   - 검증: sign 후보가 많은 프레임에서도 detection callback 이 20Hz budget 을 침범하지 않는지 확인.

각 단계는 독립 PR/커밋 단위로 분리.

---

## 6. 검증 시나리오

### 6.1 단위
- `evaluate_detections` 의 sign 분기 path/XY 경로 모두 단위 테스트 추가 (pytest).
- (s_p, d_p) 게이팅 boundary: `s_min`, class별 `*_detection_s_max_m`, `sign_detection_d_half_m` 경계 직접 검증.
- stop sign detection gate 와 action gate 분리 검증:
  - `stop_sign_stop_s_m` 이내: STOP 후보.
  - `stop_sign_stop_s_m < ds <= stop_sign_slowdown_start_s_m`: slowdown.
  - `stop_sign_slowdown_start_s_m < ds <= stop_sign_detection_s_max_m`: detection only.
  - `ds > stop_sign_detection_s_max_m`: ignore.
- `validate_config()` 가 `stop_sign_stop_s_m <= stop_sign_slowdown_start_s_m <= stop_sign_detection_s_max_m` 위반을 잡는지 검증.
- XY mode stop action gate 도 동일하게 검증:
  - `stop_sign_stop_x_m` 이내: STOP 후보.
  - `stop_sign_stop_x_m < x <= stop_sign_slowdown_start_x_m`: slowdown.
  - `stop_sign_slowdown_start_x_m < x <= stop_sign_roi_x_m`: detection only.
  - `x > stop_sign_roi_x_m`: ignore.
- `validate_config()` 가 `stop_sign_stop_x_m <= stop_sign_slowdown_start_x_m <= stop_sign_roi_x_m` 위반을 잡는지 검증.

### 6.2 회귀 (regression)
- 기존 `sim.launch.py` (path-sign flag OFF) 로 sim 1회 주행 → 기존 trigger 시퀀스/거리 동일해야 함.
- `/obstacle_roi/event_xy` 의 payload (class, map x, map y) 가 동일한지 비교.

### 6.3 핵심 회귀 — 곡선 구간 거리 일관성
**가설**: path 모드는 곡률 무관하게 일정 호 거리에서 trigger.

**측정 방법**:
- 직선 구간 / 곡선 구간 각각에서 stop sign 1개씩 배치.
- 두 launch 파일 (`total_system` vs `total_system_path_sign`) 로 같은 sim run.
- `/perception/state` 의 stop_sign_slowdown_active=true 가 되는 순간의 ego s 와 표지판 map 위치를 기록.
- 직선과 곡선에서의 trigger arc-length 차이:
  - XY 모드: ±0.1~0.3m 변동 예상.
  - path 모드: ±0.05m 이내여야 합격.

### 6.4 튜닝
- 6.3 의 path-mode trigger 거리가 사용자 의도 (직선에서 잘 작동하던 거리) 와 다르면 아래 순서로 튜닝한다.
  1. stop sign 을 너무 멀리 "보는" 문제가 있으면 `stop_sign_detection_s_max_m` 를 줄인다.
  2. stop sign 은 보이지만 감속이 너무 빠르면 `stop_sign_slowdown_start_s_m` 를 줄인다.
  3. 정지 latch 가 너무 빠르거나 늦으면 `stop_sign_stop_s_m` 만 조정한다.
  4. 다른 표지판이 너무 멀리 trigger 되면 해당 class 의 `*_detection_s_max_m` 만 조정한다.
- XY mode 에서 동일 문제가 남으면 path 계열이 아니라 XY 계열을 조정한다.
  1. stop sign 을 너무 멀리 "보는" 문제: `stop_sign_roi_x_m`.
  2. stop sign 감속이 너무 빠른 문제: `stop_sign_slowdown_start_x_m`.
  3. stop latch 가 너무 빠르거나 늦은 문제: `stop_sign_stop_x_m`.
  4. highway/generic event 과조기 발화: `highway_enter_roi_x_m`, `highway_exit_roi_x_m`, `generic_sign_roi_x_m`.
- 곡선 구간에서 일관성만 확보되면 1차 목표 달성.

---

## 7. Fallback / 롤백 전략

- `use_path_sign_roi=False` 가 기본값이고, production/sim yaml 의 신규 XY 키는 기존 값과 동일하게 명시 → 기존 launch 의 기본 동작 영향 0.
- 신규 path-sign yaml / launch 만 true 로 override.
- 런타임 path 가용성 (`path_projection_available`) 이 false 인 프레임에서는 path 모드여도 자동으로 XY 게이팅으로 fallback.
- 문제 발견 시: 신규 launch 만 실행하지 않으면 즉시 원복. 코드 revert 불필요.

---

## 8. 미해결 / 후속 과제 (이번 작업 범위 외)

- crosswalk sign (5) 의 1차 detection gate 는 path 기반으로 전환한다. 단 `crosswalk_release_s` 재산출과 zone filtering 흐름은 기존 구조를 유지하고, 필요 시 별도 PR 에서 더 정리한다.
- traffic light (9) 의 color 분류는 `traffic_color_perception` 토픽으로 독립. 거리 게이팅만 path 로 전환됨.
- `stop_sign_slowdown_stop_x_m` 등 XY 파라미터는 deprecation 표기 후 다음 사이클에서 제거 검토.
- sign class 가 계속 늘어나면 명시적 `*_detection_s_max_m` 파라미터 대신 flat list 기반 `path_sign_detection_specs` 로 일반화 검토.

---

## 9. 요약 체크리스트

- [ ] `config.py` — path 계열 (`*_detection_s_max_m`, stop action gate `stop_sign_slowdown_start_s_m` / `stop_sign_stop_s_m`, `sign_detection_d_half_m`) 추가
- [ ] `config.py` — XY 계열 class별 (`stop_sign_roi_x_m` / `highway_enter_roi_x_m` / `highway_exit_roi_x_m` / `generic_sign_roi_x_m`) 추가
- [ ] `config.py` — XY stop action gate (`stop_sign_slowdown_start_x_m` / `stop_sign_stop_x_m`) 추가
- [ ] `config.py` — `validate_config()` 에 detection/action gate 제약 + `*_roi_x_m >= 0` 추가
- [ ] `obstacle_roi_filter.yaml` — 신규 키 호환값 명시 (flag=false 유지)
- [ ] `obstacle_roi_filter_sim.yaml` — 신규 키 호환값 명시 (flag=false 유지)
- [ ] `obstacle_roi_filter_path_sign.yaml` — path-sign 값 + flag=true 추가
- [ ] `perception_2` install 규칙 — `obstacle_roi_filter_path_sign.yaml` 이 package share params 에 설치되는지 확인
- [ ] `roi_checks.py` — `in_sign_path_range()` + `in_sign_rect_xmax()` 추가
- [ ] `evaluator.py` — XY 분기에서 stop / highway_enter / highway_exit / generic 의 rect hit 를 class별 변수로 분리
- [ ] `evaluator.py` — sign 분기 path 게이팅 + `stop_sign_min_ds` 기록
- [ ] `EvaluationResult` 에 `stop_sign_min_ds` 필드 추가
- [ ] `state_tracker.py` — STOP latch / slowdown ratio 를 stop action gate 기준으로 분기
- [ ] `FilterState` 에 path-mode slowdown 거리 `stop_sign_slowdown_ds` 추가
- [ ] `launch/total_system_path_sign.launch.py` 생성 (total_system include + `roi_filter_params_file` override)
- [ ] `launch/total_system_path_sign.launch.py --show-args` 로 주요 인자 forward 확인
- [ ] path-sign projection 성능 guard / timing 계측 추가
- [ ] unit test 추가 (XY class별 분리 + path 게이팅 + stop detection/action 분리)
- [ ] sim 회귀 (flag=off, 신규 XY 키 호환값 명시) 통과 확인
- [ ] sim 곡선 구간 trigger 거리 일관성 측정
- [ ] `total_system.launch.py` 는 무수정 확인
