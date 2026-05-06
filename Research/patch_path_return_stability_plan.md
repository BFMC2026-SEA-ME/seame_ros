# Patch path 원본 복귀 순간 흔들림 개선 계획

작성일: 2026-05-06
대상 문제: 장애물 회피용 patch path를 통과한 뒤 `/control_path`가 원본 path로 복귀하는 순간 고속에서 path target이 튀고 차량이 흔들리는 현상

본 문서는 코드 변경 전에 원인 가설, 변경 범위, 검증 기준을 먼저 합의하기 위한 계획서다.

---

## 1. 문제 정의

### 1-1. 관측 증상

장애물 회피를 위해 `global_planning`이 `/control_path`에 patch path를 publish한다.
차량이 patch 구간을 지나 `patch_completed`로 판단되면 patch가 clear되고 `/control_path`가 원본 `selected_path_`로 복귀한다.

이 복귀 순간, 특히 speed가 빠를 때 control의 lookahead target 또는 조향 명령이 순간적으로 튀면서 차량 path가 흔들리는 느낌이 발생한다.

### 1-2. 중요한 전제

이번 문제는 "12초가 지나 patch가 중간에 강제 원복되는 문제"가 아니다.

사용자가 지적한 핵심은 다음이다.

- lane change / patch 회피는 이미 끝남
- patch된 path의 return ramp도 지나감
- 그 뒤 patch path가 원본 path로 바뀌는 이벤트 자체에서 튐이 발생하는 것으로 보임

따라서 우선순위는 `patch_max_lifetime_sec`이 아니라, **path 교체 이벤트가 control 상태를 어떻게 건드리는지**와 **patch 완료 판정이 충분히 늦게 일어나는지**를 확인하는 것이다.

---

## 2. 현재 코드 경로

### 2-1. `global_planning` patch clear 경로

파일: `src/planning/src/global_planning.cpp`

관련 흐름:

1. `build_local_patch_from_locked()`가 `selected_path_`를 복사해 `patch_path_cache_` 생성
2. patch window 내 point를 lateral offset 적용
3. `patch_end_s_ = s_list[end_idx]` 저장
4. `update_active_patch_state()`에서 ego progress 계산
5. `ego_s > patch_end_s_ + patch_completion_margin_m_`이면 `patch_completed`
6. `clear_active_patch("patch_completed")`
7. `patch_path_active_ = false`
8. `publish_control_path_now()`가 원본 `selected_path_` publish

주요 파라미터:

- `patch_return_ramp_m: 0.6` in `src/Params/obstacle_path_patcher.yaml`
- `patch_completion_margin_m: 0.20`
- `patch_clear_confirm_sec: 0.8`
- `patch_max_lifetime_sec: 12.0`

### 2-2. `global_control_node` path 교체 처리

파일: `src/control/src/global_control_node.cpp`

`on_path()`는 path geometry signature가 바뀌면 `path_changed=true`로 처리한다.
patch path와 원본 path는 pose 개수는 같지만 일부 point 좌표가 다르므로 signature는 바뀐다.

기존 동작의 핵심 위험:

- 같은 size의 path 교체에서는 `last_nearest_idx_`는 유지한다.
- 하지만 `last_target_idx_`를 `last_nearest_idx_`로 다시 접는다.
- `has_prev_target_base_`를 false로 만들고 sign-flip / previous-target guard도 초기화한다.

즉 patch clear 순간 control은 "같은 index 체계의 부드러운 path 교체"가 아니라 "target tracking 상태 일부 초기화"로 받아들일 수 있다.
고속에서는 lookahead가 갑자기 짧아지거나 target lateral이 한 프레임 이상 바뀌어 조향이 튈 가능성이 있다.

---

## 3. 가정

| # | 가정 | 근거 | 틀렸을 때 대응 |
|---|------|------|----------------|
| A1 | patch path와 원본 path는 같은 size이며 index i가 같은 진행 순서 지점을 의미한다 | `patch_path_cache_ = base` 후 point 위치만 수정 | size가 달라지는 경우는 full search 유지 |
| A2 | ramp 끝에서 patch와 original geometry는 0으로 수렴한다 (코드 확인됨: `smootherstep01(0)=0`). 단 `patch_completion_margin_m=0.20 < max_lookahead=0.65`이므로 clear 직후 control이 보는 forward 구간에는 여전히 nonzero offset point가 포함될 수 있음 | `global_planning.cpp:2956-2961` smootherstep weight | 차이가 cm 단위면 변경안 B로 흡수, mm 단위면 무시 가능 |
| A3 | 흔들림의 1차 원인은 planner의 path geometry보다 control의 path-change state reset일 가능성이 높다 | 기존 `on_path()`가 same-size 교체에도 `last_target_idx_`와 previous target guard 초기화 | 로그로 target_idx / target_base jump 확인 |
| A4 | speed가 빠를수록 target jump가 차체 흔들림으로 커진다 | Pure Pursuit 특성상 같은 lateral jump도 고속에서 더 큰 yaw response | speed 제한은 보조 대책으로만 검토 |
| A5 | `patch_return_ramp_m=0.6`은 이미 너무 짧은 값은 아니다 | 현재 사용 yaml 기준 0.6m | 실차에서 geometry 자체가 급하면 0.8~1.2m 검토 |

---

## 4. 목표 및 성공 기준

### 4-1. 목표

patch path에서 원본 path로 복귀하는 순간 control의 lookahead target, steering command, 차량 yaw response가 불연속적으로 튀지 않게 한다.

### 4-2. 측정 가능한 성공 기준

| # | 기준 | 측정 신호 |
|---|------|-----------|
| S1 | patch clear 직후 `last_target_idx_`가 `last_nearest_idx_`로 갑자기 접히지 않음 | `global_control_node` debug log |
| S2 | patch clear 전후 `target_base.x` lateral jump가 0.04m 이하 | `steer_dbg target=(lat=...)` |
| S3 | patch clear 전후 steering command jump가 0.05rad 이하 | `steer_dbg pp/total` 또는 Ackermann steering |
| S4 | 차량 yaw가 복귀 순간 한쪽으로 튀지 않음 | 영상 / odom yaw rate |
| S5 | patch 완료 후 원본 path 복귀가 지연되어 다음 구간 추종을 방해하지 않음 | `/control_path`, rviz, 주행 영상 |
| S6 | patch **activate** 직후 target swing이 1~2 cycle 안에 시작 (R4 검증) | `steer_dbg target=(lat=...)` 시간 추이 |

S1~S3, S6는 로그 기준, S4~S5는 실차/시뮬레이션 주행 기준이다.

---

## 5. 변경 전략

### 5-1. 원칙

1. planner의 patch geometry를 크게 바꾸기 전에 control의 path-change 상태 리셋을 먼저 제거한다.
2. 같은 size path 교체만 보존하고, size가 바뀌는 구조적 path 교체는 기존처럼 초기화한다.
3. 그래도 흔들리면 `patch_completion_margin_m` 튜닝을 한다.
4. 마지막 수단으로 planner에 fade-out state를 추가한다.

---

## 6. 변경안 A: same-size path 교체 시 control target 상태 보존

### 6-1. 변경 범위

파일: `src/control/src/global_control_node.cpp`

함수: `GlobalControlNode::on_path()`

### 6-2. 변경 내용

기존:

```cpp
last_nearest_idx_ = reseed_idx;
last_target_idx_  = reseed_idx;
lane_steer_lp_ = 0.0;
has_prev_target_base_ = false;
prev_target_base_ = Point2D{0.0, 0.0};
pending_target_flip_sign_ = 0;
pending_target_flip_cycles_ = 0;
```

계획:

- `first_path || size_changed`인 경우에만 위 상태를 초기화한다.
- same-size geometry change인 경우:
  - `last_nearest_idx_`는 기존처럼 유지
  - `last_target_idx_`도 유지
  - `has_prev_target_base_`와 `prev_target_base_` 유지
  - sign-flip pending state 유지

의도:

- patch path -> original path 복귀를 "새 path 시작"처럼 처리하지 않는다.
- Pure Pursuit lookahead target이 nearest로 갑자기 접히는 것을 막는다.
- branch hop 방지와 previous target reuse가 path 교체 직후에도 계속 동작하게 한다.

### 6-3. 리스크

| 리스크 | 설명 | 완화 |
|--------|------|------|
| R1 | size는 같지만 완전히 다른 path가 들어오면 old target index를 유지할 수 있음 | 현재 `/control_path`의 주요 same-size 변경은 patch/original 복귀다. 구조적 path는 size_changed 또는 first_path로 처리 |
| R2 | same-size지만 진행 순서가 다른 path가 들어오는 특수 케이스 | 발생하면 path source를 구분하는 mode flag가 필요. v1 범위 밖 |
| R3 | previous target guard가 너무 오래 유지되어 새 path 반응이 늦을 수 있음 | same-size path에 한정. S5로 검증 |
| R4 | A는 same-size 모든 전이(clear뿐 아니라 activate)에 동일하게 적용된다. patch 활성화 순간 sign-flip guard / previous-target hysteresis가 회피 swing을 1~수 cycle 지연시킬 가능성 | guard는 sec이 아닌 cycle 단위 → 영향 작을 가능성. Step 0 로그에서 patch activate 시점의 target 응답 지연도 함께 측정. 명백히 느려지면 "patch deactivation 한정 보존"을 위한 planner→control flag(별도 변경) 검토 |

### 6-4. 검증

1. `colcon build --packages-select control`
2. patch clear 직전/직후 `on_path` log 확인
   - 기대: `full_search=0`
   - 기대: `target_idx`가 `nearest_idx`로 접히지 않음
3. `steer_dbg`에서 `target=(lat=...)` jump 확인
4. 같은 scenario를 speed 25, 35, 40 이상에서 비교

---

## 7. 변경안 B: patch 완료 판정 margin 조정

### 7-1. 변경 범위

파일: `src/Params/obstacle_path_patcher.yaml`

현재:

```yaml
patch_completion_margin_m: 0.20
```

후보(단일안):

```yaml
patch_completion_margin_m: 0.65   # max_lookahead와 정렬
```

### 7-2. 판단 기준

`max_lookahead`가 `src/Params/config_bfmc.yaml`에서 0.65m다.
patch clear가 너무 이르면 control이 아직 return ramp 근방을 보고 있을 때 원본 path로 교체될 수 있다.
이 경우 same-size target 보존만으로도 작은 lateral geometry jump가 남을 수 있다.

따라서 변경안 A 이후에도 흔들림이 남으면, `patch_completion_margin_m`을 0.65로 늘려 clear 시점에 lookahead가 patch window 밖에 완전히 나가있도록 보장한다.
0.50은 어중간하므로 후보에서 제외.

### 7-3. 리스크

- patch path를 더 오래 유지한다.
- 그러나 return ramp 종료 후에는 patch path와 원본 path가 사실상 같으므로, 정상 상황에서는 부작용이 작아야 한다.
- closed-loop track에서 너무 오래 patch active가 유지되면 다음 obstacle 이벤트와 충돌할 수 있으므로 logs로 확인한다.

---

## 8. 변경안 C: planner fade-out state 추가

### 8-1. 적용 조건

변경안 A와 B 이후에도 patch clear 순간 lateral target jump가 남을 때만 진행한다.

### 8-2. 개념

`clear_active_patch()`에서 즉시 `patch_path_active_=false`로 원본 path를 publish하지 않는다.
대신 `patch_fade_out_active_` 상태를 둔다.

예시:

1. patch completed 발생
2. fade-out 시작 시점의 `patch_path_cache_` 보존
3. `fade_out_duration_sec` 또는 `fade_out_distance_m` 동안 offset을 점진적으로 0으로 줄인 path publish
4. fade-out 완료 후 원본 `selected_path_` publish

### 8-3. 장점

- path source 교체를 planner 쪽에서 부드럽게 만든다.
- control 상태 보존 여부와 무관하게 `/control_path` 자체가 연속성을 가진다.

### 8-4. 단점

- `global_planning.cpp` runtime state가 늘어난다.
- path마다 offset을 다시 계산하거나 patch-original delta를 저장해야 한다.
- clear reason, max lifetime, base path changed 같은 lifecycle과 상호작용이 복잡해진다.

### 8-5. v1에서 제외하는 이유

이번 문제의 1차 원인은 control의 path-change state reset으로 충분히 설명 가능하다.
fade-out은 더 무겁고 검증 범위도 넓다.
따라서 변경안 A/B 이후에도 문제가 남을 때만 진행한다.

---

## 9. 검증 절차

### 9-1. 빌드

```bash
colcon build --packages-select control
```

planner yaml만 변경하는 경우:

```bash
colcon build --packages-select control planning
```

### 9-2. 로그 확인 항목

`global_control_node`:

- `on_path: path changed, nearest_idx=..., target_idx=..., full_search=0`
- `steer_dbg pp=... total=... target=(lat=...,fwd=...)`
- `target_guard sign_flip hold...` 발생 여부

`global_planning`:

- `patch tick: held=... ego_s=... end_s=... completed=1 reason=patch_completed`
- `patch cleared (in-process): patch_completed`

### 9-3. 실차/시뮬레이션 테스트 순서

1. 동일 장애물 위치에서 speed 25로 baseline 주행
2. 동일 장애물 위치에서 speed 35로 재현
3. 가능하면 speed 40 이상에서 재현
4. 각 주행에서 patch clear 전후 1초 구간의 `target_base.x`, steering, yaw rate 비교
5. S1~S5 만족 여부 기록

---

## 10. 권장 진행 순서

### Step 0. 재현 및 계측 (코드 변경 없음)

`control_debug_logs`를 임시로 켜고 동일 시나리오에서 patch clear 전후 1초의 다음 신호를 캡처:

- `on_path` log: `nearest_idx`, `target_idx`, `full_search` 값
- `steer_dbg target=(lat=...)` 값
- ackermann steering

검증:

- patch clear 시점에 `last_target_idx_`가 `last_nearest_idx_`로 접히는 게 실제로 관측되는가
- `target_base.x` lateral jump가 cm 단위인가 (mm 수준이면 가설 재검토)
- patch **activate** 시점의 target 응답 지연도 함께 기록 (R4 baseline)

이 데이터가 가설을 뒷받침해야 Step 1 진행. 아니면 다른 원인(planner geometry, `patch_completed` 트리거 시점) 의심.

### Step 1. 변경안 A 적용

검증:

- `control` 빌드 성공
- patch clear 순간 `last_target_idx_` 보존 확인
- steering jump 감소 확인

### Step 2. 변경안 A만으로 부족하면 변경안 B 적용

검증:

- `patch_completion_margin_m` 0.50부터 테스트
- 부족하면 0.65까지 증가
- patch active가 불필요하게 오래 유지되는지 확인

### Step 3. 그래도 부족하면 변경안 C 설계

검증:

- fade-out duration/distance에 따른 `/control_path` 연속성 확인
- lifecycle edge case 테스트

---

## 11. 롤백 계획

### 변경안 A 롤백

`global_control_node.cpp::on_path()`에서 same-size path 교체 시에도 기존처럼:

- `last_target_idx_ = reseed_idx`
- `has_prev_target_base_ = false`
- pending flip state reset

으로 되돌린다.

### 변경안 B 롤백

`src/Params/obstacle_path_patcher.yaml`:

```yaml
patch_completion_margin_m: 0.20
```

으로 복구한다.

### 변경안 C 롤백

fade-out state 변수를 제거하고 `clear_active_patch()`가 즉시 원본 publish하도록 복구한다.

---

## 12. 코드 변경 전 체크리스트

코드를 바꾸기 전에 아래 항목을 먼저 확인한다.

- [ ] **(필수, Step 0)** patch clear 순간 `last_target_idx_`→`last_nearest_idx_` 접힘이 로그로 재현되는가
- [ ] **(필수, Step 0)** `target_base.x` lateral jump가 cm 단위인가 (mm 수준이면 가설 재검토)
- [ ] 이 문제가 12초 max lifetime이 아니라 `patch_completed` clear 순간 문제인지 로그로 확인
- [ ] `/control_path` patch path와 original path의 pose size가 같은지 확인 (코드 확인됨: `global_planning.cpp:2934` full copy 보장)
- [ ] `on_path`에서 same-size path 교체 시 `full_search=0`인지 확인
- [ ] patch **activate** 시점 swing 응답 지연 baseline 기록 (R4 검증용)
- [ ] 변경안 A만으로 충분한지 먼저 검증
- [ ] yaml 튜닝은 변경안 A 결과를 본 뒤 적용

