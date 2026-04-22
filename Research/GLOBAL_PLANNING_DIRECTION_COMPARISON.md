# Global Planning 방향 비교 분석

## 목적

이 문서는 다음 두 기준을 비교해서, 앞으로 어떤 방향으로 정리하는 것이 더 나은지 판단하기 위해 작성했다.

1. 사용자가 이전에 실제로 사용하던 `global_planning` 구현
2. 현재 [`planning/GLOBAL_PLANNING_ANALYSIS.md`](/home/dongmin/seame/seame_ros/src/planning/GLOBAL_PLANNING_ANALYSIS.md) 에 적힌 방향

비교 대상은 단순 코드 스타일이 아니라 다음이다.

- 책임 분리
- 토픽 계약의 명확성
- controller 복잡도
- path 전환 안정성
- QoS / late join 안정성
- 디버깅 가능성
- 현재 코드베이스에 넣을 때의 리스크

---

## 세 가지 기준선

### 1. 현재 워크스페이스 상태

현재 워크스페이스의 `planning/src/global_planning.cpp`는 다음 상태에 가깝다.

- `/global_path` 하나만 발행
- `control_path_pub_` 없음
- `local_path`, `lane_change_started`, `lane_return_completed` 기반 레거시가 남아 있음
- `on_timer()`에서 stamp만 바꿔 주기 재발행

즉, 지금 코드는 "문서가 비판하는 현재 상태"와 거의 일치한다.

### 2. 사용자가 쓰던 이전 planning 파일

사용자가 제공한 이전 구현은 다음 특징이 있다.

- `/global_path`와 `/control_path`를 명시적으로 분리
- planner 내부에서 `external_patch_path`를 받아 `selected_path_`를 결정
- controller는 최종 선택된 path 하나만 보면 됨
- publish는 10 Hz maintenance loop가 돌지만, 실제 publish는 `path_uid` 비교로 변경 시점에만 수행
- lane change용 `local_path`, `lane_change_started`, `lane_return_completed`, `LaneRejoinAnchor`도 함께 품고 있음

즉, 이전 구현은 단순히 "옛날 코드"가 아니라, 이미 다음 두 생각을 담고 있었다.

- source path와 control path는 다르다
- path arbitration은 planner 쪽에서 끝내고 controller는 추종에 집중한다

### 3. 문서 방향

`GLOBAL_PLANNING_ANALYSIS.md`의 핵심 선택은 Option B이다.

- `global_planning`은 `/global_path`만 발행
- `obstacle_path_patcher`는 `/planning/patch_path` 발행
- `global_control_node`가 `/global_path`와 `/planning/patch_path`를 동시에 구독
- fresh한 patch가 있으면 controller가 patch를 따르고, 아니면 global path를 따름

문서의 의도는 분명하다.

- planner를 단순화하고
- 레거시 lane-change 상태 머신을 제거하고
- reactive 선택 로직을 controller로 옮기자는 것

---

## 핵심 결론

결론부터 말하면, 이전 planning 파일의 큰 방향이 더 낫다.

단, 그대로 복원하는 것이 아니라 아래처럼 정리하는 것이 가장 좋다.

### 추천 방향: "이전 구조를 단순화한 A'"

- `/global_path`는 reference/source path로 유지
- `/control_path`는 최종 추종 path로 유지
- planner가 `patch_path` freshness 기반 선택만 수행
- controller는 `/control_path` 하나만 구독
- 기존 lane-change 이벤트 기반 상태 머신은 제거
- 필요 없으면 `Local` 모드와 `LaneRejoinAnchor`도 제거
- publish는 이전 구현처럼 event-driven dedupe 유지

즉, 추천안은 "문서의 문제의식"은 받아들이되, "선택 로직을 controller로 옮긴다"는 결론까지는 따라가지 않는 것이다.

---

## 왜 이전 구조가 더 좋은가

### 1. `/global_path`와 `/control_path` 분리는 실제로 유용하다

이전 구현의 가장 좋은 점은 토픽 의미가 명확하다는 것이다.

- `/global_path`: 기준이 되는 원본 경로
- `/control_path`: 지금 controller가 실제로 따라야 하는 경로

이 분리는 단순한 토픽 추가가 아니라 계약 분리다.

장점은 명확하다.

- controller는 path arbitration을 몰라도 된다
- debug 시 "원래 경로"와 "현재 적용 경로"를 동시에 볼 수 있다
- patcher나 다른 모듈은 항상 원본 `/global_path`를 기준으로 동작할 수 있다
- 주행 이상 시 문제가 source path인지 selected path인지 바로 분리된다

문서 방향처럼 controller가 직접 `/global_path`와 `/planning/patch_path`를 선택하면, 외부에서 "현재 최종 추종 경로"를 별도 토픽으로 보기 어렵다. 결국 나중에 디버깅이나 RViz 확인용으로 다시 `/control_path`에 해당하는 개념을 만들 가능성이 높다.

### 2. controller는 path selector보다 path follower에 가까워야 한다

현재 `global_control_node`는 이미 pure pursuit, speed planning, lane centerline blending, stale pose guard, goal stop, longitudinal command timeout 등으로 꽤 복잡하다.

여기에 patch path arbitration까지 넣으면 다음 문제가 생긴다.

- active path 선택 상태가 controller 내부로 숨어든다
- `last_nearest_idx_`, `last_target_idx_`를 path별로 따로 관리해야 한다
- speed preview, goal stop, strict path order까지 active path 전환과 함께 다시 맞춰야 한다
- 이후 다른 controller가 생기면 동일 로직을 또 넣어야 한다

문서에서는 `latest_longitudinal_cmd_timeout` 패턴 재사용을 근거로 들지만, speed override와 path arbitration은 난이도가 다르다.

- speed command는 스칼라 값 override다
- path는 내부 index state, preview, goal proximity, order constraint를 동반한다

즉, "fresh면 쓰고 아니면 기본값"이라는 겉 패턴은 같아도, 실제 파급 범위는 path 쪽이 훨씬 크다.

### 3. 이전 구현은 이미 event-driven publish에 가까웠다

문서가 비판한 현재 코드의 문제 중 하나는 "내용은 안 바뀌는데 stamp만 바꿔 계속 재발행"이다.

그런데 사용자가 쓰던 이전 구현은 이 부분을 이미 상당 부분 해결하고 있었다.

- `cached_path_uid_`
- `selected_path_uid_`
- `has_published_global_path_`
- `has_published_control_path_`
- `publish_global_path_snapshot()`
- `publish_control_path_snapshot()`

즉, maintenance timer는 돌지만, 실제 DDS publish는 geometry가 바뀔 때만 하도록 설계돼 있었다.

이건 문서 방향보다 오히려 더 좋은 출발점이다. 문서가 새로 제안한 `path_dirty_` 기반 발행을 새로 도입하기보다, 이전 구현의 UID dedupe를 단순화해서 유지하는 편이 더 자연스럽다.

### 4. QoS와 late join 관점에서도 이전 구조가 더 안전하다

이전 구현은 `/global_path`와 `/control_path` 둘 다 `transient_local().reliable()` publisher였다.

이 설계의 의미는 다음과 같다.

- controller가 늦게 떠도 `/control_path`를 바로 받을 수 있다
- monitoring 노드가 늦게 붙어도 마지막 최종 경로를 받을 수 있다
- `/global_path`와 `/control_path`를 둘 다 latch처럼 사용할 수 있다

반면 문서 방향은 planner가 `/global_path`만 발행하고 controller가 이를 직접 구독하는데, 현재 controller 구현은 `best_effort` path subscriber다. 이 상태에서 planner publish를 완전히 이벤트 기반으로 줄이면 startup 순서에 따라 controller가 경로를 못 받는 케이스가 생길 수 있다.

즉, 문서 방향을 쓰려면 controller 쪽 QoS 계약까지 같이 정리해야 한다. 이전 구조는 이 점에서 더 폐쇄적이고 안전하다.

### 5. 문서가 지적한 "cycle"은 실제 문제를 과장한 면이 있다

문서는 Option A를 이렇게 본다.

- `global_planning -> patcher -> global_planning`
- 그래서 순환 토폴로지라 구조적으로 나쁘다

하지만 이전 구현은 같은 노드가 두 역할을 가진 경우다.

- `/global_path`는 source output
- `/planning/patch_path`는 external reactive input
- `/control_path`는 selected output

이 경우 node graph만 보면 cycle처럼 보일 수 있지만, 중요한 건 `/planning/patch_path`가 다시 `/global_path`를 바꾸지 않는다는 점이다.

즉, 실제 데이터 의미는 다음이다.

- source path는 planner가 결정
- patch path는 source path에서 파생
- control path는 source/patch 중 하나를 선택한 결과

이 구조는 "feedback control loop"라기보다 "path manager"에 더 가깝다.

문제의 본질은 cycle 자체보다 다음이었다.

- planner 안에 lane-change 상태 머신까지 같이 들어가 있었다
- `Local` 모드, rejoin anchor, runtime mode switching이 planner를 너무 비대하게 만들었다

따라서 버려야 할 것은 "planner 내부 선택" 자체가 아니라 "planner 내부의 과도한 상태 머신"이다.

---

## 이전 구현의 문제점도 분명하다

이전 planning 파일을 그대로 다시 쓰는 것은 추천하지 않는다.

### 1. planner 책임이 너무 넓다

이전 구현은 한 파일 안에 다음이 다 들어 있다.

- GraphML load / A*
- default path load
- map->odom / global_pose 생성
- lane change local path switching
- lane return rejoin anchor
- external patch timeout / hold
- `/global_path` + `/control_path` publish

즉, "global planner"라기보다 "path manager + pose bridge + route planner"에 가깝다.

이 중 유지할 가치가 높은 것은 다음뿐이다.

- `/global_path` vs `/control_path` 분리
- external patch freshness selection
- dedupe publish

나머지는 기능 필요성이 없으면 정리해야 한다.

### 2. `Local` 모드 기반 lane-change 상태 머신은 복잡하다

이전 구현의 진짜 부담은 external patch가 아니라 아래였다.

- `local_path_sub_`
- `lane_change_started_sub_`
- `lane_return_completed_sub_`
- `lane_change_active_`
- `pre_lane_change_mode_`
- `local_active_`
- `LaneRejoinAnchor`

이건 문서가 비판한 지점과 같다.

이 로직은 path freshness override가 아니라 explicit state machine이다. 외부 trigger, 복귀 시점, trim, anchor validity까지 엮이기 때문에 planner를 무겁게 만든다.

즉, 이전 구현에서 잘라내야 할 부분은 여기다.

### 3. planner 이름과 실제 역할이 어긋난다

만약 planner가 `/control_path`까지 관리할 거라면, 개념상은 `global_planning`보다 `path_manager` 또는 `path_selector`에 가깝다.

이건 당장 rename이 필수는 아니지만, 문서 설계 시 역할 설명을 명확히 해야 한다.

---

## 문서 방향의 장점

문서 방향도 장점은 분명하다.

### 1. planner가 단순해진다

문서대로 하면 planner는 거의 다음만 한다.

- CSV/GraphML 로드
- `/global_path` 발행

이건 매우 단순하고 이해하기 쉽다.

### 2. legacy lane-change 제거가 쉽다

controller에 patch selector를 넣으면 planner 안의 `Local` 모드와 lane-change 이벤트를 거의 바로 걷어낼 수 있다.

### 3. 현재 코드에서 단기 패치로는 손쉬울 수 있다

이미 current workspace는 `/global_path` 하나 중심으로 흘러가고 있으니, 단기적으로는 controller에 patch subscriber 하나 더 붙이는 것이 빠른 수정일 수 있다.

---

## 그런데도 문서 방향을 1순위로 추천하지 않는 이유

### 1. controller 수정 비용이 planner 단순화 이득보다 크다

문서에서는 controller 쪽 변경을 "중간 난이도"로 봤지만 실제로는 더 넓다.

영향 범위는 다음까지 간다.

- nearest/target index state
- speed preview 기준 path
- goal stop 기준 path
- path signature reset
- path switch 순간의 state continuity

특히 현재 controller는 `last_nearest_idx_`, `last_target_idx_`를 여러 helper가 직접 사용한다. 이 구조에서 active path를 둘 이상 두면 결국 path-state를 구조체로 분리해야 안정적이다.

즉, controller는 단순 subscriber 하나 추가 수준이 아니라 내부 상태 모델 변경이 필요하다.

### 2. 의미상 최종 path가 사라진다

문서 방향에서는 외부에서 보이는 것은 `/global_path`와 `/planning/patch_path` 뿐이다.

하지만 실제 주행은 controller 내부에서 선택된 "active path"를 따른다. 이 active path가 토픽으로 노출되지 않으면 디버깅 포인트가 하나 줄어든다.

이건 실차에서 생각보다 큰 차이다.

- planner는 정상인데 controller가 global/patch 전환을 다르게 한 경우
- patch timeout 직전/직후 behavior 확인
- RViz에서 "지금 실제로 따라가는 path" 확인

이런 경우 `/control_path`가 있는 쪽이 훨씬 낫다.

### 3. 다중 소비자 확장성도 떨어진다

지금은 controller 하나만 path를 써도, 나중에 다음이 생길 수 있다.

- safety monitor
- visualization node
- parking coordinator
- logging / replay

이때 "final selected path"가 planner 밖에 존재하지 않고 controller 내부에서만 결정되면 재사용성이 떨어진다.

---

## 가장 나은 정리안

### 추천안: 이전 구조를 단순화한 "A'"

아키텍처는 다음처럼 정리하는 것이 가장 좋다.

```text
global_planning
  ├─ publish /global_path   (reference/source)
  ├─ subscribe /planning/patch_path
  └─ publish /control_path  (selected/final)

global_control_node
  └─ subscribe /control_path only
```

이 안의 원칙은 명확하다.

- planning layer에서 path meaning을 끝낸다
- control layer는 path following만 한다
- source path와 selected path를 둘 다 남긴다

### 이 안에서 유지할 것

- `global_path_topic_` / `control_path_topic_` 분리
- `external_patch_path_fresh()`
- `external_patch_hold_sec_`
- `publish_global_path_snapshot()`
- `publish_control_path_snapshot()`
- `path_uid_from_path()` 기반 dedupe

### 이 안에서 제거할 것

- `local_path_sub_`
- `lane_change_started_sub_`
- `lane_return_completed_sub_`
- `lane_change_active_`
- `pre_lane_change_mode_`
- `Local` planning mode

### 조건부로 남길 것

- `LaneRejoinAnchor`
  - lane-change local path를 계속 쓸 계획이면 유지 가능
  - patch_path freshness override 구조로 완전히 갈 거면 제거 권장

- `global_pose_pub_`
  - 다른 노드가 실제로 의존하면 유지
  - planner 역할 축소가 목표면 분리 검토

---

## 실제 코드베이스 기준 권장 마이그레이션

### 1단계

현재 문서의 "레거시 lane-change 제거" 문제의식은 그대로 받아들인다.

- planner에서 `local_path` / lane-change event 기반 state machine 제거
- `config.yaml`, `config_bfmc.yaml`에서 관련 key 제거

### 2단계

이전 구현의 dual-topic 구조를 되살린다.

- `/global_path` 복원
- `/control_path` 복원
- controller `path_topic`을 `/control_path`로 변경

### 3단계

external patch integration은 planner에서만 유지한다.

- `planning_external_patch_path_topic`
- `planning_enable_external_patch_path`
- freshness timeout
- optional hold

### 4단계

publish 정책은 이전 구현처럼 유지한다.

- maintenance timer는 남겨도 됨
- 실제 publish는 UID 변화 시에만 수행
- 강제 publish가 필요한 시점만 `force=true`

### 5단계

실차 검증은 다음 순서가 좋다.

1. `/global_path`가 최초 1회만 publish되는지 확인
2. `/control_path`가 평상시 `/global_path`와 동일한지 확인
3. patch 수신 시 `/control_path`만 바뀌는지 확인
4. patch timeout 또는 clear 시 `/control_path`가 원복되는지 확인
5. controller가 `/control_path` 하나만으로 정상 추종하는지 확인

---

## 최종 판단

### 문서 방향에서 받아들여야 하는 것

- planner의 lane-change 레거시는 제거해야 한다
- stamp churn 재발행은 없애야 한다
- patch path selection은 freshness 기반으로 단순화해야 한다

### 문서 방향에서 받아들이지 않는 것이 좋은 것

- "patch 선택은 controller가 해야 한다"
- "`/control_path`는 없어도 된다"
- "planner가 patch를 구독하면 구조적으로 나쁘다"

### 최종 추천

가장 좋은 방향은 다음 한 줄로 정리할 수 있다.

> 이전 planning 파일의 `/global_path` + `/control_path` 분리 구조는 유지하고, lane-change 상태 머신만 걷어낸 뒤, external patch freshness override만 planner에 남기는 것이 현재 코드베이스와 실차 운용 모두에 가장 적합하다.

즉, 추천은 문서의 Option B가 아니라, 이전 구현을 단순화한 A'다.

---

## 부록: 선택 기준을 한 표로 요약

| 항목 | 이전 구현 그대로 | 문서 Option B | 추천안 A' |
|---|---|---|---|
| planner 단순성 | 낮음 | 높음 | 중간 |
| controller 단순성 | 높음 | 낮음 | 높음 |
| source/control path 분리 | 있음 | 없음 | 있음 |
| path arbitration 위치 | planner | controller | planner |
| lane-change 레거시 | 많음 | 제거 가능 | 제거 |
| QoS / late join 안정성 | 좋음 | 추가 정리 필요 | 좋음 |
| 디버깅 가시성 | 좋음 | 낮음 | 좋음 |
| 확장성 | 좋음 | controller 종속 | 좋음 |
| 추천도 | 낮음 | 보조안 | 최고 |

