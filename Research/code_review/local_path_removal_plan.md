# Local Path Dead Code 제거 계획

작성일: 2026-04-30
대상 워크스페이스: `/home/dongmin/seame/seame_ros`
관련 파일: `planning/global_planning.cpp`, `Params/config*.yaml`

## 1. 목표

`/local_path` 기반 local mode 와 `/lane_change_started` / `/lane_return_completed` 토글 로직 제거. 현재 lane_change avoidance 는 **in-process patch** (`/planning/locked_obstacle_state` → `build_local_patch_from_locked` → `patch_path_cache_` → `/control_path`) 로 대체되어 local_path 코드 = **완전 dead code**.

### 1.1 dead code 확인 근거

- **`/local_path` publisher 없음**: src 트리 grep 결과 0 건. `local_path` 패키지 / 디렉토리 존재 안 함
- **`/lane_change_started`, `/lane_return_completed` publisher / subscriber 없음** (global_planning 외부): obstacle_roi_filter 는 yaml 코멘트만 (실제 구독 안 함)
- **`PlanningMode::Local` 진입 경로 없음**: 외부에서 mode 전환 트리거 없음. on_lane_change_started 가 유일한 진입이지만 publisher 가 없어 callback 호출 안 됨
- **`local_active_` 항상 false** 가 유지됨: set_active_path_from_local 만이 true 로 만드는데 호출 경로 dead

### 1.2 우선순위

connector_zone_plan 시작 전에 이 cleanup 부터 → 후속 plan 의 분기 / 가드 단순화. 약 50 줄 삭제 + 빌드 검증만.

## 2. 제거 범위

### 2.1 global_planning.cpp

**Subscriptions** ([:504-512](../../src/planning/src/global_planning.cpp#L504)):
- `local_path_sub_`
- `lane_change_started_sub_`
- `lane_return_completed_sub_`

**Member variables** ([:3586-3736](../../src/planning/src/global_planning.cpp#L3586)):
- `local_path_cache_`, `local_edge_ids_`, `local_node_ids_`
- `local_path_valid_`, `local_active_`
- `lane_change_active_`
- `pre_lane_change_mode_`, `enable_lane_change_switch_`
- `local_path_topic_`, `lane_change_started_topic_`, `lane_return_completed_topic_`
- `local_path_sub_`, `lane_change_started_sub_`, `lane_return_completed_sub_` (handles)

**Member functions**:
- `on_local_path()` ([:2622](../../src/planning/src/global_planning.cpp#L2622))
- `on_lane_change_started()` ([:3129](../../src/planning/src/global_planning.cpp#L3129))
- `on_lane_return_completed()` ([:3143](../../src/planning/src/global_planning.cpp#L3143))
- `set_active_path_from_local()` ([:2607](../../src/planning/src/global_planning.cpp#L2607))

**Conditional checks (조건문 단순화)**:
- `if (!local_active_)` → 무조건 실행 (조건 제거):
  - [:1628](../../src/planning/src/global_planning.cpp#L1628) `load_default_path_safe` 안
  - [:2281](../../src/planning/src/global_planning.cpp#L2281) `build_path_cached_safe` (또는 인접 함수) 안
- `local_active_ = false` 라인 (단순 reset 들):
  - [:1933](../../src/planning/src/global_planning.cpp#L1933) `clear_selected_path()`
  - [:2071](../../src/planning/src/global_planning.cpp#L2071) `combine_entry_path_with_default()`
  - [:2494](../../src/planning/src/global_planning.cpp#L2494) `set_active_path_from_global()`
  - [:2598](../../src/planning/src/global_planning.cpp#L2598) `set_active_path_global_trimmed_from_pose()`
- `if (enable_lane_change_switch_ && lane_change_active_)` ([:2646](../../src/planning/src/global_planning.cpp#L2646)) — 호출처 자체가 dead path 므로 else 분기로 단순화 또는 함수 자체 제거 (on_local_path 안)

**Logging**:
- [:625, 673-680](../../src/planning/src/global_planning.cpp#L625) `local mode topics:` 로그 라인
- [:699](../../src/planning/src/global_planning.cpp#L699) `case PlanningMode::Local: return "local";`

**load_config()** ([:760-775](../../src/planning/src/global_planning.cpp#L760)):
- `planning_local_path_topic`
- `planning_lane_change_started_topic`
- `planning_lane_return_completed_topic`
- `planning_enable_lane_change_switch`

**Enum** (`PlanningMode`):
- `Local` 값 + parse_planning_mode 의 "local" case ([:1655](../../src/planning/src/global_planning.cpp#L1655))

→ enum 값 자체는 남겨도 무방 (다른 곳 영향 없음). 깔끔히 제거하려면 enum 정의 + parse_planning_mode + 모든 switch case 손봐야 함. **1차에서는 case "local" 매핑만 제거**, enum 값은 다음 cleanup 으로 미룸 (작은 PR 유지).

### 2.2 config_bfmc.yaml ([Params/config_bfmc.yaml](../../src/Params/config_bfmc.yaml))

제거할 키:
- `planning_local_path_topic: "/local_path"` ([:46](../../src/Params/config_bfmc.yaml#L46))
- `planning_lane_change_started_topic: "/lane_change_started"` ([:49](../../src/Params/config_bfmc.yaml#L49))
- `planning_lane_return_completed_topic: "/lane_return_completed"` ([:52](../../src/Params/config_bfmc.yaml#L52))
- `planning_enable_lane_change_switch: true` ([:56](../../src/Params/config_bfmc.yaml#L56))

### 2.3 config.yaml (default 환경) ([Params/config.yaml](../../src/Params/config.yaml))

동일하게 제거:
- `planning_local_path_topic` ([:42](../../src/Params/config.yaml#L42))
- `planning_lane_change_started_topic` ([:45](../../src/Params/config.yaml#L45))
- `planning_lane_return_completed_topic` ([:48](../../src/Params/config.yaml#L48))
- `planning_enable_lane_change_switch` ([:58](../../src/Params/config.yaml#L58))

### 2.4 obstacle_roi_filter yaml — 코멘트만 정리

[obstacle_roi_filter.yaml:135](../../src/perception_2/params/obstacle_roi_filter.yaml#L135) `# lane_change_started 이후 ...` 코멘트 → 의미 그대로 유지 (실제 구독 없음, 단지 8 초 timeout 의 의미 설명). 코멘트 표현만 갱신 또는 그대로 두기:

```
# lane_change 발생 직후 이 시간 동안 car_blocking_window 기반 blocking 판정을 억제
```

`lane_change_started` 단어 빼서 토픽 의존 오해 제거.

### 2.5 sim_lane_change.yaml / lab_lane_change.yaml — local_path: 블록

[sim_lane_change.yaml:11-95](../../src/Params/sim_lane_change.yaml#L11) 의 `local_path:` ros__parameters 블록 → **이 plan 범위 밖** (별도 노드 설정으로 보임. 해당 노드 자체 제거 여부는 별도 검토).

→ **sim/lab_lane_change.yaml 은 이번 plan 에서 손대지 않음**.

## 3. 외부 의존성 검증

| 항목 | 확인 결과 |
|---|---|
| `/local_path` publisher | 없음 |
| `/local_path` subscriber (외부) | 없음 |
| `/lane_change_started` publisher | 없음 |
| `/lane_change_started` subscriber (외부) | 없음 |
| `/lane_return_completed` publisher | 없음 |
| `/lane_return_completed` subscriber (외부) | 없음 |
| `local_path` ROS package | 존재 안 함 |
| obstacle_roi_filter 의 `lane_change_started` 참조 | 코멘트만 (실제 구독 X) |

→ **외부 의존 0**. 안전하게 제거 가능.

## 4. 단계별 적용

### Step 1 — global_planning.cpp 콜백 + 함수 제거

1. `on_local_path`, `on_lane_change_started`, `on_lane_return_completed`, `set_active_path_from_local` 4 개 함수 삭제
2. ctor 의 subscription 생성 3 줄 ([:504-512](../../src/planning/src/global_planning.cpp#L504)) 삭제
3. 로깅 ([:673-680](../../src/planning/src/global_planning.cpp#L673)) 삭제

빌드 → 미사용 멤버 / 함수 경고 확인.

### Step 2 — 멤버 변수 + 조건문 제거

4. 멤버 변수 ([:3586-3736](../../src/planning/src/global_planning.cpp#L3586)) 삭제
5. `local_active_` 체크 제거:
   - `if (!local_active_) set_active_path_from_global();` → `set_active_path_from_global();`
   - 단순 `local_active_ = false` 줄 삭제
6. `enable_lane_change_switch_ && lane_change_active_` 체크 제거 (호출 함수 자체 제거 시 자동)

빌드 → 컴파일 통과 확인.

### Step 3 — yaml 정리

7. `config_bfmc.yaml` 에서 4 개 키 삭제
8. `config.yaml` 에서 4 개 키 삭제
9. `obstacle_roi_filter.yaml` 코멘트 갱신

### Step 4 — load_config 의 미사용 키 제거

10. `load_config()` 의 4 개 `load_string` / `load_bool` 호출 ([:760-775](../../src/planning/src/global_planning.cpp#L760)) 삭제

빌드 → 통과 확인.

### Step 5 — PlanningMode::Local case 정리 (선택)

11. `parse_planning_mode()` 의 "local" → ClickNode/Default 로 fallthrough 또는 warning + Default
12. `case PlanningMode::Local: return "local";` 삭제 또는 enum 값 자체 제거 (별도 PR 권장)

→ enum 값 자체 제거는 **이 plan 범위 밖**. case 매핑만 정리.

### Step 6 — 빌드 + 회귀 검증

13. `colcon build --packages-select planning` 통과
14. sim launch → `ros2 node list`, `ros2 topic list` 로 의도된 노드/토픽 정상 확인
15. `/global_path`, `/control_path`, `/in_lane_change_zone` 등 정상 발행 확인
16. 기존 시나리오 (cruise, lane_change via patch, parking 등) 동작 확인

## 5. 회귀 risk

| risk | 완화 |
|---|---|
| `local_active_` 검사 제거가 의도된 거동 변경 야기 | local_active_ 항상 false 였으므로 검사 결과 동일 → 코드 단순화일 뿐 거동 변경 없음 |
| 누락된 외부 publisher 가 발견됨 | grep 으로 검증 완료 (§3). 추가 검증으로 launch 파일도 확인 |
| `enable_lane_change_switch` yaml 값 의존하는 운용 스크립트 존재 | grep 해 둘 가치 있음. 발견 시 yaml 키 보존 또는 deprecation 경고 |
| 다른 yaml (`sim_lane_change.yaml` 의 `local_path:` 블록) 가 다른 노드 참조 | 이 plan 범위 밖. local_path 노드 자체 제거는 별도 plan |

## 6. 단순화 효과 (cleanup 후)

- global_planning.cpp **약 100 줄 제거**
- yaml 8 개 키 제거
- 멤버 변수 11 개 제거
- 콜백 / 함수 4 개 제거
- 후속 connector_zone_plan 의 §4.2 `!local_active_` 가드 불필요 → 단순화
- 미래 코드 리뷰어 / 신규 인원 의 인지 부담 ↓

## 7. 한 줄 요약

`/local_path`, `/lane_change_started`, `/lane_return_completed` 외부 publisher / subscriber 가 없어 **완전 dead code** 인 local_path mode 인프라를 제거 — global_planning.cpp 의 4 개 콜백 / 함수 + 11 개 멤버 변수 + ctor 의 subscription 3 개 + load_config 의 4 개 키 + 2 개 yaml 의 4 개 키 = 약 100 줄 삭제. PlanningMode::Local enum 값 자체 제거는 별도 PR 로 분리. 후속 connector_zone_plan 단순화에 필요한 선행 작업.
