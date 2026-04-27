---
title: in_lane_change_zone 소유권 재검토 — Bool-only & global_planning 직접 발행 방향
date: 2026-04-27
status: 분석 (실행 전 confirm 필요)
author: claude (jdm0616@naver.com 요청)
관련: EDGE_TRACKER_REMOVAL_PLAN.md (§1.5 PR-1.5), TWO_LAUNCH_OPTIMIZATION.md, TOPIC_FLOW_SIMPLIFICATION.md
---

# in_lane_change_zone 소유권 재검토

## 0. 사용자 가설 (요약)

1. obstacle_roi_filter가 PathTrackingState 에서 실제 사용하는 필드는 `in_lane_change_zone` 하나뿐.
   → PathTrackingState 자체를 끊고 **`/in_lane_change_zone` (Bool) 만 구독**해도 충분.
2. edge_tracker 가 하는 일은 결국 zone 판정 → Bool 발행 한 줄.
   → **global_planning.cpp 가 zone Bool 을 직접 발행**하면 edge_tracker 자체가 사라진다.
3. zone Bool 의 용도가 "차를 보면 정지할지, 무시할지" 판단이라면 **차 정지 판단을 global_planning 으로 옮기는 것**도 검토.

세 방향을 따로 평가한 뒤 최종 권고를 정리.

---

## 1. 현재 상태 (2026-04-27, PR-1 적용 후)

### 1.1 토픽 흐름

```
edge_tracker.py
  ├─ sub: /global_path, /track_path_node_ids, /global_pose
  └─ pub: /path_tracking_state, /in_lane_change_zone (Bool)

global_planning.cpp
  ├─ pub: /global_path, /track_path_node_ids, /control_path
  └─ sub: /global_pose, /in_lane_change_zone (Bool)  ← 자기 derived signal 자기 구독 (self-loop)

obstacle_roi_filter.py
  ├─ sub: /path_tracking_state (PathTrackingState)
  └─ sub: /in_lane_change_zone (Bool)   ← PR-1 SSOT
```

### 1.2 obstacle_roi_filter 의 PathTrackingState 실사용

`obstacle_roi_filter.py` 안에서 PathTrackingState 가 영향을 주는 경로는 두 갈래:

| 필드 | 사용처 | 활성 여부 |
|------|--------|----------|
| `path_index`, `s_on_path`, `distance_to_path` | `_resolve_progress_from_path_state` (L850) → car_blocking_window `progress_car_s`, crosswalk release | **비활성** (`use_path_state_progress: false`) |
| `in_lane_change_zone` | `_path_lane_change_zone_status` → `state.set_path_lane_change_zone` → `_lane_change_trigger_ready` (state_tracker.py L180) | **활성** |

**현재 yaml 기준 PathTrackingState 에서 obstacle_roi_filter 가 실제 소비하는 필드는 `in_lane_change_zone` 하나뿐.**
progress 필드는 `use_path_state_progress=true` 로 켤 때만 의미 있고, 켜진 적 없음. fallback `project_vehicle_to_path` 가 같은 역할 수행 중.

### 1.3 zone Bool 의 효과

`_lane_change_trigger_ready()` (state_tracker.py:180) 가 zone 을 게이트로 삼아 lane-change 트리거를 발동.
즉 zone=true 일 때만 차량 blocking → lane-change patch 가 살아난다. zone=false 면 차 앞에 정지.

**현재 zone 의 단일 소비자는 obstacle_roi_filter 와 global_planning 두 곳뿐**:
- obstacle_roi_filter: lane-change trigger 게이트
- global_planning: `patch_stop_outside_zone_enabled_` (L2677) — patch 활성 조건

global_planning 은 자기가 만든 zone 을 다시 받아 patch 게이트로 사용 → 명백한 self-loop.

---

## 2. 사용자 제안 방향 평가

### 2.1 방향 A — Bool-only (PathTrackingState 구독 제거)

**제안**: obstacle_roi_filter 가 `/path_tracking_state` 구독을 끊고 `/in_lane_change_zone` (Bool) 만 사용.

| 항목 | 평가 |
|------|------|
| 기능 동등성 | ✅ 현재 yaml (`use_path_state_progress=false`) 에서는 PathTrackingState progress 필드 미사용. zone 만 Bool 로 받으면 동일. |
| 코드 단순화 | ✅ `_resolve_progress_from_path_state` 분기 제거 가능. PathTrackingState callback 제거. state.path_index/s_on_path/distance_to_path 필드 제거. ~80~120 LoC 감소 추정. |
| 향후 확장성 | ⚠️ `use_path_state_progress=true` 를 다시 켜야 한다면 progress 필드를 **재공급해야 함**. 단, fallback `project_vehicle_to_path` 가 이미 같은 progress 를 계산하므로 실효적 손실 없음 (정확도 차이는 검증 필요). |
| 위험 | 낮음. progress fallback 이 이미 default. |

**결론**: 합리적. PR-1.5 의 목표 (PathTrackingState SSOT) 와 정반대 방향이지만, **"실제 쓰는 필드만 통신"** 원칙으로 보면 Bool-only 가 더 정직하다.

### 2.2 방향 B — global_planning 이 Bool 을 직접 발행 (edge_tracker 제거)

**제안**: edge_tracker.py 의 zone 판정 로직을 global_planning.cpp 로 이전, `/in_lane_change_zone` 을 global_planning 이 발행.

#### 이전해야 할 로직 (edge_tracker.py L139~234 핵심)

```python
# 입력: /global_path, /track_path_node_ids, /global_pose
# 1) nearest path index (윈도우 + 히스테리시스)
# 2) edge_id = track_path_node_ids[idx]
# 3) in_zone = (edge_id in lane_change_node_id_ranges)
# 4) Publish: PathTrackingState + Bool
```

global_planning.cpp 가 이미 보유한 입력:
- `/global_path` ✓ (자기가 발행, 내부 변수로 보유)
- `/track_path_node_ids` ✓ (자기가 발행)
- `/global_pose` ✓ (`start_pose_sub_` 이미 구독 중, L367)
- `nearest_path_index_from_pose` ✓ (L2326 이미 구현)

→ **추가 입력 0개**. 새로 짜야 할 코드는 zone 윈도우/히스테리시스 + node_id range membership 판정뿐.

| 항목 | 평가 |
|------|------|
| 기능 동등성 | ✅ 입력 동일, 알고리즘 동일하게 옮길 수 있음. 단, edge_tracker 의 heuristic (jump_max, prev_index 윈도우, CHANGING-mode forward-only, reacquire_dist_threshold) 을 정확히 이식해야 함. |
| 지연 단축 | ✅ pose → zone 까지의 hop 이 1 IPC 단축 (edge_tracker callback → publish → ROS 직렬화/역직렬화 → global_planning sub callback 제거). |
| Self-loop 해소 | ✅ global_planning 이 자기 derived 신호를 자기 구독하던 self-loop 자동 소거. 내부 멤버 변수로 직접 접근. |
| CPU | ✅ Python 노드 1개 제거 → idle CPU/메모리 절감. |
| 위험 | ⚠️ heuristic 이식 시 edge case (path replan, jump, 끝점 도달) 동작 동등성 검증 필요. → EDGE_TRACKER_REMOVAL_PLAN.md Phase 0~3 (bag 비교, shadow mode) 가 이 검증 단계. |

**결론**: 방향성 정확. EDGE_TRACKER_REMOVAL_PLAN.md 가 이미 이 길을 설계해 둠. 검증 단계만 빼먹지 않으면 됨.

### 2.3 방향 C — 차 정지 판단 자체를 global_planning 으로 이전

**제안**: zone 의 사용처가 "차를 보고 멈출지" 판단이므로, 그 판단 자체를 global_planning 이 하게 한다.

#### 현재 차 정지 판단 chain

```
detections (/yolo/detections)              ← perception 입력
    │
    ▼
obstacle_roi_filter
  ├─ ROI projection (depth + intrinsic)    ← perception 입력
  ├─ ROI filtering (frustum, distance)
  ├─ class별 분류 (car/pedestrian/...)
  ├─ blocking_reference_path 와 매칭        ← path 입력
  ├─ car_blocking_window 안에 있나?         ← path 입력
  ├─ in_lane_change_zone gate              ← path 입력 (zone)
  └─ → /planning/locked_obstacle_state, /planning/longitudinal_cmd
```

차 정지 판단은 **perception fact (detection + depth + class) ⊗ path fact (window, zone)** 의 곱.

#### global_planning 으로 이전 시 필요한 것

global_planning 이 차 정지 판단까지 하려면 다음을 새로 구독해야 함:

- `/yolo/detections` (10~20Hz, BBox 다수)
- depth/camera_info (정합용)
- `/perception/tracked_objects` (켤 경우)
- ROI projection 코드, distance estimation 코드, class filter, blocking_reference_path 매칭...

→ obstacle_roi_filter 의 **거의 전부를 global_planning 으로 흡수**해야 한다.

| 항목 | 평가 |
|------|------|
| SoC | ❌ path planner 와 perception filter 가 한 노드에. 각자의 변경이 서로를 깨는 강결합. |
| 컴파일 비용 | ❌ global_planning.cpp 는 이미 3500+ LoC. perception 흡수 시 5000+ LoC, 컴파일 시간 2~3배. |
| Jetson 부하 | ❌ Python 으로 하던 ROI/depth 작업을 C++ 로 다시 짜는 것은 무의미한 노력 (현재 GPU 외 부분 bottleneck 아님). |
| 디버깅 | ❌ "왜 차 앞에 안 멈추지?" 가 path 문제인지 detection 문제인지 한 노드 안에서 섞임. |
| 검증 비용 | ❌ obstacle_roi_filter 는 단위 테스트 + bag 검증 자산이 쌓여 있음. 흡수 시 그 자산 일부 폐기. |

**결론**: ❌ **반대.** 사용자의 직관 ("path 관련 판단은 path 주인이") 은 옳지만, "차 정지 판단" 은 path-fact 단독이 아니라 path-fact ⊗ perception-fact 의 곱이다. 곱의 한쪽 (zone) 만 path 주인 (global_planning) 이 공급하고, 다른 쪽 (detection/depth/class) 은 perception 주인 (obstacle_roi_filter) 이 공급해, 곱은 perception 쪽에서 수행하는 현재 구조가 맞다.

방향 C 의 진짜 가치 있는 부분은 **"path-fact 인 zone 은 path 주인이 발행하라"** 인데, 그건 방향 B 가 이미 하고 있다.

---

## 3. 종합 권고

### 3.1 채택: A + B (병행)

| 단계 | 작업 | 효과 |
|------|------|------|
| **B** | edge_tracker 의 zone 로직을 global_planning.cpp 에 이전, global_planning 이 `/in_lane_change_zone` 발행 | edge_tracker.py 제거, self-loop 제거, IPC hop 제거 |
| **A** | obstacle_roi_filter 가 `/path_tracking_state` 구독 끊고 `/in_lane_change_zone` (Bool) 만 사용 | PathTrackingState 토픽 자체 폐기, perception 코드 단순화 |

### 3.2 기각: C

차 정지 판단을 global_planning 으로 이전하는 안은 SoC, 컴파일 비용, 디버깅 측면에서 손해. 현재 구조 유지.

### 3.3 결과 토픽 그래프 (목표)

```
global_planning.cpp
  ├─ 입력: /global_pose
  ├─ 내부: zone 판정 (PathProgressTracker), patch 적용 (in-process)
  └─ 출력: /global_path, /control_path, /track_path_node_ids, /in_lane_change_zone (Bool)
                                                                    │
                                                                    ▼
                                                            obstacle_roi_filter.py
                                                              ├─ 입력: /yolo/detections, depth, /in_lane_change_zone
                                                              └─ 출력: /planning/locked_obstacle_state, /planning/longitudinal_cmd
```

- edge_tracker.py: 제거
- /path_tracking_state: 폐기
- /track_path_node_ids: global_planning 내부 변수화 (외부 소비자 0)
- self-loop: 소멸

---

## 4. 실행 순서 (PR 단위)

EDGE_TRACKER_REMOVAL_PLAN.md 와 정합. 차이점은 PR-1.5 의 방향이 **PathTrackingState SSOT 가 아니라 Bool SSOT** 로 굳어진다는 점.

| PR | 작업 | 위험 | 의존 |
|----|------|------|------|
| **PR-1.5** | obstacle_roi_filter: `/path_tracking_state` 구독/state.path_* 필드/`_resolve_progress_from_path_state` 제거. zone 은 이미 Bool SSOT. | 낮음 | PR-1 완료됨 |
| **Phase 0** | 현재 sim/lab bag 으로 edge_tracker 의 zone 출력 패턴 캡처 (jump, replan, 끝점) | 낮음 | — |
| **Phase 1** | global_planning.cpp 에 `PathProgressTracker` 클래스 추가. heuristic 이식. shadow mode (별도 토픽 `/in_lane_change_zone_shadow`) 발행. | 중간 | PR-1.5, Phase 0 |
| **Phase 2** | bag 재생 + 동등성 비교. 불일치 frame 분석. heuristic tune. | 중간 | Phase 1 |
| **Phase 3** | shadow → primary 전환. global_planning 이 `/in_lane_change_zone` 정식 발행. global_planning 의 `/in_lane_change_zone` 구독 제거 (내부 멤버 직접 사용). | 중간 | Phase 2 |
| **Phase 4** | edge_tracker.py 제거, sim.launch.py 에서 노드 빠짐. | 낮음 | Phase 3 |
| **Phase 5** | `/track_path_node_ids` external publisher → 내부 변수화. PathTrackingState.msg 폐기 또는 유지 (다른 사용처 없으면 폐기). | 낮음 | Phase 4 |

---

## 5. 검증 항목 (실차 기준)

### 5.1 PR-1.5 (Bool-only 전환)

- [ ] sim.launch + bfmc_global_follow 실행, lane-change 구간 진입/이탈 시 `_lane_change_trigger_ready` 가 zone Bool 만으로 정상 토글되는가
- [ ] use_path_state_progress 가 true 였던 적 있는 유닛 테스트가 있다면 fallback `project_vehicle_to_path` 결과와 비교 (없으면 skip)
- [ ] obstacle_roi_filter 로그에 PathTrackingState 관련 callback miss 경고 없음

### 5.2 Phase 3 (zone 발행 주체 교체)

- [ ] 동일 bag 에서 edge_tracker zone 출력 vs global_planning zone 출력의 불일치 frame 비율 < 1%
- [ ] 불일치 frame 이 path replan 직후 1~2 cycle 안에 수렴
- [ ] lane-change 트리거 발동 횟수가 같은 시나리오에서 동일

### 5.3 Phase 4 (edge_tracker 제거)

- [ ] edge_tracker 가 없는 상태로 lab.launch 정상 부팅
- [ ] obstacle_roi_filter 의 zone gate 가 global_planning 발행 Bool 로 정상 동작
- [ ] CPU/메모리: edge_tracker 분 (~Python 노드 1개) 절감 확인

---

## 6. 핵심 메시지

1. 사용자의 통찰 (1, 2) 은 **모두 정확**. PathTrackingState 의 progress 필드는 현재 dead weight 이고, zone 판정 위치는 path 주인 (global_planning) 이 자연스럽다.
2. 사용자의 통찰 (3, 차 정지 판단 이전) 은 **방향성은 옳지만 범위 과다**. zone 은 path-fact 라 옮겨야 하지만, "차 정지" 는 path-fact ⊗ perception-fact 라 perception 쪽에 둬야 한다.
3. 따라서 권고는 **방향 A + B 채택, 방향 C 기각**. EDGE_TRACKER_REMOVAL_PLAN 의 Phase 가 이미 이 길을 깔아 두었으니, PR-1.5 의 방향만 "PathTrackingState SSOT" → "Bool SSOT 유지 + PathTrackingState 폐기" 로 갱신하면 됨.

---

## 7. 다음 액션 (사용자 confirm 필요)

- [ ] EDGE_TRACKER_REMOVAL_PLAN.md §1.5 PR-1.5 를 본 문서 §3.1 / §4 와 정합하도록 갱신 (Bool SSOT 유지, PathTrackingState 구독 제거 방향)
- [ ] 갱신 후 PR-1.5 패치 적용 (obstacle_roi_filter.py + state_tracker.py + config.py 의 PathTrackingState 의존 제거)
- [ ] Phase 0 bag 캡처 시작
