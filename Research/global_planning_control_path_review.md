# global_planning.cpp 분석/리뷰 및 control_path 분리 설계

작성일: 2026-04-20  
대상 파일: `/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp`  
참고 파일: `/home/dongmin/Downloads/global_planning_dm.cpp`

---

## 1. 요청 요약

1. 현재 `global_planning.cpp`에서 `/global_path`와 실제 제어 입력 경로를 분리하고 싶다.
2. 분리된 제어용 토픽은 `/control_path`로 발행하고 싶다.
3. `/control_path`는 전체 경로가 아니라 차량 근처 경로만 발행하고 싶다.
4. `global_planning_dm.cpp`의 구조를 참고해 적용 방법을 먼저 문서로 정리해달라는 요청이다.

---

## 2. 현재 `global_planning.cpp` 정밀 리뷰

### 2.1 현재 토픽/발행 구조

1. 상수로 발행 토픽이 단일 고정이다.
   - `PUBLISH_RATE_HZ=2.0`, `TOPIC_NAME="/global_path"`  
   - 근거: `global_planning.cpp:41-42`
2. path publisher는 하나뿐이다.
   - `path_pub_ = create_publisher<nav_msgs::msg::Path>(TOPIC_NAME, ...)`  
   - 근거: `global_planning.cpp:352`
3. `on_timer()`에서 항상 `selected_path_`를 `/global_path`로 발행한다.
   - 근거: `global_planning.cpp:2733-2773`, 특히 `path_pub_->publish(selected_path_)` (`:2762`)

### 2.2 경로 상태 변수 의미

1. `cached_path_`
   - 글로벌 기준 원본 경로(그래프/CSV 기반) 캐시 역할.
2. `selected_path_`
   - 실제 운용 중 path source(글로벌/로컬/trimmed) 결과.
3. 그러나 현재는 `selected_path_`만 `/global_path`로 발행한다.
   - 결과적으로 `/global_path` 의미가 “지도 기준 전체 글로벌 경로”가 아니라 “현재 제어 적용 경로”로 섞여 있다.

### 2.3 이미 있는 near-성 동작 (부분)

1. `set_active_path_global_trimmed_from_pose()`는 최근접 인덱스부터 tail만 남기는 trim을 수행한다.
   - 근거: `global_planning.cpp:2350-2387`
2. 즉 "전체 경로를 항상 유지"하지는 않지만, 이 결과도 동일하게 `/global_path`로 발행된다.
3. trim은 이벤트성(차선 복귀/parking 전환 등)이고, 매 주기 near-window 슬라이싱은 아니다.

### 2.4 설정/파라미터 측면

1. `load_config()`에 `planning_global_path_topic`, `planning_control_path_topic` 항목이 없다.
   - 근거: `global_planning.cpp:551-591`
2. 발행 주기는 상수 `PUBLISH_RATE_HZ`를 직접 사용한다.
   - 근거: `global_planning.cpp:396`
3. 멤버에도 control path publisher/state가 없다.
   - 근거: `global_planning.cpp:2902-2920`

---

## 3. 핵심 문제점 (우선순위)

### 3.1 High: `/global_path` 의미 혼재

1. 현재 `/global_path`가 reference path와 control path 역할을 동시에 수행한다.
2. lane change/local path/parking trim 상태에 따라 `/global_path` 내용이 바뀌므로, 디버깅/분석 시 “진짜 글로벌 기준선” 추적이 어렵다.

### 3.2 High: 제어가 전체 path를 계속 받아 불필요한 계산 및 분기 위험 증가

1. 제어 노드는 `path_topic` 단일 입력을 사용한다.
   - 근거: `global_control_node.cpp:47,70-72`
2. 기본 설정과 launch도 `/global_path`를 그대로 넣는다.
   - 근거: `config.yaml:181`, `global_follow.launch.py:151`, `bfmc_global_follow.launch.py:146`
3. 경로가 길수록 nearest/target 검색 부담과 분기 점프 리스크가 증가한다.

### 3.3 Medium: path source 전환 반영 지연 가능성

1. 현재 publish loop가 2Hz라 이벤트 직후 최대 0.5s 지연 가능.
2. 차선 변경 시작/복귀 시 즉시 발행 훅이 없다.
   - 근거: `global_planning.cpp:2432-2453` (set만 하고 publish 없음)

### 3.4 Medium: edge/node id 토픽 의미도 분리 필요

1. 현재 `track_path_edge_ids/node_ids`는 `selected_path_` 기준으로 발행된다.
   - 근거: `global_planning.cpp:2764-2772`
2. `/global_path`와 `/control_path`를 분리하면, id 토픽을 어느 path에 맞출지 명확히 정해야 한다.
3. 권장: id 토픽은 global reference (`cached_path_`)와 정렬.

---

## 4. `global_planning_dm.cpp` 비교 분석

### 4.1 이미 구현된 분리 포인트

1. 토픽 분리 상수
   - `DEFAULT_GLOBAL_PATH_TOPIC`, `DEFAULT_CONTROL_PATH_TOPIC`
   - 근거: `global_planning_dm.cpp:41-42`
2. 파라미터 분리
   - `planning_global_path_topic`, `planning_control_path_topic`, `planning_publish_rate_hz`
   - 근거: `global_planning_dm.cpp:329-334`, `576-578`
3. publisher 분리
   - `path_pub_`(global), `control_path_pub_`(control)
   - 근거: `global_planning_dm.cpp:368-371`, `2709-2710`
4. 발행 함수 분리
   - `publish_global_path_snapshot()` / `publish_control_path_snapshot()`
   - 근거: `global_planning_dm.cpp:2466-2533`

### 4.2 near-path 관련 구현상 참고점

1. 참고 파일에는 `debug_near_path`라는 이름의 심볼은 직접 존재하지 않는다.
2. 다만 “근처부터 tail로 trim”하는 핵심은 존재한다.
   - `set_active_path_global_trimmed_from_index()`
   - `set_active_path_global_trimmed_from_pose()`
   - 근거: `global_planning_dm.cpp:1976-2004`, `2154-2167`
3. 즉, 요청하신 “근처 path만”의 베이스 로직은 `nearest index 기반 trim` 패턴으로 가져올 수 있다.

---

## 5. 제안 설계: `/global_path`와 `/control_path` 완전 분리

### 5.1 설계 원칙

1. `/global_path`는 항상 reference path (`cached_path_`)를 발행한다.
2. `/control_path`는 현재 선택된 source(`selected_path_`)를 기반으로 near-window만 발행한다.
3. global pose 잡음에 의해 인덱스가 뒤로 흔들려도 path 연속성이 깨지지 않게 monotonic index를 유지한다.
4. Jetson 환경을 고려해 매 루프 전체 copy를 피하고 제한된 구간만 복사한다.

### 5.2 신규/변경 파라미터 (권장)

1. `planning_global_path_topic` (default: `/global_path`)
2. `planning_control_path_topic` (default: `/control_path`)
3. `planning_publish_rate_hz` (default: 10.0 권장, 최소 2.0 유지 가능)
4. `planning_control_near_enable` (default: true)
5. `planning_control_near_back_points` (default: 20)
6. `planning_control_near_forward_points` (default: 260)
7. `planning_control_near_min_forward_m` (default: 6.0)
8. `planning_control_near_max_points` (default: 400)

참고: `RESAMPLE_DS=0.03` 기준 `forward_points=260`이면 약 7.8m 전방을 커버한다.

### 5.3 제어용 near-path 생성 알고리즘 (권장)

입력:
- source path: `selected_path_`
- pose: `latest_start_pose_`

절차:
1. `selected_path_`가 비었으면 fail.
2. near 기능 off이거나 pose 없음이면 `control_path_ = selected_path_`.
3. nearest index 탐색 (`nearest_path_index_from_pose`) with monotonic lower bound.
4. `start_idx = max(0, nearest_idx - back_points)`.
5. `end_idx = min(N-1, nearest_idx + forward_points)`.
6. `min_forward_m` 미달이면 누적거리 기준으로 `end_idx` 추가 확장.
7. `[start_idx, end_idx]` 구간만 `control_path_`에 복사.
8. edge/node ids는 source ids가 동일 길이일 때 같은 구간으로 슬라이스, 아니면 비움.
9. source path UID가 바뀌면 monotonic index를 리셋.

### 5.4 이벤트 즉시 반영

1. `on_lane_change_started`, `on_lane_return_completed`, `on_local_path`에서 source 전환 시 `publish_control_path_snapshot(true)` 즉시 호출.
2. 이유: 2Hz 주기 지연(최대 0.5s) 제거.
3. 참고 패턴: `global_planning_dm.cpp:2214-2217`, `2292-2294`, `2306-2309`

### 5.5 ID 토픽 정렬 정책

1. `track_path_edge_ids`, `track_path_node_ids`는 global reference (`cached_path_`) 기준 발행으로 고정 권장.
2. 이유: `/global_path`와 인덱스 정합 유지.
3. `/control_path` 전용 id가 필요하면 별도 토픽으로 분리(`control_path_edge_ids`/`control_path_node_ids`)가 안전.

---

## 6. `global_planning.cpp` 구체 수정 포인트

### 6.1 상수/멤버 추가

1. 상수 분리
   - `TOPIC_NAME` 제거 후 global/control topic 기본값 분리.
2. 멤버 추가
   - `control_path_pub_`
   - `global_path_topic_`, `control_path_topic_`, `publish_rate_hz_`
   - `control_path_`, `control_edge_ids_`, `control_node_ids_`
   - uid/hash 및 최근 publish uid 상태
   - near-window 파라미터 및 `control_resume_min_index_`

### 6.2 생성자 변경

1. `declare_parameter()`에 global/control topic, near params 추가.
2. topic 동일값 방지 검증 추가.
3. publisher 2개 생성.
4. timer 주기 `publish_rate_hz_` 사용.

### 6.3 `load_config()` 변경

1. `planning_global_path_topic`, `planning_control_path_topic`, `planning_publish_rate_hz` 로드.
2. near-window 파라미터도 config에서 로드.

### 6.4 함수 구조 재편

1. `publish_global_path_snapshot()` 신설: `cached_path_` 발행.
2. `update_control_path_from_selected()` 신설: near-window 생성.
3. `publish_control_path_snapshot()` 신설: near 결과 발행.
4. `publish_paths_now(force)` 신설.
5. `on_timer()`는 위 함수만 orchestration.

### 6.5 콜백 훅 보강

1. lane-change/parking/source 전환 콜백 후 `publish_control_path_snapshot(true)` 호출.
2. path rebuild 직후(`build_path_cached_safe`, `load_default_path_safe`) global/control UID invalidation.

---

## 7. 연동 파일 영향 (반드시 같이 점검)

### 7.1 control 노드 입력 토픽

1. `global_control_node`는 `path_topic_` 하나를 구독한다.
   - 근거: `global_control_node.cpp:47,70-72`
2. 따라서 실제 제어는 `/control_path`를 보도록 launch/config를 변경해야 분리 효과가 난다.

### 7.2 launch 변경

1. `global_follow.launch.py`
   - `path_topic: "/global_path"` -> `"/control_path"`
   - 근거: `global_follow.launch.py:151`
2. `bfmc_global_follow.launch.py`
   - 동일 변경 필요
   - 근거: `bfmc_global_follow.launch.py:146`

### 7.3 config 변경

1. planning 섹션에 신규 파라미터 추가.
2. control 섹션 `path_topic` 기본값을 `/control_path`로 변경 검토.
   - 현재: `/global_path` (`config.yaml:181`)

---

## 8. 실차 검증 계획 (BFMC/Jetson 기준)

### 8.1 기능 검증

1. RViz에서 `/global_path`는 전체 reference로 고정되는지 확인.
2. `/control_path`는 차량 주변 구간만 이동하며 갱신되는지 확인.
3. lane change 시작/복귀 시 `/control_path` 스위칭이 즉시 반영되는지 확인.

### 8.2 안정성 검증

1. global pose 흔들림 상황에서 `control_path`가 뒤로 점프하지 않는지 확인.
2. 분기/교차 구간에서 `control_path` 연속성 유지 확인.
3. parking enter/exit에서 control path source 전환이 끊기지 않는지 확인.

### 8.3 성능 검증

1. 변경 전후 planning/control CPU 사용률 비교 (`top`, `htop`, `ros2 topic hz`).
2. `/control_path` point 수 평균/최대 기록.
3. 10Hz publish 시 Jetson 지연 증가 여부 확인.

---

## 9. SpecKit 스타일 작업 분해 (코드 변경 전)

### 9.1 `/speckit.specify`에 넣을 요구사항 초안

1. `/global_path`는 reference path만 발행.
2. `/control_path`는 control near-path만 발행.
3. near-path는 연속성 보장(monotonic index) 필수.
4. lane-change/parking 전환 시 즉시 control path 반영.
5. Jetson 성능 조건에서 publish/복사 비용 제한.

### 9.2 `/speckit.plan` 초안

1. 토픽/파라미터 분리.
2. publish 함수 분리 및 UID 기반 중복 발행 억제.
3. near-path 슬라이서 구현 및 콜백 훅 통합.
4. launch/config/control path_topic 연동.
5. 실차 검증 및 파라미터 튜닝.

### 9.3 `/speckit.tasks` 초안

1. `global_planning.cpp` 구조 변경.
2. `config.yaml` 파라미터 확장.
3. `global_follow.launch.py`, `bfmc_global_follow.launch.py` path_topic 변경.
4. 토픽 hz/shape 검증 스크립트 실행.
5. 실차 테스트 체크리스트 수행.

---

## 10. 결론

1. 현재 파일은 `/global_path`와 제어용 path가 섞여 있어, 요청하신 분리가 필요하다.
2. `global_planning_dm.cpp`의 핵심 패턴(토픽 분리, snapshot 발행 분리, nearest 기반 trim)은 직접 적용 가능하다.
3. 추가로 요청하신 “근처 path만 `/control_path` 발행”은 trim을 한 단계 더 발전시켜 near-window 슬라이싱으로 구현하는 것이 맞다.
4. 다음 단계는 본 문서 설계를 기준으로 실제 코드 패치를 적용하는 것이다.

