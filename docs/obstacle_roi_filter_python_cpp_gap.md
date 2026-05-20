# obstacle_roi_filter Python/C++ Remaining Gaps

작성일: 2026-05-20

## 목적

`total_system_path_sign.launch.py` 와 `total_system_path_sign_cpp.launch.py` 는 같은
`obstacle_roi_filter_path_sign.yaml` 을 사용하지만, 실행체가 다르다.

- Python: `obstacle_roi_filter.py`
- C++: `obstacle_roi_filter_cpp_node`

이 문서는 이미 해결한 차이는 제외하고, 아직 남은 Python/C++ 동작 차이만 추적한다.

## 기준 플로우

공통 입력:

- `/yolo/detections`
- `/global_pose`
- `/control_path`
- `/zone_states`
- `src/perception_2/params/obstacle_roi_filter_path_sign.yaml`

공통 주요 설정:

- `use_path_roi: true`
- `use_path_sign_roi: true`
- `publish_detection_event_topic: true`
- `detection_event_topic: /obstacle_roi/event_xy`

## 남은 차이 요약

| 우선순위 | 영역 | 차이 | 영향 |
| --- | --- | --- | --- |
| P1 | highway zone fallback | Python 은 highway zone rising/falling 으로 mode 전환, C++ 은 sign hit 중심 | 표지판 감지가 흔들리거나 zone 기반 진입/이탈을 기대하는 구간에서 highway mode 차이 가능 |
| P1 | highway enter event gate | Python 은 `HIGHWAYENTRANCE` event publish 를 enter gate 로 제한, C++ 은 event publish 자체는 제한하지 않음 | C++ 에서 highway enter event 가 Python 보다 넓게 발행될 수 있음 |
| P2 | projection | Python 은 segment heading tolerance 적용, C++ 은 nearest segment 기반 | 곡선/교차/병렬 path 에서 path-sign hit 차이 가능 |
| P2 | pose sync fallback | Python/C++ 모두 timestamp pose sync 후 latest pose fallback 경로가 있지만 세부 타이밍이 다름 | detection stamp 와 pose mismatch 상황에서 projection 차이 가능 |
| P3 | parking sign zone filter | `parking_sign_zone_boxes` 설정 시 Python 과 C++ 의 filter 적용 위치가 다름 | 현재 path-sign yaml 에서는 빈 값이라 영향 낮음 |

## 1. Highway Mode 전환 차이

Python:

- `HIGHWAYENTRANCE` sign hit 는 `in_highway_enter_gate_zone` 이 valid+true 일 때만 mode on.
- 별도로 highway zone rising edge 도 mode on fallback 으로 사용.
- highway zone falling edge 는 mode off fallback 으로 사용.
- mode 전환 시 mission event code `3` 또는 `4` 를 짧게 유지한다.

C++:

- `HIGHWAYENTRANCE` sign hit 와 `highwayEnterGateActive()` 가 true 일 때 mode on.
- `HIGHWAYEXIT` sign hit 때 mode off.
- 현재 확인 범위에서는 highway zone rising/falling fallback 이 없다.
- mission event hold code 와 동일한 구조도 확인되지 않았다.

영향:

- sign detection 이 흔들리거나 zone 기반 진입/이탈을 기대하는 구간에서 Python/C++ highway mode 가 달라질 수 있다.
- C++ 에서는 highway zone 만으로 mode 가 바뀌지 않을 수 있다.

수정 후보:

- C++ 에도 Python 의 highway zone rising/falling fallback 을 추가한다.
- mission event code publish/selection 이 현재 total system 에서 필요한지 확인 후 반영한다.

## 2. Highway Enter Event Gate 차이

Python event publish:

- `HIGHWAYENTRANCE` event 후보가 있어도 `in_highway_enter_gate_zone` 이 valid+true 가 아니면 publish 하지 않는다.

C++ event publish:

- `HIGHWAYENTRANCE` hit 이면 event 후보를 생성한다.
- publish 단계에서 enter gate 로 다시 막지 않는다.

영향:

- C++ 이 Python 보다 `HIGHWAYENTRANCE` event 를 더 넓게 발행할 수 있다.
- action 은 C++ 도 gate 를 보지만 event stream 은 다르다.

수정 후보:

- C++ `publishEvents()` 또는 event 후보 생성 단계에서 highway enter gate 를 적용한다.

## 3. Projection 차이

Python:

- `project_point_to_sd()` 에서 `ref_yaw` 와 `heading_tol_rad` 로 path segment heading 을 필터한다.
- ego projection 에도 strict path order/backtrack/advance 제한을 적용한다.

C++:

- `projectPointOnPath()` 는 seed/window 안에서 가장 가까운 segment 를 선택한다.
- segment heading tolerance 필터가 없다.
- strict order 제한은 ego projection 쪽에는 있으나 detection projection은 Python 과 완전히 동일하다고 보기 어렵다.

영향:

- 곡선, 교차, 인접 경로, 되돌아오는 path 구간에서 sign 의 `s/d` projection 이 달라질 수 있다.
- 이 차이는 모든 path-sign class 에 영향을 줄 수 있으므로 수정 전 테스트가 필요하다.

수정 후보:

- C++ projection 에도 heading tolerance 를 추가한다.
- 영향 범위가 넓으므로 highway/event 차이 정리 후 별도 테스트와 함께 수정한다.

## 4. Pose Sync Fallback 차이

Python:

- detection timestamp 에 맞는 pose 를 찾고, sync miss 상황에서 일부 경로는 latest pose fallback 을 사용한다.
- sync miss 로그와 projection input fallback 경로가 Python 쪽에 더 세분화되어 있다.

C++:

- detection timestamp 에 가장 가까운 pose 를 찾고 tolerance 밖이면 latest pose 를 사용한다.

영향:

- timestamp mismatch 가 큰 상황에서 Python/C++ projection 기준 pose 가 달라질 수 있다.
- path-sign event 위치와 hit 판정이 달라질 수 있다.

수정 후보:

- 실제 bag/sim 에서 pose sync miss 빈도를 먼저 확인한다.
- 필요하면 Python 의 fallback 정책과 C++ `resolvePoseForStamp()` 정책을 맞춘다.

## 5. Parking Sign Zone Filter 적용 위치

Python:

- `parking_sign_zone_boxes` 가 설정되면 park result/event publish 단계에서 filter 를 적용한다.

C++:

- `parkSignZoneAccept()` 를 detection hit 단계에서 적용한다.

현재 영향:

- `obstacle_roi_filter_path_sign.yaml` 에서는 `parking_sign_zone_boxes: ""` 이라 현재 영향은 낮다.

수정 후보:

- parking sign zone box 를 사용할 계획이 생기면 Python/C++ filter 적용 위치를 맞춘다.

## 검증 체크리스트

남은 항목 수정 시 같은 bag 또는 같은 시뮬레이션 구간에서 비교한다.

- `/obstacle_roi/event_xy`
  - `HIGHWAYENTRANCE`
  - `HIGHWAYEXIT`
  - event 발행 위치와 발행 횟수
- `/planning/longitudinal_cmd`
  - highway profile 진입/이탈
- `/zone_states`
  - `in_highway_zone`
  - `in_highway_enter_gate_zone`
- path projection debug
  - ego segment
  - sign `s/d`
  - projection fallback 여부

## 현재 해결 완료된 항목

아래 항목은 문서 본문에서 제거했다.

- generic sign event gate (`ONEWAY`, `PRIORITY`)
- Brain 기준 event label (`STOPSIGN`, `LIGHTS`, `HIGHWAYENTRANCE`, `HIGHWAYEXIT`)
- crosswalk zone rising event
- crosswalk sign filter 차이
- crosswalk sign 인지와 감속 동작 분리
- pedestrian event label (`PEDESTRIAN_ON_CROSSWALK`, `PEDESTRIAN_ON_ROAD`)
