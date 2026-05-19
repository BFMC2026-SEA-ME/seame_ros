# obstacle_roi_filter Python/C++ Gap Notes

작성일: 2026-05-20

## 목적

`total_system_path_sign.launch.py` 와 `total_system_path_sign_cpp.launch.py` 는 같은
`obstacle_roi_filter_path_sign.yaml` 을 사용하지만, 실행체가 다르다.

- Python: `obstacle_roi_filter.py`
- C++: `obstacle_roi_filter_cpp_node`

따라서 `/obstacle_roi/event_xy` 와 표지판 기반 action 차이는 launch 구성보다 두 실행체의 구현 차이를
우선 비교해야 한다. 이 문서는 현재 확인된 차이를 하나씩 수정하기 위한 추적 문서다.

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
- `generic_sign_detection_s_max_m: 1.2`
- `sign_event_s_max_m` 은 yaml 에 없음. 기본값 `0.0`.

## 확인된 차이 요약

| 우선순위 | 영역 | 차이 | 영향 |
| --- | --- | --- | --- |
| P0 | generic sign event | C++ 에만 있던 `sign_event_s_max_m_ > 0.0` gate | ONEWAY/PRIORITY event 미발행. 현재 수정 완료. |
| P0 | event label | Python 과 C++ 의 label 문자열이 다름 | Brain 연동 기준 label 4종 수정 완료. |
| P0 | crosswalk zone event | Python 은 `CROSSWALK` zone rising event 발행, C++ 은 미발행 | 수정 완료. C++ 도 zone rising event 를 발행. |
| P1 | crosswalk sign filter | C++ 은 `crosswalkZoneAccept()` 로 box 필터 적용, Python 은 sign event 후보 생성 단계에서 미적용 | 수정 완료. C++ sign event/action 후보 조건을 Python 과 맞춤. |
| P1 | highway zone fallback | Python 은 highway zone rising/falling 으로 mode 전환, C++ 은 sign hit 중심 | 표지판이 안 잡히거나 gate 타이밍이 다르면 highway mode 차이 발생. |
| P1 | highway enter event gate | Python 은 highway enter event publish 를 enter gate 로 제한, C++ 은 event publish 자체는 제한하지 않음 | C++ 에서 HIGHWAY_ENTER event 가 더 넓게 발행될 수 있음. |
| P1 | pedestrian event label | Python 은 `PEDESTRIAN_ON_CROSSWALK/ROAD`, C++ 은 `PEDESTRIAN` | 수정 완료. Brain 공식 history id 11/12 와 맞춤. |
| P2 | projection | Python 은 segment heading tolerance 적용, C++ 은 nearest segment 기반 | 곡선/교차/병렬 path 에서 path-sign hit 가 달라질 수 있음. |
| P2 | pose sync fallback | Python 은 stamp sync 실패 시 일부 경로에서 latest pose fallback, C++ 도 latest pose fallback | 대체로 유사하지만 세부 fallback 타이밍 검증 필요. |

## 1. Generic Sign Event Gate

대상 class:

- `ONEWAY` class id `0`
- `PRIORITY` class id `8`
- 기타 configured event class 에 포함되지 않는 sign

Python:

- `class_id not in configured_event_ids` 이고 path range 안이면 event 후보 생성.
- range 상한은 `max(generic_sign_detection_s_max_m, sign_event_s_max_m)`.
- 현재 설정에서는 `max(1.2, 0.0) = 1.2`.

C++ 기존:

- 같은 조건에 추가로 `sign_event_s_max_m_ > 0.0` 이 필요했음.
- yaml 에 `sign_event_s_max_m` 이 없어서 기본값 `0.0`.
- 결과적으로 generic sign path 가 항상 false.

상태:

- `48a7d86 obstacle_roi/event_xy 안뜨는 문제 해결` 에서 gate 제거 완료.

검증 필요:

- `total_system_path_sign_cpp.launch.py` 실행 후 ONEWAY/PRIORITY 가 path 기준 `s <= 1.2`, `|d| <= 0.8`
  안에서 `/obstacle_roi/event_xy` 에 발행되는지 확인.

## 2. Event Label 문자열 차이

Python 은 `CUSTOM_CLASS_NAMES` 기반으로 label 을 만든 뒤 일부 class 만 override 한다.
C++ 은 configured class 를 별도 label 로 매핑한다.

현재 차이:

| Class | id | Python label | C++ label | 비고 |
| --- | ---: | --- | --- | --- |
| ONEWAY | 0 | `ONEWAY` | `ONEWAY` | 동일 |
| HIGHWAY_ENTER | 1 | `HIGHWAYENTRANCE` | `HIGHWAY_ENTER` | 다름 |
| STOP | 2 | `STOPSIGN` | `STOP` | 다름 |
| PARK | 4 | `PARK` | `PARK` | 동일 |
| CROSSWALK | 5 | `CROSSWALK` | `CROSSWALK` | 동일 |
| HIGHWAY_EXIT | 7 | `HIGHWAYEXIT` | `HIGHWAY_EXIT` | 다름 |
| PRIORITY | 8 | `PRIORITY` | `PRIORITY` | 동일 |
| PEDESTRIAN | 9 | `PEDESTRIAN_ON_ROAD` or `PEDESTRIAN_ON_CROSSWALK` | `PEDESTRIAN` | 다름 가능 |
| LIGHTS | 11/12/13 | `LIGHTS` | `TRAFFIC_LIGHT` | 다름 |

영향:

- `/obstacle_roi/event_xy` 소비자가 문자열을 기준으로 동작하면 C++ 에서 event 를 받더라도 무시할 수 있다.
- 특히 `STOPSIGN`, `LIGHTS`, `HIGHWAYENTRANCE`, `HIGHWAYEXIT` 는 Python 기준 label 과 맞춰야 한다.

수정 후보:

- C++ `event_hit` label 생성부를 Python label 정책과 맞춘다.
- 가장 작은 수정은 C++ label 매핑만 Python 과 동일하게 바꾸는 것.

상태:

- C++ sign event label 4종 수정 완료.
  - `STOP` -> `STOPSIGN`
  - `TRAFFIC_LIGHT` -> `LIGHTS`
  - `HIGHWAY_ENTER` -> `HIGHWAYENTRANCE`
  - `HIGHWAY_EXIT` -> `HIGHWAYEXIT`
- 이 변경은 `/obstacle_roi/event_xy` payload label 만 바꾸며, sign action hit/state 로직은 변경하지 않는다.

검증 필요:

- `ros2 topic echo /obstacle_roi/event_xy` 로 각 class label 비교.
- downstream monitor/parser 가 어떤 label 을 기대하는지 확인.

## 3. Crosswalk Zone Rising Event

Python:

- `/zone_states` callback 에서 `TUNNEL`, `FOG`, `RAMP`, `CROSSWALK` rising edge 를 모두 처리.
- `CROSSWALK,x,y` 를 `/obstacle_roi/event_xy` 로 발행.

C++:

- `/zone_states` callback 에서 `TUNNEL`, `FOG`, `RAMP` 만 `publishZoneEventOnRise()` 호출.
- `CROSSWALK` 는 event 발행 없이 `crosswalk_active_until_ns_` 만 설정.

영향:

- crosswalk sign detection 과 별개로, crosswalk zone 진입 event 가 C++ 에서는 누락된다.
- 사용자가 본 "Python 은 crosswalk 발행, C++ 은 미발행" 현상에 직접 연결될 수 있다.

수정 후보:

- C++ `onZoneStates()` 에 `publishZoneEventOnRise("CROSSWALK", ...)` 추가.

상태:

- 수정 완료. C++ 도 `CROSSWALK` zone rising edge 를 `/obstacle_roi/event_xy` 로 발행한다.
- zone rising edge 에서 `crosswalk_active_until_ns_` 를 설정하던 C++ 동작은 제거했다.
- longitudinal crosswalk slowdown 은 Python 과 동일하게 현재 `/zone_states.in_crosswalk_zone` 이 active 일 때만 발생한다.

주의:

- Python 은 zone event publish 때 subscriber count 가 0이면 발행하지 않는다.
- C++ `publishZoneEventOnRise()` 는 subscriber count 확인 없이 publisher 와 pose 만 확인한다.
- 이 차이를 맞출지 여부는 별도 결정.

## 4. Crosswalk Sign Detection Filter

Python path-sign mode:

- `class_id in crosswalk_ids`
- `in_sign_path_range(... crosswalk_sign_detection_s_max_m, sign_detection_d_half_m)`
- hit 이면 `crosswalk_hit=True`, event 후보 생성.
- `crosswalk_zone_boxes` 로 sign event 후보를 직접 필터하지 않는다.

C++ path-sign mode:

- Python 과 같은 path range 조건에 더해 `crosswalkZoneAccept(det, pose_for_det)` 필요.
- `crosswalk_zone_boxes` 가 비어 있으면 true.
- 현재 path-sign yaml 은 `crosswalk_zone_boxes` 가 설정되어 있으므로, detection map 좌표가 box 밖이면 false.

영향:

- 같은 crosswalk sign detection 이 Python 에서는 event/action 후보가 되지만 C++ 에서는 무시될 수 있다.
- 특히 detection 중심점이 box 경계 밖으로 잡히거나 pose/projection 오차가 있으면 C++ 만 실패한다.

수정 후보:

1. Python 과 동일하게 C++ crosswalk sign detection 에서 `crosswalkZoneAccept()` 제거.
2. action 은 zone 기준으로 제한하고 event 는 발행하도록 분리.
3. box filter 를 유지하되 Python 에도 같은 필터를 명시적으로 추가.

권장 검토:

- 기존 설계 문서에는 crosswalk action source of truth 를 `/zone_states.in_crosswalk_zone` 으로 두려는 방향이 있다.
- 따라서 event visibility 와 action slowdown 을 분리하는 방향이 가장 일관적이다.

현재 상태:

- C++ 의 crosswalk sign hit 는 event context/pedestrian label 구분에는 사용하지만, longitudinal slowdown 조건에는 사용하지 않는다.
- C++ 의 sign hit 조건에서 `crosswalkZoneAccept()` 를 제거해 Python 과 동일하게 path/rect gate 만 사용한다.

## 5. Highway Mode 전환 차이

Python:

- `HIGHWAYENTRANCE` sign hit 는 `in_highway_enter_gate_zone` 이 valid+true 일 때만 mode on.
- 별도로 highway zone rising edge 도 mode on fallback 으로 사용.
- highway zone falling edge 는 mode off fallback 으로 사용.
- mode 전환 시 mission event code `3` 또는 `4` 를 짧게 유지한다.

C++:

- `HIGHWAY_ENTER` sign hit 와 `highwayEnterGateActive()` 가 true 일 때 mode on.
- `HIGHWAY_EXIT` sign hit 때 mode off.
- 현재 확인 범위에서는 highway zone rising/falling fallback 이 없음.
- mission event hold code 와 동일한 구조도 확인되지 않음.

영향:

- sign detection 이 흔들리거나 zone 기반 진입/이탈을 기대하는 구간에서 Python/C++ highway mode 가 달라질 수 있다.
- C++ 에서는 highway zone 만으로 mode 가 바뀌지 않을 수 있다.

수정 후보:

- C++ 에도 Python 의 highway zone rising/falling fallback 을 추가.
- mission event code publish/selection 이 현재 전체 시스템에서 필요한지 확인 후 반영.

## 6. Highway Enter Event Gate 차이

Python event publish:

- `HIGHWAYENTRANCE` event 후보가 있어도 `in_highway_enter_gate_zone` 이 valid+true 가 아니면 publish 하지 않는다.

C++ event publish:

- `HIGHWAY_ENTER` hit 이면 event 후보 생성.
- publish 단계에서 enter gate 로 다시 막지 않는다.

영향:

- C++ 이 Python 보다 HIGHWAY_ENTER event 를 더 넓게 발행할 수 있다.
- action 은 C++ 도 gate 를 보지만 event stream 은 다르다.

수정 후보:

- C++ `publishEvents()` 또는 event 후보 생성 단계에서 highway enter gate 를 적용.
- label 정책 수정과 같이 처리하는 것이 좋다.

## 7. Stop Sign

Detection/action:

- path-sign mode 에서는 둘 다 `stop_sign_detection_s_max_m`, `sign_detection_d_half_m` 기반으로 hit 판단.
- stopline mode 가 켜져 있으면 sign hit 는 pending slowdown 을 만들고 실제 stop 은 `/stopline_points_base` 로 결정.
- 현재 yaml 은 `stop_sign_use_stopline_stop: true`.

차이:

- event label 이 Python `STOPSIGN`, C++ `STOP`.
- action 자체는 큰 차이가 없어 보이나 stopline callback/hold 세부는 별도 동작 테스트 필요.

수정 후보:

- 우선 label 을 Python 과 맞춘다.

## 8. Traffic Light

Detection/action:

- path-sign mode 에서는 둘 다 `lights_class_ids: [11, 12, 13]` 를 사용.
- 가장 가까운 light class 를 고르고, red/yellow/green class id 로 stop/slowdown/release 판단.
- 현재 yaml 은 `traffic_light_use_stopline_stop: true`.

차이:

- event label 이 Python `LIGHTS`, C++ `TRAFFIC_LIGHT`.
- Python 은 event publish 시 RED/YELLOW/GREEN 모두 `LIGHTS` 로 override.
- C++ 은 모두 `TRAFFIC_LIGHT`.

수정 후보:

- C++ label 을 `LIGHTS` 로 맞춘다.

## 9. Parking Sign

Detection/action:

- 둘 다 `park_class_ids: [4]`.
- 현재 yaml 에서 `parking_sign_zone_boxes: ""` 이므로 zone box filter 는 비활성.
- `/parking/sign` one-shot publish 구조는 양쪽 모두 있음.

차이:

- 큰 차이는 현재 설정에서는 낮음.
- 단, `parking_sign_zone_boxes` 를 설정하면 Python 은 event publish 단계와 park result filter 에서 처리하고,
  C++ 은 detection hit 단계에서 `parkSignZoneAccept()` 를 적용한다.

수정 후보:

- 현재는 낮은 우선순위.
- box 설정을 사용할 계획이면 Python/C++ 필터 적용 위치를 맞출지 결정.

## 10. Pedestrian Event Label

Brain/server 공식 history mapping:

- `PEDESTRIAN_ON_CROSSWALK`: `11`
- `PEDESTRIAN_ON_ROAD`: `12`

Python:

- `class_id == 9` event 를 발행할 때 `self.state.state.crosswalk_active` 기준으로
  `PEDESTRIAN_ON_CROSSWALK` 또는 `PEDESTRIAN_ON_ROAD` 로 변환한다.

C++ 기존:

- `className(9)` fallback 으로 `PEDESTRIAN` 을 발행했다.
- Brain 공식 mapping 에 없는 label 이므로 dashboard/server history 에서 Python 과 달라질 수 있었다.

상태:

- 수정 완료.
- C++ event label 생성부를 Python/Brain 기준으로 맞췄다.
- path-stop/pedestrian 인식 조건과 `REASON_PEDESTRIAN` STOP 동작은 변경하지 않았다.

## 11. Projection 차이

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

- C++ projection 에도 heading tolerance 를 추가.
- 단, 영향 범위가 넓으므로 label/event 누락 수정 후 별도 검증한다.

## 제안 수정 순서

1. ~~C++ event label 을 Python 과 동일하게 맞춘다.~~ 완료.
2. ~~C++ crosswalk zone rising event 를 추가한다.~~ 완료.
3. ~~C++ crosswalk sign 의 `crosswalkZoneAccept()` 적용 위치를 결정한다.~~ Python 과 동일하게 제거 완료.
4. ~~C++ pedestrian event label 을 Brain 공식 history id 11/12 기준으로 맞춘다.~~ 완료.
5. C++ highway zone rising/falling fallback 을 Python 과 맞춘다.
6. C++ highway enter event publish gate 를 Python 과 맞춘다.
7. projection heading tolerance 차이는 마지막에 별도 테스트와 함께 수정한다.

## 검증 체크리스트

각 수정 후 같은 bag 또는 같은 시뮬레이션 구간에서 비교한다.

- `/obstacle_roi/event_xy`
  - ONEWAY
  - PRIORITY
  - CROSSWALK
  - STOPSIGN
  - LIGHTS
  - HIGHWAYENTRANCE
  - HIGHWAYEXIT
  - PARK
- `/planning/longitudinal_cmd`
  - stop sign slowdown/stop
  - traffic light slowdown/stop/release
  - crosswalk slowdown
  - highway profile
- `/parking/sign`
  - parking sign one-shot
- `/zone_states`
  - crosswalk zone rising
  - highway zone rising/falling
  - highway enter gate

## 아직 미확인인 항목

- downstream 이 `/obstacle_roi/event_xy` 의 label 을 정확히 어떤 문자열로 기대하는지.
- C++ projection 차이가 실제 주행 맵에서 얼마나 자주 영향을 주는지.
- crosswalk sign event 를 zone box 로 제한해야 하는지, action 만 zone 으로 제한해야 하는지.
- mission event code `3/4` 가 현재 total system 에서 사용되는지.
