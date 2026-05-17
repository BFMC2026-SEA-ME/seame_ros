# YOLO Class ID 재매핑 + 신호등 HSV 제거 — 상세 계획

> 이 작업은 **다른 모든 후속 작업 (event range / crosswalk action) 보다 우선**.
> 새 YOLO 모델이 class id / 이름이 바뀌었고, 신호등을 RED/YELLOW/GREEN 으로 직접 분류하므로 perception 의 HSV 후처리가 더 이상 필요 없다.
> 본 문서는 **코드 수정 전** 단계 — 변경 지점, 의사결정 필요 사항, 검증 순서를 모두 정리.

---

## 0. 변경 요약 한 줄

> YOLO output class id / 이름 매핑을 신모델 기준으로 재정렬하고, 9 번 `LIGHTS` 단일 클래스 + HSV 후처리 파이프라인을 **3 분할 (RED_LIGHT=11, YELLOW_LIGHT=12, GREEN_LIGHT=13)** 로 대체. `BLOCK` 클래스 폐지. `PEDESTRIAN` / `CAR` id 가 11/12 → 9/10 으로 이동.

---

## 0.1 확정 결정 (2026-05-18)

- **§3**: **옵션 A** — `new_obj_detect_lane.cpp` 의 HSV 색 분류 및 `publish_traffic_color` 파이프라인 통째 삭제.
- **§4**: **현 단계는 옵션 Z (외부 피드만), 후속에서 옵션 X 로 이행 예정.**
  - `traffic_light_selector.py` 및 `_traffic_color_cb` / `/traffic_color_nearest` 경로 **파일/코드 모두 보존**.
  - **commit 4 (camera class_id → state.traffic_light_color override) 는 보류** — 사용자 요청으로 이번 PR 에서 제외.
  - 현재 색 결정 경로: 외부 `/traffic_color_nearest` (selector) → `_traffic_color_cb` → `state.traffic_light_color`. camera detection 은 `traffic_light_hit` (event 발행) 까지만 기여.
  - **알려진 한계**: 외부 피드 미수신 시 색이 unknown 으로 남아 신호등 stop 미동작. 후속에서 camera-우선 override 추가 예정.
- **§5**: **옵션 i** — path s 기준 가장 가까운 신호등 detection 의 class_id 채택.
- **§6**: BLOCK 폐지, 라벨만 삭제.
- **`main_camera_tl.launch.py`**: 파일 유지. 단 `publish_traffic_color` override 제거 (해당 파라미터/topic 자체가 사라지므로). HSV 가 없어진 후로 이 launch 의 고유 의의는 사실상 사라지지만, 사용자가 직접 후속 청소 결정.

→ Commit 6 (외부 피드 처리) 는 **§4 결정에 따라 단순화**: traffic_light_selector / `/traffic_color_nearest` / `_traffic_color_cb` 는 **건드리지 않음**. Commit 5 (HSV 삭제) 만 신호등 흐름에 영향. obstacle_roi_filter 는 두 소스 (외부 JSON Int32, camera class_id) 를 모두 받아 fresh 한 것을 우선.

---

## 1. Class ID 매핑 표

| Old ID | Old Name | New ID | New Name | 비고 |
|---|---|---|---|---|
| 0 | ONEWAY | 0 | ONEWAY | 동일 |
| 1 | HIGHWAYENTRANCE | 1 | HIGHWAYENTRANCE | 동일 |
| 2 | STOPSIGN | 2 | STOPSIGN | 동일 |
| 3 | ROUNDABOUT | 3 | ROUNDABOUT | 동일 |
| 4 | PARK | 4 | PARK | 동일 |
| 5 | CROSSWALK | 5 | CROSSWALK | 동일 |
| 6 | NOENTRY | 6 | NOENTRY | 동일 |
| 7 | HIGHWAYEXIT | 7 | HIGHWAYEXIT | 동일 |
| 8 | PRIORITY | 8 | PRIORITY | 동일 |
| **9** | **LIGHTS** | **(삭제)** | — | RED/YELLOW/GREEN 3 분할로 대체 |
| **10** | **BLOCK** | **(삭제)** | — | 신모델에서 폐지 |
| **11** | **PEDESTRIAN** | **9** | **PEDESTRIAN** | id 변경 |
| **12** | **CAR** | **10** | **CAR** | id 변경 |
| (신규) | — | **11** | **RED_LIGHT** | LIGHTS 분할 |
| (신규) | — | **12** | **YELLOW_LIGHT** | LIGHTS 분할 |
| (신규) | — | **13** | **GREEN_LIGHT** | LIGHTS 분할 |

**핵심 충돌점:**
- 옛 `CAR=12` 와 신 `YELLOW_LIGHT=12` 가 같은 id → 코드/yaml 어디든 `class_id == 12` 또는 `[12]` 가 남아 있으면 신호등을 차로 오인. **모두 추적해서 교체 필수.**
- 옛 `PEDESTRIAN=11` 과 신 `RED_LIGHT=11` 도 동일 충돌.

---

## 2. 영향 받는 파일 전수 조사

### 2.1 Python — `obstacle_roi_filter` 패키지

| 파일 | 위치 | 현재 값 | 변경 |
|---|---|---|---|
| `obstacle_roi_filter.py:70-84` | `CUSTOM_CLASS_NAMES` 리스트 | 13개 (LIGHTS, BLOCK 포함) | 14개 신모델 이름으로 교체 |
| `obstacle_roi_filter.py:1289-1311` | `_traffic_color_cb()` (Int32 from `/traffic_color_nearest`) | 외부 입력 의존 | **§4 결정 사항에 따라 보존/제거** |
| `obstacle_roi_filter/state_tracker.py:211` | `set_traffic_light_color(color)` | 정수 -1/0/1/2 | 보존 (호환). 입력 소스만 §4 에서 결정 |
| `obstacle_roi_filter/config.py:147` | `lights_class_ids: [9]` 기본값 | 단일 | `[11, 12, 13]` |
| `obstacle_roi_filter/config.py:146` | `lane_change_class_ids: [12]` 기본값 | CAR=12 | `[10]` (CAR=10) |
| `obstacle_roi_filter/config.py:148~152` | `stop/highway_enter/highway_exit/crosswalk_class_ids` | id 동일 | 변경 없음 |
| `obstacle_roi_filter/config.py:153` | `path_stop_class_ids: [11]` 기본값 | PEDESTRIAN=11 | `[9]` (PEDESTRIAN=9) |
| `obstacle_roi_filter/config.py:154` | `park_class_ids: [4]` | 동일 | 변경 없음 |
| `obstacle_roi_filter/config.py:?` | `car_class_id: 12` 기본값 | CAR=12 | `10` |
| `obstacle_roi_filter/config.py:?` | `tracked_car_class_id: 12` 기본값 | CAR=12 | `10` |
| `obstacle_roi_filter/config.py:246` | `traffic_light_stop_colors: [0, 1]` (red/yellow) | enum 0/1/2 기반 | §4 결정에 따라 유지 또는 `traffic_light_stop_class_ids: [11, 12]` 로 대체 |

### 2.2 Python — `traffic_light_selector.py`

| 파일 | 위치 | 현재 | 변경 |
|---|---|---|---|
| `traffic_light_selector.py:16-20` | `STATE_TO_COLOR = {"red":0,"yellow":1,"green":2}` | 외부 JSON `/traffic_color` (String) 파싱 | §4 결정. 외부 JSON 피드 유지하면 그대로, 폐기하면 노드 자체 삭제 |
| `traffic_light_selector.py:54-56` | `/traffic_color_nearest` Int32 publish | obstacle_roi_filter 의 `_traffic_color_cb` 입력 | 동일 |

### 2.3 Python — `perception/scripts/dl3_status_monitor.py`

| 위치 | 현재 | 변경 |
|---|---|---|
| `dl3_status_monitor.py:206-207` | `/traffic_color`, `/traffic_color_nearest` 구독 | §4 결정에 따라 유지/제거 |
| `dl3_status_monitor.py:748` | `_traffic_color_text(color)` | enum 매핑. §4 결정 영향 |

### 2.4 C++ — `perception_2`

| 파일 | 위치 | 현재 | 변경 |
|---|---|---|---|
| `include/perception_2/yolo_fusion_config.hpp:78` | `int traffic_light_class_id{9};` | 단일 | §3 (HSV 제거) 에 따라 필드 자체 제거 또는 deprecated |
| `src/yolo_fusion_config.cpp:177-178` | `declare_parameter("traffic_light_class_id", 9)` | 동일 | 동일 |
| `src/new_obj_detect_lane.cpp:88-180` | `TrafficLightColor` enum + `classify_light_color()` HSV 함수 | HSV 분류 코어 | **§3 결정: 제거 또는 dead code 화** |
| `src/new_obj_detect_lane.cpp:260-263` | `traffic_color_pub_` 생성 (publish_traffic_color 일 때) | HSV 결과 publish | §3 결정에 따라 제거 |
| `src/new_obj_detect_lane.cpp:506-512` | `wants_traffic_color` 분기 | HSV 사용 여부 게이트 | §3 결정에 따라 제거 |
| `src/new_obj_detect_lane.cpp:872-884` | marker color: `det.class_id == 12` → 초록 (CAR), `== 0` → 빨강 | hardcoded 12 = CAR | `12` → **`10`** (CAR). YELLOW_LIGHT 와 충돌하므로 즉시 교체 |
| `src/new_obj_detect_lane.cpp:890-960` | LIGHTS 대표 선택 + HSV 분류 + publish 루프 | 통째 HSV 후처리 | **§3 결정: 통째 삭제** |
| `src/new_obj_detect_lane.cpp:1014` | `traffic_color_pub_` 멤버 | publisher | §3 결정에 따라 제거 |
| `src/tracking_node.cpp:61, 259` | `car_class_id_{12}` 기본값 | CAR=12 | `10` (yaml override 있으면 yaml 만 바꿔도 동작은 하지만, 안전상 기본값도 변경) |
| `src/obstacle_roi_filter_cpp_node.cpp:320` | `lights_class_ids_ = {9}` 기본값 | 단일 | `{11, 12, 13}` |
| `src/obstacle_roi_filter_cpp_node.cpp:327` | `traffic_light_stop_colors_ = {0, 1}` 기본값 | enum 기반 | §4 결정에 따라 유지 또는 `traffic_light_stop_class_ids` 로 교체 |
| `src/obstacle_roi_filter_cpp_node.cpp:329, 1766` | `car_class_id_ = 12` 기본값 | CAR=12 | `10` |
| `src/obstacle_roi_filter_cpp_node.cpp:904` | `lights_stop_enabled_ && traffic_light_stop_colors_.count(latest_traffic_color_)` | enum 비교 | §4 결정 영향 |

### 2.5 YAML — `perception_2/params`

| 파일 | line | 현재 | 변경 |
|---|---|---|---|
| `obstacle_roi_filter.yaml:139` | `lane_change_class_ids: [12]` | CAR=12 | `[10]` |
| `obstacle_roi_filter.yaml:140` | `lights_class_ids: [9]` | LIGHTS=9 | `[11, 12, 13]` |
| `obstacle_roi_filter.yaml:141` | `stop_class_ids: [2]` | 동일 | 변경 없음 |
| `obstacle_roi_filter.yaml:142` | `highway_enter_class_ids: [1]` | 동일 | 변경 없음 |
| `obstacle_roi_filter.yaml:143` | `highway_exit_class_ids: [7]` | 동일 | 변경 없음 |
| `obstacle_roi_filter.yaml:144` | `crosswalk_class_ids: [5]` | 동일 | 변경 없음 |
| `obstacle_roi_filter.yaml:145` | `path_stop_class_ids: [11]` | PEDESTRIAN=11 | `[9]` |
| `obstacle_roi_filter.yaml:146` | `park_class_ids: [4]` | 동일 | 변경 없음 |
| `obstacle_roi_filter.yaml:149` | `car_class_id: 12` | CAR=12 | `10` |
| `obstacle_roi_filter.yaml:193` | `traffic_light_stop_colors: [0, 1]` | enum red/yellow | §4 결정 |
| `obstacle_roi_filter.yaml:224` | `tracked_car_class_id: 12` | CAR=12 | `10` |
| `obstacle_roi_filter_sim.yaml` | 위와 동일 라인들 | 동일 | 동일 매핑 |
| `obstacle_roi_filter_path_sign.yaml` | 위와 동일 라인들 (124-131, 134, 169, 195) | 동일 | 동일 매핑 |
| `yolo_fusion.yaml:67-72` | `publish_traffic_color`, `traffic_color_topic`, `traffic_light_class_id: 9`, `traffic_color_*` | HSV 파이프라인 설정 | **§3 결정에 따라 모두 제거 또는 publish_traffic_color: false 강제** |
| `yolo_fusion _sim.yaml:65-72` | 동일 | 동일 | 동일 |
| `tracking_sim.yaml:20-21` | `# CAR-specific (class_id = 12)`, `car.class_id: 12` | CAR=12 | `10`, 주석도 갱신 |

### 2.6 Launch — `seame_ros/launch`

| 파일 | 영향 |
|---|---|
| `main.launch.py` | traffic_light_selector 구동, `/traffic_color` (외부) → `/traffic_color_nearest` 흐름. §4 결정에 따라 그대로 / 단순화 |
| `main_path_sign.launch.py` | main 포함 — 자동 반영 |
| `main_camera_tl.launch.py` | obj_detect 의 `publish_traffic_color: true` 활성화 + selector 미사용. **§3 결정으로 통째 폐기 검토** (HSV 가 없어지면 이 launch 의 존재 의의도 사라짐) |
| `total_system.launch.py` | main 과 동일 패턴 (수정 금지) → **이 작업은 예외 (호환 깨짐이 불가피, 신모델로 옮기는 변경이므로)** |
| `total_system_path_sign.launch.py` | total_system 포함 — 자동 반영 |

---

## 3. 의사결정 #1 — 신호등 색을 어디서 결정할 것인가

### 3.1 옵션

**옵션 A (권장): YOLO class_id 그 자체가 색.**
- RED_LIGHT(11)/YELLOW_LIGHT(12)/GREEN_LIGHT(13) detection 이 path s 게이트 통과하면 즉시 `traffic_light_color` state 결정.
- HSV (`new_obj_detect_lane.cpp` 의 분류 함수, `publish_traffic_color`, `/traffic_color_perception`) 전부 **제거**.
- 외부 JSON 피드 (`traffic_light_selector` / `/traffic_color`) 는 §4 에서 따로 결정.
- **장점**: 단일 진실 소스, 코드 단순, 모델이 색 직접 분류하므로 가장 정확.
- **단점**: 외부 신호등 인프라 (competition signal feed) 와 분리됨. 카메라가 신호등을 못 보면 색 모름.

**옵션 B: HSV 코드는 남기고 dead-code (publish_traffic_color=false 만 강제).**
- 코드 변경 최소화, 추후 롤백 쉬움.
- 신호등 색은 옵션 A 대로 class_id 에서 결정.
- **단점**: 죽은 분기 잔존, marker color 분기에서 `class_id==12` (CAR 가정) 같은 잠재 버그 청소가 어려움.

**옵션 C: HSV 와 class_id 둘 다 받아서 voting.**
- 가장 안전하지만 가장 복잡. 이번 PR 범위 밖.

### 3.2 추천

→ **옵션 A**. 사용자가 "따로 hsv 값 조절을 통한 publish가 이제는 필요하지 않다" 명시. 단, 외부 JSON 피드 호환은 §4 에서 별도 결정.

### 3.3 옵션 A 적용 시 신호등 색 결정 흐름

```
YOLO detection (class_id ∈ {11, 12, 13}) + path sign gate 통과
                ↓
     evaluator.py: traffic_light_hit = True
                   detected_light_color = id_to_color(class_id)
                            ↓
            state_tracker.set_traffic_light_color(detected_light_color)
                            ↓
        traffic_light_stop_active = lights_stop_enabled
                                    AND traffic_light_hit
                                    AND color ∈ stop_colors (또는 class_id ∈ stop_class_ids)
```

매핑 함수:
```python
def class_id_to_light_color(cid: int) -> int:
    # -1 unknown, 0 red, 1 yellow, 2 green (기존 enum 호환).
    if cid == 11: return 0
    if cid == 12: return 1
    if cid == 13: return 2
    return -1
```

→ 기존 `cfg.traffic_light_stop_colors = [0, 1]` (red, yellow) 의미를 그대로 유지. config schema 변경 0.

복수 신호등 detection 시: §5 결정 사항 (가장 가까운 path s 의 신호등 색을 채택).

---

## 4. 의사결정 #2 — 외부 JSON `/traffic_color` 피드 유지 여부

### 4.1 현황

- `traffic_light_selector` 는 외부 source 가 publish 하는 `/traffic_color` (std_msgs/String, JSON) 를 받아 가장 가까운 신호등 색을 `/traffic_color_nearest` (Int32) 로 republish.
- `obstacle_roi_filter._traffic_color_cb` 가 `/traffic_color_nearest` 를 구독해 `state.traffic_light_color` 를 갱신.
- 경기장 환경에서 신호등 시뮬레이터/실 신호기 → ROS 토픽으로 들어오는 흐름이 외부에 정의돼 있을 수 있음.

### 4.2 옵션

**옵션 X (권장 if 외부 피드 사용): 두 소스를 모두 허용.**
- `traffic_light_selector` 는 그대로 두고 `/traffic_color_nearest` 를 계속 publish.
- 추가로 obstacle_roi_filter 의 evaluator/state_tracker 에서 신호등 detection (class_id 11/12/13) 이 들어오면 그 색을 우선 사용 (camera-derived 가 가까운 미래의 ground truth).
- 외부 피드는 backup 으로 동작 (카메라가 신호등을 못 볼 때).
- **장점**: 호환 안전. **단점**: 우선순위/타임아웃 로직 추가 필요.

**옵션 Y: 외부 피드 폐기.**
- `traffic_light_selector` 노드 + `_traffic_color_cb` + `traffic_color_topic` 파라미터 전부 제거.
- `main.launch.py` 에서 selector 삭제.
- `main_camera_tl.launch.py` 도 같이 폐기 (이 launch 의 존재 이유 = HSV camera-based, HSV 없어졌으니 의미 없음).
- **장점**: 가장 깔끔. **단점**: 외부 인프라 필요했다면 새로 복구 작업 필요.

**옵션 Z: 외부 피드만 유지, camera 측은 0.**
- 외부 JSON 만 신뢰. class_id 11/12/13 detection 은 위치/event 용으로만 쓰고 색 결정에는 사용 안 함.
- 신모델 도입의 강점 (직접 RED/YELLOW/GREEN 분류) 을 버림. 비추.

### 4.3 추천

이건 사용자가 직접 정해야 함 — 외부 신호등 시그널 피드를 쓰는 경기 모드가 있는지 여부에 달림. 현 시점 기본 답:
- 만약 **외부 피드를 안 쓴다** → **옵션 Y** (제일 깔끔).
- 만약 **외부 피드를 쓴다 (경기 모드)** → **옵션 X** (camera 우선, JSON backup).

§4 결정이 §3 의 코드 제거 범위를 결정한다.

---

## 5. 의사결정 #3 — 신호등이 여러 개 detect 됐을 때

현재 (`traffic_light_selector.py`) 는 가장 가까운 (pose 기반 nearest) 신호등 색을 채택. 새 흐름에서:

- **옵션 i**: path s 기준 가장 가까운 신호등 detection 의 class_id 채택 (현 selector 와 의미적으로 같음, path 기반으로 옮긴 버전).
- **옵션 ii**: 모든 신호등 중 stop_color (red/yellow) 가 있으면 stop_color 우선 (보수적).

추천: **옵션 i**. 멀리 빨간불, 가까이 파란불일 때 가까운 게 우선이어야 함 (실 주행 안전 + 일관성).

---

## 6. 의사결정 #4 — BLOCK (구 class 10) 폐지 후처리

- 현재 코드에 `block` / `BLOCK` / `class_id == 10` 명시 사용 거의 없음 (CUSTOM_CLASS_NAMES 의 라벨로만 존재).
- `path_stop_class_ids: [11]` 가 BLOCK 이 아닌 PEDESTRIAN 이었음 (옛 id 11). 신모델에선 `[9]` (새 PEDESTRIAN).
- **조치**: CUSTOM_CLASS_NAMES 에서 BLOCK 라벨 삭제. 그 외 코드 변경 없음.

---

## 7. 변경 작업 순서 (PR 분할 안)

크기가 크므로 PR 1개로 묶되, 커밋은 다음 순서로 명확히 분리:

1. **commit 1 — class name table 갱신 (안전한 사전 작업)**
   - `obstacle_roi_filter.py:70-84` CUSTOM_CLASS_NAMES 신모델 14개로 교체.
   - 런타임 행동 영향 없음 (이름은 라벨로만 쓰임).

2. **commit 2 — yaml class id 일괄 변경**
   - 3 yaml (path_sign / sim / 운영) 의 `*_class_ids` / `car_class_id` / `tracked_car_class_id` 일괄 교체.
   - `lights_class_ids: [11, 12, 13]`, `path_stop: [9]`, `lane_change: [10]`, `car_class_id: 10`, `tracked_car_class_id: 10`.
   - tracking_sim.yaml 의 `car.class_id: 10`.

3. **commit 3 — config.py / cpp 기본값 갱신 (yaml 없을 때 대비)**
   - Python `config.py` 의 default `[9]→[11,12,13]`, `[12]→[10]`, `[11]→[9]`, `12→10`.
   - C++ `obstacle_roi_filter_cpp_node.cpp` 의 `lights_class_ids_ = {11,12,13}`, `car_class_id_ = 10`.
   - C++ `tracking_node.cpp` 의 `car_class_id_{10}`.
   - C++ `new_obj_detect_lane.cpp:872` 의 marker color `class_id == 12` → `10`.

4. **commit 4 — 신호등 색 결정 로직 (옵션 A 적용)**
   - `evaluator.py` 의 lights 분기에서 hit 시 `detected_light_color = id_to_color(class_id)` 산출 → `EvaluationResult` 에 `detected_light_color: Optional[int]` 필드 추가.
   - `state_tracker.apply_hits()` 에서 `path s 최단 거리` 의 detected_light_color 를 `state.traffic_light_color` 에 반영.
   - `evaluator.py` 의 broad-phase / s_max 사용은 그대로 (3 class 가 lights_ids 에 합쳐져 있으므로 자동 적용).

5. **commit 5 — HSV 코드 제거 (옵션 A 마무리)**
   - `new_obj_detect_lane.cpp` 의 `TrafficLightColor`, `classify_light_color`, `wants_traffic_color`, HSV 루프, `traffic_color_pub_` 통째 삭제.
   - `yolo_fusion_config.hpp/cpp` 의 `traffic_light_class_id`, `publish_traffic_color`, `traffic_color_topic`, `traffic_color_*` 파라미터 삭제.
   - `yolo_fusion.yaml`, `yolo_fusion _sim.yaml` 의 해당 5 줄 삭제.

6. **commit 6 — 외부 피드 처리 (§4 결정)**
   - 옵션 Y 인 경우:
     - `traffic_light_selector.py` 삭제 (또는 entry-point 만 남김 / deprecated).
     - `main.launch.py` 에서 selector 노드 제거.
     - `total_system.launch.py` 에서 selector 노드 제거.
     - `main_camera_tl.launch.py` 삭제.
     - `obstacle_roi_filter.py` 의 `_traffic_color_cb`, `traffic_color_topic` 파라미터, `traffic_color_pub_` 관련 모두 제거.
     - `obstacle_roi_filter_cpp_node.cpp` 의 동일 부분 제거.
     - `dl3_status_monitor.py` 의 traffic 구독 제거.
   - 옵션 X 인 경우:
     - 외부 피드 보존, 단 evaluator/state_tracker 가 camera-derived color 가 fresh 할 때 우선하도록 ttl/우선순위 로직 추가.
     - 위 파일들 보존.

7. **commit 7 — 검증 회귀 (§8 시나리오 통과)**

---

## 8. 검증 시나리오

각 빌드 (perception, perception_2) clean build 후 실기 또는 rosbag.

1. **CUSTOM_CLASS_NAMES 로그 확인**
   - `/yolo/detections` 의 each detection 에 대해 obstacle_roi_filter 가 로깅하는 이름이 신모델과 일치.
   - 특히 `class_id=10` 이 "CAR" 로 표기 (예전이면 BLOCK).

2. **CAR detection 회귀**
   - `lane_change_class_ids: [10]` 적용 후, 차량을 path 위에 두고 blocking → lane_change_needed 가 정상 trigger.
   - tracking_node 가 class_id=10 detection 만 track.

3. **PEDESTRIAN detection 회귀**
   - `path_stop_class_ids: [9]` 적용 후, 보행자를 crosswalk 안에 두고 STOP 발화 확인.
   - 단순 path 위 보행자도 path_stop 발화.

4. **신호등 색 회귀 (옵션 A 적용 후)**
   - RED_LIGHT detection → `traffic_light_stop_active = True`.
   - GREEN_LIGHT detection → 정지 해제.
   - YELLOW_LIGHT detection → stop_colors 에 따라 (현 [0,1] 이면 정지).
   - 가까운 RED + 먼 GREEN → 가까운 RED 우선 (§5 옵션 i).

5. **충돌 회귀 (가장 위험)**
   - 옛 코드 잔존 (`class_id == 12 → CAR` 가정) 이 남아 있으면 YELLOW_LIGHT 가 차로 오인되어 lane_change 발화. → 발생하면 즉시 grep 으로 잔존 위치 추적.
   - 옛 `class_id == 11 → PEDESTRIAN` 이 남아 있으면 RED_LIGHT 가 보행자로 오인 → path_stop. 동일 추적.

6. **HSV 제거 회귀 (옵션 A 적용 후)**
   - `/traffic_color_perception` topic 이 더 이상 publish 되지 않음.
   - `new_obj_detect_lane` 노드 CPU/지연 감소 (HSV 루프 없어졌으므로).

7. **외부 피드 (옵션 X 또는 Y)**
   - X: 외부 JSON 없는 동안에도 camera 만으로 색 결정 동작.
   - Y: `traffic_light_selector`, `_traffic_color_cb` 호출 0, launch 시 selector 노드 없음.

---

## 9. Fallback / Safety

- yaml 미적용 (옛 yaml 로 launch) 시: config.py 기본값이 신모델 기준이므로 yaml 의 옛 값 (`[12]` 등) 이 그대로 들어와 신모델 동작이 깨질 수 있음. **반드시 3 yaml 동시 갱신** (commit 2).
- 신호등 detection 이 한 frame 도 없는 동안의 색 처리: `state.traffic_light_color = -1` 로 reset 하는 TTL 로직 (`_traffic_color_unknown_hold_ns`) 그대로 유지. evaluator 가 lights_hit=False 인 frame 이 1.0s 지속되면 unknown 으로 떨어지게.
- `traffic_light_stop_colors: [0, 1]` 의미 (red/yellow stop) 는 변경 없음. id → color 매핑 함수만 신규.
- BLOCK 제거 후: 이전 데이터에 class_id=10 (BLOCK) 으로 라벨링된 rosbag 을 재생하면 신 매핑상 CAR 로 잘못 해석됨. **bag 재생 사용자 주의**.

---

## 10. 결정 필요 요청

진행 전 사용자 답이 필요한 항목:

1. **§3 옵션**: A (HSV 완전 제거, 권장) / B (HSV dead-code 만 유지) ?
2. **§4 옵션**: X (외부 JSON 피드 유지, camera 우선) / Y (외부 피드 폐기, 권장 if 안 씀) / Z (외부만, 비추) ?
3. **§5 옵션**: i (가장 가까운 신호등 색 채택, 권장) / ii (stop_color 가 보이면 항상 stop) ?
4. **`main_camera_tl.launch.py`**: §3 옵션 A + §4 옵션 Y 면 통째 삭제 가능. 유지할 이유 있나?
5. **`total_system.launch.py` 수정 금지 제약**: 이번 작업은 클래스 매핑 변경이 모든 launch 에 영향 (옛 launch + 옛 yaml 조합은 신모델과 작동 안 함). 이 launch 도 yaml 새 값 + selector 처리 (§4 결정) 반영 불가피. 수정 OK?

답변 받으면 commit 1 부터 순차 진행.

---

## 11. 체크리스트 (구현 시작 후 사용)

- [ ] commit 1: CUSTOM_CLASS_NAMES 14 entries (no BLOCK)
- [ ] commit 2: 3 yaml class_ids/car_class_id/tracked_car_class_id 일괄 + tracking_sim.yaml
- [ ] commit 3: config.py + cpp 기본값 + new_obj_detect_lane marker color
- [ ] commit 4: lights detection color from class_id (evaluator + state_tracker)
- [ ] commit 5: HSV 코드 + traffic_color_* params 삭제 (옵션 A)
- [ ] commit 6: 외부 피드 처리 (§4 결정에 따라)
- [ ] commit 7: 검증 (§8 모든 시나리오 통과)
- [ ] (참고) 후속: event_range_and_crosswalk_action_plan.md 작업은 이 작업 완료 후 진행
