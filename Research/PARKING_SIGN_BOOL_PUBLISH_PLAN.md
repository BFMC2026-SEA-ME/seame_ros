# Parking Sign Bool Publish Plan (final)

`/parking/sign` (`std_msgs/msg/Bool`) oneshot 발행 추가 + 기존 `obstacle_roi_filter` 내부 주차 FSM/토글 **전면 제거** + park sign 전용 ROI 분리.

- **작성일**: 2026-04-22
- **대상 노드**: `perception_2/obstacle_roi_filter`
- **협업 구도**: 주차 거동은 외부 미션 노드가 `/parking/sign` 구독으로 수행. `obstacle_roi_filter` 는 **park sign 인지 + 1회 통보**만 담당.
- **원칙 (CLAUDE.md)**: 작은 patch, 기존 topic/launch/TF 구조 유지 (주차 외 FSM 경로 불변), Jetson 부하 무시 수준, 실차 복구 쉬운 단일 revert 구조.

---

## 1. 변경 요약

| # | 변경 | 효과 |
|---|---|---|
| ① | `/parking/sign` oneshot publisher 추가 (`TRANSIENT_LOCAL` latched) | park 첫 인지 시 `true` 1회 발행 → 미션 노드 트리거 |
| ② | `state_tracker` 내부 주차 FSM **전부 제거** (`parking_flag` 필드·토글·mission_event 6/7·longitudinal/lateral 분기) | `obstacle_roi_filter` 가 주차 관련 command/reason 을 더 이상 외부로 안 보냄. 제어권 완전 이관 |
| ③ | park sign 전용 ROI 신설 (`park_sign_roi_x_m=1.2`, `park_sign_roi_y_m=1.4`) | 공용 `sign_roi` (0.45 m) 로는 주차 트리거 너무 늦어 분리 |

---

## 2. 현재 구조 분석 (root cause)

### 2-1. park 감지 파이프라인

1. [evaluator.py:237-238](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py#L237-L238): `class_id in park_ids and sign_rect_hit` → `park_hit=True`
2. [roi_checks.py:6-7](../src/perception_2/scripts/obstacle_roi_filter/roi_checks.py#L6-L7): `in_sign_rect` 은 stop/crosswalk/highway 와 공용. `sign_roi_x_m=0.45`, `sign_roi_y_m=1.4`.
3. → park 트리거 거리가 0.45 m로 짧아 실차에서 조기 인지 부족.

### 2-2. 내부 주차 FSM (제거 대상)

- [state_tracker.py:79](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L79): `parking_flag: bool` 필드
- [L97](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L97): `_park_seen: bool` (rising-edge 보조)
- [L359-L368](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L359-L368): `park_hit` rising-edge → `parking_flag` toggle + `_set_mission_event(6 or 7, ...)`
- [L388](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L388): detection timeout 시 `_park_seen` 리셋
- [L511-L517](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L511-L517): `if parking_flag` → `LongitudinalDecision(reason=LONGITUDINAL_REASON_PARKING, target_speed=parking_target_speed)`
- [L536-L540](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py#L536-L540): `if parking_flag` → `LateralDecision(command=LATERAL_COMMAND_PARKING, reason=LATERAL_REASON_PARKING_MARKER)`

**전부 제거**. `_set_mission_event` 함수 자체는 highway (code 3/4) 에서 사용 중이므로 **유지**.

### 2-3. 영향 받는 상수·설정

| 이름 | 정의 위치 | 결정 |
|---|---|---|
| `LONGITUDINAL_REASON_PARKING = 6` (state_tracker.py:18) | Python 상수 | **제거** (내부 사용처 사라짐. `.msg` enum 은 별개로 유지) |
| `LATERAL_COMMAND_PARKING = 2` (state_tracker.py:22) | Python 상수 | **제거** |
| `LATERAL_REASON_PARKING_MARKER = 2` (state_tracker.py:26) | Python 상수 | **제거** |
| `parking_target_speed` (config.py, yaml) | config 필드 | **제거** (참조처 소멸) |
| `planning_2/msg/LongitudinalCommand.msg: REASON_PARKING=6` | `.msg` 계약 | **유지** (외부 subscriber 계약, 다른 producer가 쓸 가능성) |
| `planning_2/msg/LateralCommand.msg: COMMAND_PARKING=2 / REASON_PARKING_MARKER=2` | `.msg` 계약 | **유지** |

---

## 3. 설계 결정 (확정)

| 항목 | 값 |
|---|---|
| Topic | `/parking/sign` |
| Msg | `std_msgs/msg/Bool` |
| 발행 의미 | **oneshot (lifetime once)**. 노드 재시작 전까지 1회. |
| Trigger | `st.parking_detected` (`hits.park_hit`) 가 `confirm_frames` 만큼 연속 True |
| QoS | `TRANSIENT_LOCAL` + `RELIABLE` + `depth=1` (latched) |
| `parking_sign_confirm_frames` 기본 | **1** (실차에서 false-positive 보이면 2~3으로 튜닝) |
| `parking_sign_rearm_on_miss` 기본 | **false** (A 모드. 필요 시 param 으로 B 전환) |
| `park_sign_roi_x_m` | **1.2** |
| `park_sign_roi_y_m` | **1.4** |
| 공용 `sign_roi_*` | **변경 없음** (stop/crosswalk/highway 계속 사용) |

---

## 4. 파일별 구체 수정

### 4-1. [config.py](../src/perception_2/scripts/obstacle_roi_filter/config.py)

**추가 필드 5개**:
```python
parking_sign_topic: str = "/parking/sign"
parking_sign_confirm_frames: int = 1
parking_sign_rearm_on_miss: bool = False
park_sign_roi_x_m: float = 1.2
park_sign_roi_y_m: float = 1.4
```

**제거 필드 1개**:
```python
# parking_target_speed: float = 20.0   ← 제거
```

3지점 연결 갱신:
- `declare_params`: 5개 추가, `parking_target_speed` 선언 제거
- `load_config`: 5개 `gp(...)` 추가, `parking_target_speed` 로드 제거
- `validate`:
  - `parking_sign_confirm_frames >= 1`
  - `park_sign_roi_x_m >= 0`, `park_sign_roi_y_m >= 0`
  - `parking_target_speed` validator 제거 (L529-L530)

### 4-2. [state_tracker.py](../src/perception_2/scripts/obstacle_roi_filter/state_tracker.py)

**제거 (총 ≈ 25 lines)**:

1. 상수 3개 (L18, L22, L26):
   ```python
   # LONGITUDINAL_REASON_PARKING = 6   ← 제거
   # LATERAL_COMMAND_PARKING = 2        ← 제거
   # LATERAL_REASON_PARKING_MARKER = 2  ← 제거
   ```

2. state dataclass 필드 2개 (L79, L97):
   ```python
   # parking_flag: bool = False         ← 제거
   # _park_seen: bool = False           ← 제거
   ```
   (단, `parking_detected: bool = False` (L89) 는 **유지** — `/parking/sign` 트리거 소스)

3. park toggle 블록 (L359-L368) 전체 제거:
   ```python
   # if hits.park_hit and not st._park_seen:
   #     ...
   # elif not hits.park_hit:
   #     st._park_seen = False
   ```

4. detection timeout 리셋 (L388):
   ```python
   # st._park_seen = False   ← 제거
   ```

5. `build_longitudinal_decision` 분기 (L511-L517):
   ```python
   # if st.parking_flag: ...   ← 제거
   ```

6. `build_lateral_decision` 분기 (L536-L540):
   ```python
   # if st.parking_flag: ...   ← 제거
   ```

**유지**:
- `_set_mission_event` 함수 및 highway용 `_set_mission_event(3, ...)` / `_set_mission_event(4, ...)` 호출
- `parking_detected` 필드 (line 89)
- `st.parking_detected = bool(hits.park_hit)` (line 279) — oneshot publisher 가 이걸 읽음

### 4-3. [roi_checks.py](../src/perception_2/scripts/obstacle_roi_filter/roi_checks.py)

park 전용 rect 함수 추가:
```python
def in_park_sign_rect(x: float, y: float, cfg) -> bool:
    return (0.0 <= x <= cfg.park_sign_roi_x_m) and (abs(y) <= 0.5 * cfg.park_sign_roi_y_m)
```

### 4-4. [evaluator.py](../src/perception_2/scripts/obstacle_roi_filter/evaluator.py)

**(a) import (L10)**:
```python
from .roi_checks import in_base_link_roi, in_lights_rect, in_park_sign_rect, in_sign_rect
```

**(b) detection 루프 rect 체크 (L152 근처)**:
```python
sign_rect_hit = in_sign_rect(x, y, cfg)
lights_rect_hit = in_lights_rect(x, y, cfg)
park_sign_rect_hit = in_park_sign_rect(x, y, cfg)
```

**(c) park 분기 (L237-L239)**:
```python
if class_id in park_ids and park_sign_rect_hit:
    park_hit = True
    event_hit = True
```

**(d) (옵션) debug JSON 에 park rect**:
```python
"in_park_rect": park_sign_rect_hit,
```

### 4-5. [obstacle_roi_filter.py](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py)

**(a) QoS import 보강**:
```python
from rclpy.qos import (
    ...,  # 기존
    QoSProfile,
    QoSDurabilityPolicy,
    QoSReliabilityPolicy,
    QoSHistoryPolicy,
)
```

**(b) `__init__` publisher + 상태 필드 (≈ L315 근처)**:
```python
parking_sign_qos = QoSProfile(
    depth=1,
    history=QoSHistoryPolicy.KEEP_LAST,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)
self.parking_sign_topic = self.cfg.parking_sign_topic
self.parking_sign_pub = self.create_publisher(
    Bool, self.parking_sign_topic, parking_sign_qos
)
self._parking_sign_published = False
self._parking_confirm_count = 0
self._parking_sign_last_raw = False
```

**(c) `_publish_state()` 말미 (L2553 직후)**:
```python
raw_parking_detected = bool(self.state.state.parking_detected)

if raw_parking_detected:
    self._parking_confirm_count += 1
else:
    self._parking_confirm_count = 0

confirm_needed = max(1, int(self.cfg.parking_sign_confirm_frames))
confirmed = self._parking_confirm_count >= confirm_needed

if self.cfg.parking_sign_rearm_on_miss:
    if (not raw_parking_detected) and self._parking_sign_last_raw:
        self._parking_sign_published = False
self._parking_sign_last_raw = raw_parking_detected

if confirmed and not self._parking_sign_published:
    msg_parking_sign = Bool()
    msg_parking_sign.data = True
    self.parking_sign_pub.publish(msg_parking_sign)
    self._parking_sign_published = True
    self.get_logger().info(
        f"[parking_sign] oneshot published: true "
        f"(confirm_frames={confirm_needed}, rearm_on_miss="
        f"{bool(self.cfg.parking_sign_rearm_on_miss)})"
    )
```

**(d) init 로그**: `parking_sign_topic`, `parking_sign_confirm_frames`, `parking_sign_rearm_on_miss`, `park_sign_roi_x_m`, `park_sign_roi_y_m` 추가. `parking_target_speed` 로그 있으면 제거.

### 4-6. [params/obstacle_roi_filter.yaml](../src/perception_2/params/obstacle_roi_filter.yaml)

**추가**:
```yaml
    # geometry / ROI 섹션
    park_sign_roi_x_m: 1.2
    park_sign_roi_y_m: 1.4
```
```yaml
    # topics 또는 최하단
    parking_sign_topic: /parking/sign
    parking_sign_confirm_frames: 1
    parking_sign_rearm_on_miss: false
```

**제거**:
```yaml
    # parking_target_speed: 20.0   ← 제거 (L142)
```

### 4-7. 건드리지 않는 파일

- `vehicle_logic.py`, `projection.py`, `path_utils.py`, `detection_utils.py`, `traffic_light_selector.py`
- launch 파일
- `planning_2/msg/*.msg` (REASON_PARKING=6 / COMMAND_PARKING=2 / REASON_PARKING_MARKER=2 enum 계약 유지)

---

## 5. 외부 토픽 영향 (협업자 공유 필수)

| 토픽 | 이전 | 이후 |
|---|---|---|
| `/planning/longitudinal_command` | park 감지 시 `reason=6 (PARKING)`, `target_speed=parking_target_speed(20)` | 주차 관련 reason/target_speed **안 나옴** |
| lateral 쪽 (planning_2 수신) | `command=LATERAL_COMMAND_PARKING(2)` 발생 가능 | **안 나옴** |
| `/parking/sign` (Bool) — **신규** | — | park 첫 감지 시 `true` 1회 latched |

> ⚠️ 협업자에게 공유: "`reason=6`, `LATERAL_COMMAND_PARKING` 이제 `obstacle_roi_filter` 에서 안 나감. 주차 거동은 `/parking/sign` 구독 후 미션 노드가 전담."

### 미션 노드 subscriber QoS 권장
```python
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy
qos = QoSProfile(
    depth=1,
    history=QoSHistoryPolicy.KEEP_LAST,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)
self.create_subscription(Bool, "/parking/sign", cb, qos)
```
Volatile 로 구독하면 QoS 불일치로 연결 실패.

---

## 6. Jetson 부하 / 안전성

- 추가 비용: detection 루프당 `in_park_sign_rect` 산술 1회, `_publish_state` 매 tick oneshot 체크 (published 후 즉시 early-exit 분기).
- Thread/timer 신규 없음. 메모리 무시.
- 기존 stop/lights/crosswalk/lane_change/path_stop/highway FSM 경로 **불변**.
- parking 관련 코드 완전 제거 → 잔존 dead code 없음.

---

## 7. 검증 계획 (실차)

### 7-1. 빌드
```bash
cd /home/dongmin/seame/seame_ros
colcon build --packages-select perception_2 --symlink-install
source /home/dongmin/seame/seame_ros/install/setup.bash
```

### 7-2. 런치
```bash
ros2 launch perception_2 lab.launch.py
```

### 7-3. `/parking/sign` oneshot + latched
```bash
ros2 topic info /parking/sign --verbose
# → TRANSIENT_LOCAL / RELIABLE / depth=1

ros2 topic hz /parking/sign
# 감지 전: 0. 감지 직후: 1. 이후: no new.

ros2 topic echo /parking/sign --once   # 늦게 echo 해도 latched 수신
# → data: true
```

### 7-4. 주차 FSM 제거 검증
```bash
ros2 topic echo /planning/longitudinal_command
# → park sign 지나가도 reason=6 안 나옴
```
- lateral 쪽 (planning_2 해당 subscriber) 에 `COMMAND_PARKING(2)` 전송 기록 없음 확인.

### 7-5. 전용 ROI 거리 튜닝
- 실차에서 park 표지 감지 거리를 측정. `park_sign_roi_x_m=1.2` 로 오 조기/만기 트리거 균형 확인.
- 필요 시 yaml 에서 1.0~1.5 m 범위 재튜닝 (재빌드 불필요, param 파일만 교체 후 재런치).

### 7-6. 회귀 검증
- stop / crosswalk / highway / lane_change / obstacle_stop 경로 이전과 동일 (`/obstacle_roi_debug` JSON + longitudinal_command 비교).
- `/obstacle_roi/event_xy` 에서 park class event 여전히 발행되는지.
- detection timeout 동작에 `_park_seen` 제거가 영향 없는지 (다른 count 리셋과 무관함을 코드 리뷰로 확인 완료).

### 7-7. Failure modes
| 시나리오 | 기대 |
|---|---|
| park 미검출 | `/parking/sign` 0 msg |
| park 1-frame flicker + `confirm_frames=1` | 1회 발행 → 리스크. confirm=2~3 튜닝 검토 |
| park 정상 감지 (A) | true 1회 latched, 이후 재발행 없음 |
| A 모드에서 miss → 재감지 | 재발행 없음 |
| B 모드 (`rearm_on_miss=true`) | miss 후 재감지마다 재발행 |
| node 재시작 | 다음 첫 감지에서 다시 1회 |
| 미션 노드 후발 기동 | latched 덕분에 수신 보장 |

---

## 8. 변경 파일 요약

| 파일 | 변경 |
|---|---|
| `config.py` | 필드 5개 추가, `parking_target_speed` 제거, declare/load/validate 갱신 |
| `state_tracker.py` | 상수 3개 + 필드 2개 + park toggle 블록 + 2개 decision 분기 **제거** (≈ 25 lines) |
| `roi_checks.py` | `in_park_sign_rect` 함수 추가 |
| `evaluator.py` | import 보강, park 분기가 전용 rect 사용, debug JSON 1 key |
| `obstacle_roi_filter.py` | QoS import, publisher + 상태 필드, `_publish_state` oneshot 블록, init 로그 |
| `params/obstacle_roi_filter.yaml` | 5줄 신규 (ROI 2 + oneshot 3), `parking_target_speed` 제거 |

---

## 9. Rollback

모든 변경을 단일 커밋으로 묶으면 `git revert` 한 번에 원복.

개별 복구 시:
1. state_tracker: 상수 3 + 필드 2 + toggle 블록 + decision 분기 복원
2. obstacle_roi_filter: publisher + oneshot 블록 + QoS import 제거
3. roi_checks: `in_park_sign_rect` 제거
4. evaluator: park 분기 `sign_rect_hit` 로 복원
5. config: 필드 5개 제거, `parking_target_speed` 복원
6. yaml: 신규 5줄 제거, `parking_target_speed: 20.0` 복원

---

## 10. 결정 완료 / 다음 액션

- [x] oneshot = A (lifetime once), confirm_frames=1, rearm_on_miss=false
- [x] `park_sign_roi_x_m=1.2`, `park_sign_roi_y_m=1.4`
- [x] `parking_flag` 토글 + `mission_event=6/7` + Python 상수 + `parking_target_speed` **전부 제거**
- [x] `.msg` enum (`REASON_PARKING=6` 등) 은 유지 (외부 계약)
- [ ] 협업 미션 노드 측에 공유 완료? (longitudinal reason=6 / lateral command=2 사라짐 + `/parking/sign` QoS 요구사항)
- [ ] **구현 GO?** → 확인 후 위 6개 파일 일괄 patch 진행
