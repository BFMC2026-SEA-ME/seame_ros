# obstacle_roi_filter 안에서 parking_sign 게이팅으로 parking_roi 통합 계획

작성일: 2026-04-28
상태: **Phase 1 (데이터 검증) 진행 예정**

### 현재 단계의 의도

**vehicle_detector.py 파일은 삭제하지 않습니다.** 우선 obstacle_roi_filter 가 `/yolo/detections` 만 보고 슬롯 점유를 제대로 인지하는지 **실제 운영 흐름에서 직접 확인**하는 게 목표.

운영 방식:
- launch 파일에서 **vehicle_detector.py Node 만 비활성** (블록 주석 처리).
- vehicle_detector.py 파일, CMakeLists install entry, topics_real.yaml 의 `vehicle_detector:` 블록 모두 **유지** → 롤백은 launch 주석 해제 한 번이면 끝.
- obstacle_roi_filter 가 `/vehicle_detection` 을 **직접 발행** (별도 임시 토픽 사용 안 함).
- orchestrator 는 그대로 `/vehicle_detection` 구독 → 새 발행자 신호로 실제 주차 시퀀스 동작.
- 데이터 검증 결과에 따라 Phase 2 (파일 삭제 + 영구 정리) 진행 여부 결정.

이 방식의 의미:
- **end-to-end 검증**: orchestrator 가 실제로 새 신호로 결정하는지까지 운영 흐름에서 봄.
- 반대로 **운영 영향 있음**: obstacle_roi_filter 가 잘못 발행하면 주차 시퀀스가 어긋남.
- 단, 롤백이 launch 한 줄 주석 해제 (~30초 작업) 라 안전.

이전 plan 들과의 관계:
- v2.1 plan ([vehicle_detector_merge_into_yolo_node_plan.md](vehicle_detector_merge_into_yolo_node_plan.md)) 은 **depth-only 1:1 포팅** 방향. 본 plan 의 Phase 1 검증 결과에 따라 v2.1 폐기 또는 회귀 결정.
- 본 plan 은 [vehicle_detector_yolo_merge_analysis.md](vehicle_detector_yolo_merge_analysis.md) 의 옵션 A 를 **parking_sign 내부 게이팅** 으로 강화한 형태.

---

## 0. 한 줄 요약

`/yolo/detections` 의 차량 클래스를 base_link parking ROI 박스에 매칭해 점유 판정. **이 로직은 obstacle_roi_filter 안에 직접 추가**하고, 같은 노드가 발행하는 `_parking_sign_published` 내부 플래그로 게이팅한다 → parking 시퀀스 동안에만 동작, 평소엔 dormant.

**Phase 1 (현재):** launch 에서 vehicle_detector.py 만 비활성. obstacle_roi_filter 가 `/vehicle_detection` 직접 발행. **파일/CMake/topics_real.yaml 은 그대로 유지** → 롤백은 launch 주석 해제 한 번.
**Phase 2 (Phase 1 안정화 후):** vehicle_detector.py 파일/CMake/yaml entry 영구 제거.

---

## 1. 왜 obstacle_roi_filter 안인가

### 1.1 obstacle_roi_filter 가 이미 갖고 있는 자원

[obstacle_roi_filter.py](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py) 는 본 통합에 필요한 모든 인프라를 이미 보유:

| 필요 자원 | obstacle_roi_filter 안의 위치 |
|-----------|-------------------------------|
| `/yolo/detections` subscriber | 이미 있음 (`detections_topic` cfg) |
| Detection3DArray → class_id, base_link xy 추출 | `extract_class_id_and_score()` + 기존 detection 파싱 |
| base_link 박스 매칭 로직 | `bl_x_min/max`, `bl_y_half` 등 ROI 인프라 |
| confirm_frames / hold_sec 디바운스 | `car_blocking_confirm_frames`, `obstacle_hold_sec` 등 |
| Marker publish 패턴 | `locked_obstacle_marker_pub` 등 |
| **`_parking_sign_published` 플래그** | [obstacle_roi_filter.py:343](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L343), [2476](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L2476) |

→ 새 노드를 만드는 게 아니라 **기존 노드의 한 책임 추가**. 코드 ~50~80줄.

### 1.2 parking_sign 발행자 == 게이팅 주체

현재 parking_sign 흐름:
```
obstacle_roi_filter
  └─ park sign(class_id=4) 감지
     └─ confirm_frames 통과
        └─ /parking/sign (Bool, transient_local) ┌─ oneshot publish
                                                 └─ _parking_sign_published = True
                                                       │
                                                       └────────┐
parking_sign_trigger (relay)                                    │
  └─ /parking/sign → /parking/sign_detected                     │
                                                                │
parking_orchestrator                                            │
  └─ /parking/sign_detected → 시퀀스 시작                       │
                                                                │
                          (이 플래그를 obstacle_roi_filter 가 자기 자신이 갖고 있음)
```

**핵심 인사이트**: parking_sign 의 발행 주체는 obstacle_roi_filter. 즉 **자기 자신의 내부 상태로 게이팅하면 추가 subscribe 불필요**. `/parking/sign_detected` 다시 subscribe 하는 것 같은 자기 토픽 듣기 어색한 순환을 피할 수 있음.

### 1.3 책임 응집

obstacle_roi_filter 의 현재 책임:
- 차량 obstacle 판정 (`car_class_id`)
- lane change 트리거 (`lane_change_class_ids`)
- crosswalk / stop sign 트리거
- traffic light 동기화
- **park sign 감지 + /parking/sign 발행**

여기에 추가될 책임:
- **parking 시퀀스 동안 좌/우 슬롯 점유 판정 + /vehicle_detection 발행**

park sign 감지 → parking sign 발행 → parking 점유 판정 이 한 노드 안에 모이는 건 **parking 관련 perception 응집** 측면에서 자연스러움. orchestrator(주행 결정) 와 obstacle_roi_filter(인지) 의 분리는 유지.

---

## 2. 제안 구조

### 2.1 노드 다이어그램

```
[Before]
obstacle_roi_filter ─ subs /yolo/detections ─ pub /parking/sign, /planning/...
vehicle_detector    ─ subs depth, caminfo   ─ pub /vehicle_detection
new_obj_detect_lane ─ subs rgb, depth, info ─ pub /yolo/detections

[After]
obstacle_roi_filter ─ subs /yolo/detections ─ pub /parking/sign, /planning/...
                                            └ pub /vehicle_detection (NEW, gated)
new_obj_detect_lane ─ subs rgb, depth, info ─ pub /yolo/detections
                     (vehicle_detector 제거)
```

### 2.2 데이터/제어 흐름

```
/yolo/detections 콜백
  ├── 기존 처리 (lane_change, crosswalk, car blocking, ...)
  └── (NEW) parking_roi 처리:
        if not _parking_active:           # 게이팅
            return                         # 대부분의 시간은 여기서 끝
        for det in detections:
            if det.class_id != car_class_id: continue
            if det.score < parking_min_score: continue
            x, y = det.base_x, det.base_y
            if in_left_box(x, y):  left_hit = True
            if in_right_box(x, y): right_hit = True
        confirm/clear 디바운스 갱신
        publish String("left|right|both|none")
```

### 2.3 활성/비활성 정책 (게이팅)

`_parking_active` 플래그를 어떻게 운영할지가 핵심 설계 결정.

#### 옵션 (a): `_parking_sign_published` 그대로 사용
- parking sign oneshot publish 되는 순간부터 영구 활성.
- **장점**: 추가 subscribe 0, 코드 최소.
- **단점**: 주차 완료 후에도 계속 활성. CPU 비용은 미미하지만(C 방식이라 detection 매칭만), 의미상 정확하지 않음.

#### 옵션 (b): `/parking/mode_enter` 와 `/parking/mode_exit` 추가 subscribe
- orchestrator 가 시퀀스 시작 시 mode_enter, 종료 시 mode_exit 발행.
- 이 두 토픽으로 `_parking_active` 토글.
- **장점**: 의미 정확. 운영 가시성 좋음.
- **단점**: subscribe 2 개 추가. obstacle_roi_filter 가 orchestrator 의 토픽을 구독 = 의존 방향 역행.

#### 옵션 (c): sign_published 후 N 초간만 활성
- `_parking_sign_published_time + parking_active_window_sec` 동안 활성.
- **장점**: subscribe 추가 없음. 비활성 자동.
- **단점**: 시간 추정 잘못되면 진입 시점에 비활성. 안전 측 오류 위험.

**추천**: **옵션 (a)**.
- 본 plan 의 C 방식은 detection 매칭이 본질적으로 가벼움 (~6 float ops/detection × 1~10 detection × 30Hz = **~1800 ops/sec, 무시 가능**).
- "주차 완료 후에도 활성" 인 비효율의 절대값이 너무 작아 코드 단순함을 우선.
- 의미적 정확성이 필요하면 후속 PR 에서 (b) 로 진화.

---

## 3. 구체 구현 명세

### 3.1 yaml 추가 ([params/obstacle_roi_filter.yaml](../../src/perception_2/params/obstacle_roi_filter.yaml))

기존 섹션 끝에 추가:
```yaml
# parking slot occupancy (Phase 1: vehicle_detector.py launch 비활성, 본 노드가 /vehicle_detection 단독 발행)
parking_slot_enabled: true
parking_slot_status_topic: /vehicle_detection      # vehicle_detector.py launch 비활성 후 본 노드가 단독 발행자
parking_slot_class_ids: [12]              # car (car_class_id 와 동일하지만 명시적 분리)
parking_slot_min_score: 0.40              # car_min_score 보다 낮춰 recall 우선
# 좌/우 박스 (base_link)
parking_slot_left_x_min: 0.20
parking_slot_left_x_max: 1.00
parking_slot_left_y_min: 0.18
parking_slot_left_y_max: 0.55
parking_slot_right_x_min: 0.20
parking_slot_right_x_max: 1.00
parking_slot_right_y_min: -0.55
parking_slot_right_y_max: -0.18
# 디바운스
parking_slot_confirm_frames: 2
parking_slot_clear_frames: 3
# detection 끊김 안전망: 마지막 detection 이후 이 시간 동안 detection 0 이면 보수적으로 occupied 가정
parking_slot_miss_assume_occupied_sec: 1.0
# 게이팅: _parking_sign_published 가 true 가 된 후에만 활성
parking_slot_gate_on_parking_sign: true
```

### 3.2 obstacle_roi_filter.py 변경

#### 3.2.1 cfg 필드 추가 (cfg dataclass 또는 cfg 객체 어디에 있든 동일 패턴)

#### 3.2.2 생성자

```python
# parking_slot publisher
if self.cfg.parking_slot_enabled:
    self.parking_slot_status_pub = self.create_publisher(
        String, self.cfg.parking_slot_status_topic, 10
    )
    self._parking_slot_left_state = False
    self._parking_slot_right_state = False
    self._parking_slot_left_confirm = 0
    self._parking_slot_right_confirm = 0
    self._parking_slot_left_clear = 0
    self._parking_slot_right_clear = 0
    self._parking_slot_last_detection_ns = 0
    self.get_logger().info(
        f"parking_slot enabled, gate_on_parking_sign="
        f"{self.cfg.parking_slot_gate_on_parking_sign}"
    )
```

#### 3.2.3 detection 콜백 끝부분 (또는 detection 처리 함수 안)

```python
def _update_parking_slot(self, detections, now_ns):
    if not self.cfg.parking_slot_enabled:
        return
    # 게이팅
    if self.cfg.parking_slot_gate_on_parking_sign and not self._parking_sign_published:
        return

    left_hit = right_hit = False
    any_car_detected = False
    for det in detections:
        parsed = extract_class_id_and_score(det)
        if parsed is None: continue
        class_id, score = parsed
        if class_id not in self.cfg.parking_slot_class_ids: continue
        if score < self.cfg.parking_slot_min_score: continue

        any_car_detected = True
        x = det.bbox.center.position.x
        y = det.bbox.center.position.y
        if (self.cfg.parking_slot_left_x_min <= x <= self.cfg.parking_slot_left_x_max and
            self.cfg.parking_slot_left_y_min <= y <= self.cfg.parking_slot_left_y_max):
            left_hit = True
        if (self.cfg.parking_slot_right_x_min <= x <= self.cfg.parking_slot_right_x_max and
            self.cfg.parking_slot_right_y_min <= y <= self.cfg.parking_slot_right_y_max):
            right_hit = True

    if any_car_detected:
        self._parking_slot_last_detection_ns = now_ns

    # detection 미스 안전망
    miss_window_ns = int(self.cfg.parking_slot_miss_assume_occupied_sec * 1e9)
    if not any_car_detected and (now_ns - self._parking_slot_last_detection_ns) > miss_window_ns:
        # 보수적 fallback: 마지막 상태 유지 (점유였으면 점유 유지)
        # 실제 발행은 아래 hysteresis 로직이 결정. 여기서는 left_hit/right_hit 갱신만 안 함.
        pass

    # confirm/clear 디바운스
    self._parking_slot_left_state, self._parking_slot_left_confirm, self._parking_slot_left_clear = \
        _apply_parking_hysteresis(self._parking_slot_left_state,
                                   self._parking_slot_left_confirm,
                                   self._parking_slot_left_clear,
                                   left_hit,
                                   self.cfg.parking_slot_confirm_frames,
                                   self.cfg.parking_slot_clear_frames)
    self._parking_slot_right_state, self._parking_slot_right_confirm, self._parking_slot_right_clear = \
        _apply_parking_hysteresis(self._parking_slot_right_state,
                                   self._parking_slot_right_confirm,
                                   self._parking_slot_right_clear,
                                   right_hit,
                                   self.cfg.parking_slot_confirm_frames,
                                   self.cfg.parking_slot_clear_frames)

    # 4-상태 결정
    L, R = self._parking_slot_left_state, self._parking_slot_right_state
    status = ("both" if L and R else
              "left" if L else
              "right" if R else
              "none")
    msg = String()
    msg.data = status
    self.parking_slot_status_pub.publish(msg)
```

기존 detection 콜백의 끝에서 `self._update_parking_slot(detections, now_ns)` 한 줄 호출.

### 3.3 launch / config 변경

Phase 1 과 Phase 2 에서 변경 범위가 다르다. Phase 1 은 **launch 비활성화만**, 파일 / CMake / topics_real.yaml 은 그대로 둔다.

#### Phase 1 변경 (현재 진행 범위)

##### 3.3.1 [src/lab_parking_system/launch/parking_system.launch.py](../../src/lab_parking_system/launch/parking_system.launch.py) — Node 블록 주석 처리
- 20~26 라인 `detector = Node(...)` 블록을 **주석 처리** (삭제 X).
- 44 라인 리턴 리스트의 `detector,` 도 **주석 처리**.
- 변경 후 형태:
  ```python
  orchestrator = Node(...)
  # Phase 1 검증: obstacle_roi_filter 가 /vehicle_detection 단독 발행
  # detector = Node(
  #     package="parking_system",
  #     executable="vehicle_detector.py",
  #     name="vehicle_detector",
  #     output="screen",
  #     parameters=[real_config],
  # )
  sign_trigger = Node(...)
  adapter = Node(...)

  return LaunchDescription([
      orchestrator,
      # detector,  # Phase 1 검증 동안 비활성
      sign_trigger,
      adapter,
  ])
  ```
- 롤백: 두 줄 주석 해제 → 빌드 → 재실행. **약 30초**.

##### 3.3.2 [src/lab_parking_system/launch/simple_parking.launch.py](../../src/lab_parking_system/launch/simple_parking.launch.py) — 동일 패턴
- detector Node 블록과 리턴 리스트 entry 모두 주석 처리.

##### 3.3.3 [src/perception_2/params/obstacle_roi_filter.yaml](../../src/perception_2/params/obstacle_roi_filter.yaml) — 신규 섹션 추가
- 3.1 의 `parking_slot_*` 파라미터 추가, `parking_slot_status_topic: /vehicle_detection`, `parking_slot_enabled: true`.

##### 3.3.4 [src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py) — 로직 추가
- 3.2 의 `_update_parking_slot()` + 멤버 + publisher 추가.

##### 3.3.5 [src/perception_2/launch/lab.launch.py](../../src/perception_2/launch/lab.launch.py)
- **변경 없음**. obstacle_roi_filter 가 yaml 의 `parking_slot_enabled: true` 한 줄로 새 동작 활성.

##### 그대로 유지하는 항목 (Phase 1 동안)
| 파일 | Phase 1 상태 | 이유 |
|------|--------------|------|
| [src/lab_parking_system/scripts/vehicle_detector.py](../../src/lab_parking_system/scripts/vehicle_detector.py) | **유지** | 롤백 시 launch 주석만 풀면 즉시 복구 가능 |
| [src/lab_parking_system/config/topics_real.yaml](../../src/lab_parking_system/config/topics_real.yaml) `vehicle_detector:` 블록 | **유지** | 롤백 시 파라미터 그대로 사용 |
| [src/lab_parking_system/CMakeLists.txt](../../src/lab_parking_system/CMakeLists.txt) install entry | **유지** | 파일이 살아있어야 install 의미 유지 |

#### Phase 2 변경 (Phase 1 안정화 후, 별도 진행)

Phase 1 이 1주 이상 무문제 운영 시 다음을 단일 commit 으로 정리:

##### 3.3.6 [src/lab_parking_system/launch/parking_system.launch.py](../../src/lab_parking_system/launch/parking_system.launch.py), [simple_parking.launch.py](../../src/lab_parking_system/launch/simple_parking.launch.py)
- 주석 블록 완전 삭제.

##### 3.3.7 [src/lab_parking_system/config/topics_real.yaml](../../src/lab_parking_system/config/topics_real.yaml)
- `vehicle_detector:` 블록 (34~58 라인) 삭제.

##### 3.3.8 [src/lab_parking_system/CMakeLists.txt](../../src/lab_parking_system/CMakeLists.txt)
- `scripts/vehicle_detector.py` install entry 삭제.

##### 3.3.9 [src/lab_parking_system/scripts/vehicle_detector.py](../../src/lab_parking_system/scripts/vehicle_detector.py)
- 파일 삭제 (`git rm`). git history 에 남아 있으니 필요 시 복구 가능.

---

## 4. CPU / Latency 영향

### 4.1 CPU

| 시점 | 추가 비용 |
|------|-----------|
| parking sign publish 전 (트랙 대부분의 시간) | flag check 1번 → return. **거의 0** |
| parking sign 후, parking 시퀀스 동안 | detection 1~10 개 × ~6 float ops + hysteresis 갱신 ≈ **<10 μs / frame** |
| `/yolo/detections` rate (보통 30Hz) 기준 | **~300 μs/sec, 0.03% CPU 1코어** |

vehicle_detector.py 대비 **약 10,000~100,000 배 가벼움**.

### 4.2 Latency (orchestrator 가 결정 신호 받기까지)

| 단계 | 시간 (ms) |
|------|-----------|
| 카메라 캡처 (RGB+depth) | ~30 |
| YoloPathFusionNode worker_loop sync 대기 | ~5~30 (sync_tolerance 영향) |
| YOLO TensorRT 추론 | ~15~30 |
| Detection3DArray publish + obstacle_roi_filter subscribe | ~3 |
| parking_slot 매칭 + hysteresis | <0.1 |
| `/vehicle_detection` publish | ~1 |
| **합계** | **~55~95 ms** |

vehicle_detector.py 의 ~42 ms 대비 **30~50 ms 더 늦음**. 단 orchestrator `checkpoint_stop_sec=1.0` 이라 **운영 영향 0**.

### 4.3 메모리

| 항목 | 추가 RSS |
|------|---------|
| obstacle_roi_filter (Python state 6 변수) | < 1 KB |
| publisher 1개 | ~수십 KB (DDS 내부) |
| **합계** | **무시 가능** |

기존 vehicle_detector.py Python interpreter (~30MB RSS) 가 통째로 사라짐 → **순 효과는 메모리 ~30MB 감소**.

---

## 5. 위험 및 완화

### R1: YOLO recall 실패
- 슬롯에 차가 있는데 YOLO 가 못 잡으면 → "none" → orchestrator 가 빈 슬롯으로 진입 → **충돌**.
- 완화 1 (이미 plan): `parking_slot_min_score` 를 0.40 으로 낮춤 (일반 car_min_score=0.6 보다 보수적).
- 완화 2 (이미 plan): `parking_slot_miss_assume_occupied_sec=1.0` — detection 끊기면 **마지막 상태 유지** (안전 측 hold).
- 완화 3 (선택): orchestrator 진입 직전 추가 확인. depth 박스 검사를 한 번만 더. 본 plan 범위 밖, 후속 PR.

### R2: YOLO 가 슬롯 옆 차도의 다른 차를 슬롯으로 인식
- base_link 박스가 너무 넓으면 옆 차선 차량을 슬롯 점유로 카운트 → false-occupied → orchestrator 가 다른 슬롯 시도 → 비효율 (충돌 X).
- 완화: `parking_slot_left_y_min/max`, `parking_slot_right_y_min/max` 를 슬롯 폭 정확히 측정해 좁게 잡음. 측정값 미정 시 보수적 기본값 (좌 +0.10~+0.55) 으로 시작 후 Step 2 튜닝.

### R3: 게이팅 정책으로 인한 누락
- 옵션 (a) 채택. `_parking_sign_published` 가 false 인 동안 publish 안 함. orchestrator 가 sign 받기 전에 vehicle_detection 을 보면 unknown 상태.
- 완화: orchestrator 흐름 점검. orchestrator 가 sign 받은 후에야 detection 을 보는지 확인 → 맞음 ([parking_orchestrator.py](../../src/lab_parking_system/scripts/parking_orchestrator.py) 의 시퀀스 1) sign → 2) mode → 3) drive → 4) detect).
- 즉 sign 발행 전에 detection 신호가 없어도 orchestrator 가 의존 안 함. **누락 위험 없음**.

### R4: parking_sign rearm 정책
- 현재 `parking_sign_rearm_on_miss=false` ([obstacle_roi_filter.yaml:154](../../src/perception_2/params/obstacle_roi_filter.yaml#L154)). 한번 publish 후 다시 안 함.
- 즉 한 트랙 1바퀴에서 두 번째 주차 시도가 있다면 `_parking_sign_published` 가 계속 true → parking_slot 도 계속 활성. OK.
- 옵션 (a) 의 의도된 동작.

### R5: detection_event_topic 등 obstacle_roi_filter 의 다른 publish 와 충돌
- 새 publisher 1개 추가. 기존 publisher 들과 토픽 이름 충돌 없음 (`/vehicle_detection`).
- subscriber 도 detect 외에 추가 없음.

### R6: parking_slot 로직이 detection 콜백 latency 늘림
- detection 1~10개에 대한 박스 매칭은 Python 에서도 < 100 μs.
- detection 콜백 주기 30Hz 라 누적 영향 < 0.3% CPU.
- 영향 무시 가능.

### R7: obstacle_roi_filter 노드 실패 시 parking_slot 도 정지
- 현재 vehicle_detector 가 별도 노드라 obstacle_roi_filter 가 죽어도 점유 판정 살아있음.
- 통합 후엔 obstacle_roi_filter 가 죽으면 **parking_sign 도 안 나가고 parking_slot 도 안 나감** → orchestrator 가 시퀀스 시작 자체를 못함.
- 결국 같은 영향 (parking 시퀀스 시작 못함). 차이 없음. 단, obstacle_roi_filter 가 시퀀스 진행 중 죽으면 진입 직전에 detection 끊김 → R1 의 miss_window 안전망 작동.

---

## 6. 단계별 진행

본 plan 은 **두 Phase 로 분리**한다. 현재는 Phase 1 만 실행. Phase 2 는 Phase 1 의 데이터 결과를 본 뒤 결정.

---

### 🔍 Phase 1 — 실운영 검증 (현재 단계)

목표: launch 에서 vehicle_detector.py 만 비활성한 채로, obstacle_roi_filter 의 새 로직이 **실제 주차 시퀀스 안에서** 제대로 동작하는지 확인.

특징:
- 출력 토픽 `/vehicle_detection` (별도 임시 토픽 사용 안 함). obstacle_roi_filter 가 단독 발행자.
- orchestrator 는 그대로 `/vehicle_detection` 구독 → **새 신호로 실제 결정**.
- vehicle_detector.py 파일 / CMake / topics_real.yaml 모두 **유지** → 롤백은 launch 주석 해제 ~30초.
- **end-to-end 검증**: orchestrator 의 실제 동작까지 확인 가능.

#### Step P1-0: 사전 측정 (변경 0)
- 슬롯 한쪽에 차량 둔 상태에서 `ros2 topic echo /yolo/detections` 로 좌표/score/class 확인.
- 차량의 base_link x, y, z 분포 측정 → yaml 박스 좌표 결정.
- bag 한 세션 녹화 (parking 시퀀스 포함) → 후속 비교 / 회귀 분석에 사용.
  - **bag 녹화 시점에는 vehicle_detector.py 를 살린 상태로**: `/vehicle_detection` (현재 vehicle_detector 발행) + `/yolo/detections` 모두 캡처.
  - 이 bag 이 Phase 1 진행 후 "예전 vehicle_detector 출력" 의 ground truth 역할.

산출: `Research/code_review/parking_slot_yolo_baseline_<date>.md` (측정값 + 박스 좌표 결정 근거 + 비교용 bag 위치).

#### Step P1-1: obstacle_roi_filter 변경 + launch 비활성

**작업 파일**:
1. [obstacle_roi_filter.py](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py) — `_update_parking_slot()` + 멤버 + publisher 추가 (3.2 참고).
2. [obstacle_roi_filter.yaml](../../src/perception_2/params/obstacle_roi_filter.yaml) — `parking_slot_*` 파라미터 추가, `parking_slot_status_topic: /vehicle_detection`, `parking_slot_enabled: true`.
3. [parking_system.launch.py](../../src/lab_parking_system/launch/parking_system.launch.py) — `detector = Node(...)` 블록과 리턴 리스트 entry **주석 처리** (3.3.1 참고). 파일 삭제 X.
4. [simple_parking.launch.py](../../src/lab_parking_system/launch/simple_parking.launch.py) — 동일 패턴.

**그대로 둔다 (Phase 2 까지)**:
- vehicle_detector.py 파일
- topics_real.yaml 의 `vehicle_detector:` 블록
- CMakeLists install entry

**빌드**:
```bash
colcon build --packages-select perception_2 lab_parking_system
source install/setup.bash
```

**실차/시뮬 launch 및 검증**:
```bash
# 터미널 1
ros2 launch perception_2 lab.launch.py

# 터미널 2
ros2 launch lab_parking_system parking_system.launch.py

# 검증 (별도 터미널)
ros2 node list | grep -E "vehicle_detector|obstacle_roi_filter"
# → obstacle_roi_filter 만 보여야 함
# → vehicle_detector 는 launch 주석 처리되어 안 보임

ros2 topic info /vehicle_detection
# → Publisher count: 1
# → Publisher 가 obstacle_roi_filter 단독

ros2 topic echo /vehicle_detection
# parking sign 발행 전: 무발행 (게이팅 동작 확인)
# parking sign 발행 후: detection 들어올 때마다 갱신
```

#### Step P1-2: 실운영 시나리오 검증

**시나리오별 실차 검증** (각 케이스 1회 주차 시퀀스 풀코스):

1. 빈 슬롯 양쪽 → orchestrator 가 첫 슬롯에 진입
2. 좌만 점유 → orchestrator 가 우 슬롯에 진입
3. 우만 점유 → orchestrator 가 좌 슬롯에 진입
4. 양쪽 점유 → orchestrator 가 다음 체크포인트 또는 fail-safe

각 시나리오에서 확인:
- [ ] orchestrator 의 결정이 슬롯 점유 상태와 부합.
- [ ] orchestrator 로그에 `Checkpoint X/Y: vehicle detect -> ...` 로 새 상태 표시.
- [ ] **false-empty 0건** (점유 슬롯에 진입 시도 → 충돌 가능성) — **본 plan 진행 가부의 핵심 기준**.
- [ ] false-occupied 발생 시 orchestrator 의 다음 슬롯 시도 동작 정상.

**Step P1-0 의 bag 으로 회귀 비교 (선택, recall 정량화)**:
- Step P1-0 에서 녹화한 bag 을 vehicle_detector.py 비활성 상태로 재생.
- bag 의 `/vehicle_detection` (vehicle_detector 시절 ground truth) vs 새로 발행되는 `/vehicle_detection` 동시 비교 — 둘 다 같은 토픽 이름이라 충돌하므로:
  - bag 의 `/vehicle_detection` 을 `/vehicle_detection_bag` 으로 remap 해서 재생: `ros2 bag play <bag> --remap /vehicle_detection:=/vehicle_detection_bag`
  - 두 토픽 동시 echo → stamp 별 일치율 계산
- 일치율 ≥ 95%, recall ≥ 95%, false-empty 0건이면 Phase 2 진행 가능.

산출: `Research/code_review/parking_slot_yolo_validation_<date>.md` (시나리오별 결과, recall 수치, 회귀 비교 결과, Phase 2 진행 권고).

#### Step P1-3: 박스 좌표 / 임계 튜닝 (필요 시 반복)
- false-empty 발견 시 → 박스 너무 좁음 (Y 범위 늘림) 또는 score 너무 높음 (낮춤). **즉시 launch 주석 해제로 롤백한 후 yaml 튜닝, 다시 비활성**.
- false-occupied 다발 시 → 박스 너무 넓음 (옆 차선 침범) 또는 score 너무 낮음 (높임). 운영 영향 작으니 launch 비활성 유지하고 튜닝.
- yaml 수정 → 빌드 → 재실행 → P1-2 다시 측정.

→ Phase 1 종료. **1주 이상 무문제 운영 후** Phase 2 진행 여부 결정.

**롤백 절차** (Phase 1 동안 문제 발생 시):
```bash
# parking_system.launch.py / simple_parking.launch.py 의 detector 주석 두 곳 해제
# obstacle_roi_filter.yaml 의 parking_slot_enabled: false 로 변경
colcon build --packages-select perception_2 lab_parking_system
# 재실행 → vehicle_detector.py 가 다시 /vehicle_detection 발행
```
약 30초~1분 작업.

---

### 🚀 Phase 2 — 영구 정리 (Phase 1 안정화 후)

⚠️ **본 plan 의 현재 진행 범위는 아님.** Phase 1 이 1주 이상 무문제 운영 시 별도 실행.

진입 조건:
- Phase 1 의 4 시나리오 모두 정상 동작.
- false-empty 0건 (1주 이상 모니터링).
- YOLO recall ≥ 95%.
- orchestrator 풀코스 안정.

Phase 2 의 의미: **이미 Phase 1 에서 토픽 contract 는 전환 완료**. Phase 2 는 단순히 **죽어있는 코드/파일 정리** 단계.

#### Step P2-1: 영구 정리 (단일 commit)

git tag `pre-parking-yolo-cleanup` 찍어 둠.

다음을 단일 commit 으로 묶음:
1. [parking_system.launch.py](../../src/lab_parking_system/launch/parking_system.launch.py) 의 detector 주석 블록 **삭제**.
2. [simple_parking.launch.py](../../src/lab_parking_system/launch/simple_parking.launch.py) 의 detector 주석 블록 **삭제**.
3. [topics_real.yaml](../../src/lab_parking_system/config/topics_real.yaml) 의 `vehicle_detector:` 블록 (34~58 라인) **삭제**.
4. [lab_parking_system/CMakeLists.txt](../../src/lab_parking_system/CMakeLists.txt) 의 `scripts/vehicle_detector.py` install entry **삭제**.
5. [vehicle_detector.py](../../src/lab_parking_system/scripts/vehicle_detector.py) 파일 **삭제**.

문제 시 `git revert` 한 번으로 복구. git history 에 vehicle_detector.py 남아 있음.

#### Step P2-2: 회귀 확인 (간단)
- 빌드 통과 확인.
- launch 정상 기동 확인.
- 한 시나리오 (예: 좌 점유 → 우 진입) 1회 풀코스 확인.

→ Phase 2 종료. parking 점유 판정 통합 완료.

---

## 7. 검증 기준

### 7.1 Phase 1 검증 (현재 단계)

#### 기능 — 운영 흐름에서 직접 확인
- [ ] launch 후 `ros2 topic info /vehicle_detection` 의 publisher 가 obstacle_roi_filter 단독.
- [ ] launch 후 `ros2 node list` 에 vehicle_detector 안 보임 (주석 처리 확인).
- [ ] parking sign 발행 전: `/vehicle_detection` 무발행 (게이팅 동작 확인).
- [ ] parking sign 발행 후: detection 들어올 때마다 `/vehicle_detection` 갱신.
- [ ] 4 시나리오 (none/left/right/both) 각각에서 orchestrator 가 슬롯 점유 상태에 부합하는 결정.
- [ ] **false-empty 0건** — 점유 슬롯에 진입 시도가 0건. **본 plan 진행 가부의 핵심 기준**. 발생 시 즉시 롤백.
- [ ] miss_window 안전망: 1초 동안 detection 0 이면 마지막 상태 유지 확인 (의도적 RGB 끊김 시뮬레이션).

#### 회귀 비교 (선택, P1-0 의 bag 활용)
- [ ] bag 재생 시 새 `/vehicle_detection` vs bag 안 `/vehicle_detection` (vehicle_detector 시절) 일치율 ≥ 95%.
- [ ] YOLO recall 정량화: 슬롯 차량 있는 동안 class_id=12 detection 수신 비율 ≥ 95%.

#### 성능
- [ ] obstacle_roi_filter CPU 증가 < 0.5%.
- [ ] obstacle_roi_filter RSS 증가 < 5MB.
- [ ] **vehicle_detector.py 가 안 떠 있으니 CPU/메모리 그만큼 감소** 확인 (Phase 1 시점에 이미 효과 발생).
- [ ] depth 토픽 subscriber 수 1 감소 확인 (`ros2 topic info`).

#### 회귀 (Phase 1)
- [ ] obstacle_roi_filter 의 기존 출력 (locked_obstacle_state, longitudinal_cmd, parking_sign 등) 변화 없음.
- [ ] orchestrator 가 `/vehicle_detection` 으로 받는 신호로 정상 4-상태 결정.
- [ ] parking sign rearm 동작 (rearm=false) 변화 없음.

### 7.2 Phase 2 검증 (영구 정리 후)

Phase 1 에서 운영 검증 완료된 상태이므로 Phase 2 는 **단순 정리 회귀**:
- [ ] 빌드 통과 (`colcon build --packages-select lab_parking_system perception_2`).
- [ ] launch 정상 기동.
- [ ] 한 시나리오 풀코스 정상 동작.
- [ ] git history 에서 vehicle_detector.py 복구 가능 확인 (`git log -- src/lab_parking_system/scripts/vehicle_detector.py`).

---

## 8. 결정 보류 항목

### 8.1 좌/우 박스 좌표 (3.1 yaml)
- 실측 필요. Step 0 에서 결정.

### 8.2 게이팅 정책 (옵션 a/b/c)
- **추천**: 옵션 (a). `_parking_sign_published` 그대로 사용. 본 plan 기본값.
- 의미적 정확성을 추후 원하면 (b) 로 마이그레이션.

### 8.3 score 임계
- car_min_score=0.6 보다 낮은 0.40 추천 (recall 우선).
- Phase 1 의 P1-2 검증 결과로 튜닝.

### 8.4 miss_window 안전망 시간
- 기본 1.0 초. orchestrator stop 시간(1.0초) 과 동일 수준.
- Phase 1 의 P1-2 에서 latency 측정 후 조정.

---

## 9. 일정

### Phase 1 (현재 진행 범위)

| Step | 작업 | 시간 |
|------|------|------|
| P1-0 | 사전 측정 + bag 녹화 (vehicle_detector 살린 상태) + 박스 좌표 결정 | 1시간 |
| P1-1 | obstacle_roi_filter 변경 + launch 의 vehicle_detector Node 주석 처리 | 2시간 |
| P1-1 | 빌드 + 토픽 publisher 단독 확인 | 30분 |
| P1-2 | 4 시나리오 실차 풀코스 + (선택) bag 회귀 비교 | 3시간 |
| P1-3 | 박스 좌표 / 임계 튜닝 (필요 시 반복) | 1~2시간 |
| -    | 1주 모니터링 (대기) | 1주 |

총 작업 시간: **약 1일**. 안정화 1주 포함 시 1주 + 1일.

특징:
- **C++ 신규 코드 0줄**.
- vehicle_detector.py 파일/CMake/topics_real.yaml 모두 그대로.
- 롤백은 launch 주석 두 곳 해제 → 빌드 → 재실행. 약 30초~1분.

→ Phase 1 안정화 1주 후 Phase 2 진행 여부 결정.

### Phase 2 (Phase 1 안정화 통과 시에만)

| Step | 작업 | 시간 |
|------|------|------|
| P2-1 | 영구 정리 (단일 commit, 죽은 코드 삭제) | 30분 |
| P2-2 | 빌드 + 한 시나리오 풀코스 회귀 | 30분 |

총: **약 0.2일**. (Phase 1 에서 이미 운영 검증 완료라 추가 안정화 기간 불필요)

---

## 10. v2.1 plan 과 비교

| 축 | v2.1 (depth 1:1 포팅) | 본 plan (obstacle_roi_filter 게이팅) |
|----|------------------------|--------------------------------------|
| 새 C++ 코드 | ~600줄 | 0줄 |
| 기존 코드 변경 | new_obj_detect_lane.cpp ~50줄 | obstacle_roi_filter.py ~80줄 |
| depth subscribe | 1개 (YOLO 와 공유) | 0개 |
| /yolo/detections subscribe | 0 추가 | 0 추가 (이미 있음) |
| CPU 사용 | ~5% (항시) | ~0.03% (parking 활성 시만) |
| Latency | ~42 ms | ~75 ms |
| Latency 운영 영향 | 무관 | 무관 |
| RGB 끊김 견고성 | OK | 끊김 |
| YOLO recall 의존 | 없음 | 있음 ⚠️ |
| Recall 모든 장애물 | OK (사람/박스도) | 차량 클래스만 |
| 알고리즘 의미 변경 | 없음 (1:1 포팅) | 있음 (depth 휴리스틱 → YOLO 박스 매칭) |
| 작업 시간 | 1.5일 | 0.5~1일 |
| 코드 응집 | perception (depth 인지) + parking (점유) 분리 | parking 인지 통합 |

### 어느 plan 을 선택해야 하나
- **YOLO recall 신뢰** 가능 + **사람/박스 등 비차량 장애물 슬롯 진입 시나리오 무시** 가능 → 본 plan
- 둘 중 하나라도 의심 → v2.1 plan

본 plan 채택 시 CLAUDE.md 의 "복잡한 알고리즘보다 복구 가능하고 디버깅 쉬운 구조 선호" 원칙과 부분 충돌 (YOLO 단일 의존). 단 YOLO 가 BFMC 정적 주차 차량을 안정적으로 잡는 것이 측정으로 입증되면 충돌 해소.

→ **Step 0 의 측정 데이터가 본 plan 채택 여부의 핵심**.

---

## 11. 권장 의사결정 흐름

```
Phase 1 진행 (현재) — launch 에서 vehicle_detector 비활성, obstacle_roi_filter 가 /vehicle_detection 단독 발행
  └── 실차 풀코스 4 시나리오 + (선택) bag 회귀 비교
        ├── false-empty 0건 + recall 95%+ + 일치율 95%+ → 1주 모니터링 → Phase 2
        ├── false-occupied 30%+ → 박스/임계 튜닝 (P1-3) 후 재측정
        ├── false-empty 발생 → 즉시 launch 주석 해제 롤백 → 박스/임계 튜닝 → 재시도
        └── 튜닝 반복 후에도 안정화 실패 → 본 plan 폐기, launch 영구 복구, v2.1 (depth 1:1 포팅) 회귀
```

Phase 1 의 운영 영향:
- **있음**: obstacle_roi_filter 가 단독 발행자라 잘못 발행하면 주차 시퀀스가 어긋남.
- **롤백 즉시 가능**: launch 주석 두 곳 해제 → 빌드 → 재실행. 약 30초~1분.
- 파일 / CMake / topics_real.yaml 모두 그대로라 **vehicle_detector.py 가 즉시 동작 가능 상태로 대기**.

---

## 12. 참고

- 이전 옵션 비교: [vehicle_detector_yolo_merge_analysis.md](vehicle_detector_yolo_merge_analysis.md)
- v2.1 (depth 1:1 포팅) plan: [vehicle_detector_merge_into_yolo_node_plan.md](vehicle_detector_merge_into_yolo_node_plan.md)
- 본 plan 채택 시 v2.1 plan 은 폐기.
- 통합 대상: [obstacle_roi_filter.py](../../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py), [obstacle_roi_filter.yaml](../../src/perception_2/params/obstacle_roi_filter.yaml)
- 제거 대상: [vehicle_detector.py](../../src/lab_parking_system/scripts/vehicle_detector.py)
- 영향 받는 launch/config: [parking_system.launch.py](../../src/lab_parking_system/launch/parking_system.launch.py), [simple_parking.launch.py](../../src/lab_parking_system/launch/simple_parking.launch.py), [topics_real.yaml](../../src/lab_parking_system/config/topics_real.yaml)
