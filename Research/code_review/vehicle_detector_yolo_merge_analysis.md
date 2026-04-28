# vehicle_detector ↔ new_obj_detect_lane 통합 방향성 분석

작성일: 2026-04-28
대상 파일:
- [src/perception_2/src/new_obj_detect_lane.cpp](../../src/perception_2/src/new_obj_detect_lane.cpp) (`YoloPathFusionNode`)
- [src/lab_parking_system/scripts/vehicle_detector.py](../../src/lab_parking_system/scripts/vehicle_detector.py) (`VehicleDetector`)

---

## 1. 문제 상황 요약

현재 두 노드가 **같은 depth / camera_info 토픽을 동시에 subscribe** 하고 있습니다.

| 항목 | `new_obj_detect_lane` (C++) | `vehicle_detector` (Python) |
|------|------------------------------|-----------------------------|
| RGB 토픽 | `cfg_.rgb_topic` (compressed) | 사용 안함 |
| Depth 토픽 | `cfg_.depth_topic` | `/camera/aligned_depth_to_color/image_raw` |
| CameraInfo | `cfg_.camera_info_topic` | `/camera/color/camera_info` |
| QoS | `KeepLast(5).best_effort()` | `KeepLast(10).best_effort()` |
| 좌표계 변환 | `YoloFrameTransform` (height, pitch, x/y/z) | `cam_tx/ty/tz, cam_pitch` 직접 행렬 계산 |
| 결과 | `Detection3DArray` (base_link, class_id 포함) | `String` `"left"/"right"/"both"/"none"` |
| 추론 | YOLO TensorRT (12 class) | 없음, depth 비율 휴리스틱 |
| 실행 위치 | `perception_2` 패키지 | `lab_parking_system/scripts` |

Jetson Orin Nano 환경에서 **depth(aligned)는 한 프레임당 1280x720 또는 848x480 정도이고, 두 번 subscribe 되면 DDS copy + cv_bridge 변환 + 메모리 캐시 압박**이 발생합니다. 특히 vehicle_detector는 Python(numpy)이라서 depth 메모리를 numpy로 한 번 더 복사합니다.

---

## 2. 두 노드의 역할 분석

### 2.1 `YoloPathFusionNode` (이하 YOLO 노드)
- 의미적(semantic) detection: class_id, score, base_link xyz 까지 만들어서 publish.
- 워커 스레드 + 동기 버퍼로 RGB/Depth/CameraInfo를 짝짓는 구조.
- 출력 다양화: Detection3DArray(base/map), JSON string, markers, debug image, map_xy.
- 무거운 노드(TensorRT). RGB가 들어와야 추론하므로 **depth-only 사용 케이스에는 의미 없음**.

### 2.2 `VehicleDetector` (이하 주차 노드)
- **고정 좌/우 ROI**(이미지 width의 0~28%, 72~100% × 높이의 50~100%)에서 base_link 전방거리 `Xb` 분포를 보고 점유 판정.
- YOLO 같은 학습 모델 없이, **순수 기하/통계 기반**.
  - `detect_min_xb=0.40`, `max=1.00` 사이 비율 ≥ `occupancy_ratio=0.20`
  - adaptive ground filter (percentile 25 + margin 0.05m) 로 바닥 제거
- 출력은 단 하나의 상태 문자열. orchestrator가 이걸로 빈 슬롯 선택.
- **모델 실패에 강함**: 차량이 잘려 보여도, YOLO가 못 잡아도, depth만 있으면 동작.
- 단점: 의미가 없음. 사람/박스/벽이 ROI에 들어가도 "occupied"로 판정.

### 2.3 핵심 인사이트
두 노드는 **목적이 다릅니다**.
- YOLO 노드: "어디에 무엇이 있는가" (장애물 회피, 표지/신호 인식, 일반 obstacle map)
- 주차 노드: "지정된 두 슬롯이 차 있는가" (parking orchestrator의 단일 비트 신호)

겹치는 건 **입력 파이프(depth + intrinsics + extrinsics) 뿐**, 출력 의미는 별개입니다.

---

## 3. 합치는 방향 후보 비교

### 옵션 A. 완전 통합 — 주차 노드를 YOLO Detection3DArray consumer로 변경
- 주차 노드가 depth 대신 `/yolo/detections` 를 subscribe.
- 좌/우 슬롯의 base_link XY 박스에 `class_id == vehicle` detection이 들어왔는지 검사.
- **장점**
  - depth 중복 subscribe 제거.
  - 의미 있는 판정 (사람/벽 무시).
  - 주차 노드가 가벼워짐 (numpy 연산 사라짐).
- **단점/리스크**
  - YOLO가 못 잡으면 점유 신호 자체가 사라짐. 작은 1/10 차량이 ROI 가장자리에 잘려 들어왔을 때 YOLO recall이 낮으면 빈 슬롯으로 오판 → 충돌.
  - YOLO 노드가 죽거나 RGB 끊기면 주차 시스템 전체가 멈춤. 실차에서는 흔한 실패 모드.
  - YOLO 추론 hz가 depth 보다 낮음(특히 `process_every_n_frames > 1` 설정 시). 주차 진입 직전 latency 증가.
  - "일단 안 보여도 멈춰야 한다"는 안전 보수적 정책과 충돌.

### 옵션 B. depth만 공유, 노드는 분리 (경량 통합)
- depth/caminfo를 한 번만 subscribe 하고 다른 노드들은 **재발행된 결과**(혹은 nodelet/component composition)로 받는다.
- 두 가지 구현 방식:
  1. **Component composition**: 두 노드를 같은 process에 묶고 intra-process comm 사용 → DDS 시리얼라이즈/카피 제거. ROS 2에서 `ComposableNodeContainer` 로 가능. 단, `vehicle_detector`는 Python이라 intra-process 효과가 제한적.
  2. **Python → C++ 포팅 후 component**: 주차 노드를 C++로 옮겨 perception_2 안에 component로 넣고 YOLO 노드와 같은 container에서 실행. depth shared_ptr 그대로 재사용 가능.
- **장점**
  - 의미 분리는 유지(안전성↑), 자원만 절약.
  - YOLO 죽어도 주차 detector는 살아있음.
- **단점**
  - Python 코드를 C++로 옮기는 비용 (numpy → cv::Mat / Eigen).
  - 단순 "dedupe"라면 효과가 크지 않을 수 있음. 실제 부하 측정 먼저 필요.

### 옵션 C. 하이브리드 — depth 기반은 유지 + YOLO를 보조 confirm
- 주차 노드는 지금처럼 depth로 1차 점유 판정.
- 추가로 `/yolo/detections` 를 subscribe해서 같은 ROI에 vehicle class 가 있으면 confidence 가중.
- 출력 포맷 확장: `"left:depth+yolo"`, `"right:depth_only"` 같은 디버그 디테일 채널은 이미 있음.
- **장점**
  - 안전(보수적). depth가 못 보면 YOLO가 보완하고, 둘 다 일치할 때 가장 신뢰.
  - 주차 결정 로직(orchestrator) 변경 최소.
- **단점**
  - depth subscribe 중복은 여전히 남음 (옵션 B와 결합해야 완전 해소).
  - 코드 복잡도 약간 증가.

### 옵션 D. 합치지 않음 (현상 유지)
- 두 노드가 다른 패키지에 사는 게 자연스럽다고 보고 그대로 둠.
- depth 중복 subscribe는 ROS 2 intra-process가 아니어도 같은 호스트에서는 zero-copy 또는 shared memory transport (FastDDS shm) 가 자동으로 적용될 수 있음. **실제 추가 비용 측정이 우선**.

---

## 4. 권장 방향

> **옵션 B(경량) + 옵션 C(논리 보강) 의 단계적 조합**

### 4.1 단기 (이번 sprint, 코드 변경 최소)
1. **부하 실측 먼저**. `top -H -p $(pgrep vehicle_detector)` 와 `ros2 topic hz /camera/aligned_depth_to_color/image_raw` 로 실제로 두 번 subscribe가 문제인지 확인. Jetson에서 의미 있는 차이가 없으면 통합 작업 자체가 over-engineering.
2. 만약 부하가 크면, 주차 노드의 ROI 정의(`roi_y_min_ratio` 등)를 유지한 채 **process_every_n_frames** 같은 thinning 파라미터를 주차 노드에도 추가. (vehicle_detector.py:251 `depth_callback` 가 매 프레임 실행 중)
3. CLAUDE.md 원칙대로 **작은 patch 우선**: 두 노드 좌표 변환식이 수식적으로 동일한지 검증하고, 둘 다 같은 extrinsic yaml을 읽도록 정리 (지금 perception_2는 `cam_height/cam_pitch/cam_x/y/z`, 주차는 `cam_tx/ty/tz/cam_pitch`로 키 이름이 다름). 키만 맞춰도 calibration drift 위험이 줄어듭니다.

### 4.2 중기 (안정화 후)
4. **옵션 C 도입**: 주차 노드가 `/yolo/detections`(Detection3DArray, base_link) 를 추가 subscribe. 좌/우 ROI를 base_link XY 박스로 정의해놓고, vehicle class detection이 그 박스에 들어오면 `close_ratio` 와 OR/AND 결합.
   - 입력 토픽 추가만이라 기존 동작은 보존. YOLO 끊겨도 depth path가 살아있음.
   - 결정 정책은 `parking_orchestrator` 가 아니라 `vehicle_detector` 안에서 끝내야 함. (출력 토픽 계약 `/vehicle_detection` 유지)

### 4.3 장기 (필요할 때만)
5. 부하가 진짜 병목이면 **옵션 B(2)**: vehicle_detector를 C++로 포팅하고 perception_2의 component container에 합쳐 depth shared_ptr 직접 공유. 이건 Python 디버깅 편의성을 잃는 변경이라 명확한 측정값이 있을 때만 진행.

### 4.4 권장하지 않는 방향
- **옵션 A (완전 통합)**: Jetson에서 YOLO recall이 못 잡는 경우가 충분히 있어서, 주차 슬롯 점유 판정을 단일 모델 신호에만 의존하면 위험합니다. CLAUDE.md "복잡한 알고리즘보다 복구 가능하고 디버깅 쉬운 구조" 원칙과 정면으로 충돌.

---

## 5. 통합 시 주의해야 할 사항 (어떤 옵션이든)

### 5.1 Extrinsic 일관성
지금 두 노드 모두 camera_link → base_link 변환을 **하드코딩된 파라미터**로 들고 있습니다. yaml 분리되어 있어서 한쪽만 캘리브레이션을 갱신하면 시스템이 어긋납니다.
- 추천: TF tree(`base_link → camera_link → camera_color_optical_frame`)를 신뢰하고, 두 노드 모두 TF lookup으로 변환하도록 통일. 단, CLAUDE.md "global pose는 흔들릴 수 있음" 원칙대로 정적 TF만 사용 (camera는 차체 고정이라 static_transform_publisher 면 충분).

### 5.2 토픽 계약
- `/vehicle_detection` (String "left|right|both|none")은 `parking_orchestrator.py:90` 와 `simple_parking_orchestrator.py:102` 에서 그대로 소비됩니다. **출력 contract는 절대 깨면 안 됨**.
- YOLO 노드는 detection 외에도 marker, debug image, map_xy 같은 부가 출력을 갖고 있어서 한 노드에 모두 욱여넣으면 책임이 너무 많아집니다.

### 5.3 QoS
양쪽 다 BEST_EFFORT지만 depth(20Hz~30Hz) 와 CameraInfo(latched-like)는 다릅니다. 통합 시 CameraInfo는 `transient_local` 로 받으면 startup race가 줄어듭니다.

### 5.4 timing
YOLO 노드는 RGB 기준으로 frame을 짝짓고, 주차 노드는 depth 들어올 때마다 즉시 처리. 옵션 A/C에서 detection을 consume할 때 stamp 기반 매칭이 필요합니다 (지금 YOLO 출력 stamp는 RGB stamp).

---

## 6. 결론

- **두 노드는 입력만 같지 출력 의미는 다릅니다**. 완전 통합(옵션 A)은 리콜 실패 시 안전 문제를 만들고, 디버깅 난이도도 올라가서 비추천.
- 우선은 **실제 부하를 측정**해서 통합이 정말 필요한지부터 판단. 측정 없이 큰 리팩토링을 하지 마세요 (CLAUDE.md "큰 리팩토링보다 작은 patch 우선").
- 통합이 필요하다고 결론 나면, **출력 토픽 계약은 유지**한 채 ① extrinsic 단일화 → ② YOLO detection을 보조 신호로 활용(옵션 C) → ③ 부하가 여전히 문제면 component composition(옵션 B-2) 순서로 진행.
- 단일 모델 의존(옵션 A)으로 가지 마세요. 1/10 스케일에서 YOLO miss는 흔하고, 주차 slot 점유 오판은 곧 충돌입니다.

---

## 7. 검증 방법 (실차 기준)

1. `ros2 topic hz /camera/aligned_depth_to_color/image_raw` — depth 입력 안정성 확인.
2. `ros2 node info /vehicle_detector`, `/yolo_path_fusion_node` 로 subscriber 카운트 확인.
3. Jetson `tegrastats` 로 통합 전/후 CPU·GPU·MEM 사용량 비교.
4. 빈 슬롯 / 한쪽만 점유 / 양쪽 점유 / 사람이 ROI에 서있는 경우 4가지 시나리오에서 `/vehicle_detection` 출력이 일관되는지 확인.
5. RGB 입력만 끊은 상태(예: YOLO 노드 down)에서 주차 시퀀스가 여전히 안전하게 동작하는지 — 옵션 A를 선택하지 말아야 하는 이유의 회귀 테스트.
