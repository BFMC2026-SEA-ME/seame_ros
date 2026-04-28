# vehicle_detector → YoloPathFusionNode 통합 상세 계획 (v2.1)

작성일: 2026-04-28
상태: 계획 (구현 전)

v2.1 변경점 (현재):
- **알고리즘 의미 변경 없음**. vehicle_detector.py 의 검증된 동작을 C++ 로 1:1 포팅. 파라미터, 좌/우 분리 방식, occupancy_ratio, adaptive ground 모두 그대로.
- 의미 개선 (base_link Y 박스, 절대 픽셀 임계 등) 은 **별도 후속 PR** 로 분리.
- /vehicle_detection/detail 토픽 발행 제거 (debug-only 였음, RCLCPP_INFO_THROTTLE 로그로 대체).

v2 변경점 (이전):
- parking 경로를 YOLO 워커와 **완전 분리**된 독립 스레드로 구현 (depth-only).
- `process_every_n_frames`, RGB decode 실패, YOLO subscriber gating 의 어느 것에도 영향받지 않음.
- 임시 토픽 `/vehicle_detection_v2` 단계 폐지. launch flag 토글로 직접 전환.

---

## 0. 한 줄 요약

[vehicle_detector.py](../../src/lab_parking_system/scripts/vehicle_detector.py) 의 depth ROI 점유 판정 로직을 C++ `ParkingSlotChecker` 로 포팅해 [new_obj_detect_lane.cpp](../../src/perception_2/src/new_obj_detect_lane.cpp) 안에 **독립된 parking worker thread** 형태로 추가한다. YOLO 추론 경로(RGB stamp 기반 worker_loop)와 **메모리/스레드/스킵정책 모두 독립**. 출력 토픽 `/vehicle_detection` contract 그대로.

---

## 1. 목적과 범위

### 1.1 목적
- depth, caminfo 토픽 중복 subscribe 제거 (subscriber 2개 → 1개).
- depth → cv::Mat 변환을 한 번만 수행.
- 카메라 extrinsic 파라미터를 한 곳에서 관리.
- Python numpy 메모리 압박 제거.
- **parking 점유 판정의 동작 보장 강화**: YOLO 경로와 무관하게 depth만 들어오면 항상 출력.

### 1.2 핵심 비기능 요구 (v2 추가)
- **NF1**: parking 출력은 `process_every_n_frames` 와 무관하게 매 depth 프레임 처리.
- **NF2**: parking 출력은 RGB 토픽이 끊기거나 RGB decode 실패해도 정상 동작.
- **NF3**: parking 출력은 `/yolo/detections*` 의 subscriber 수와 무관하게 발행.
- **NF4**: parking worker 가 YOLO worker 의 mutex/buffer 와 락 경합 없음.

### 1.3 범위 안
- `ParkingSlotChecker` 클래스 신규.
- `YoloPathFusionNode` 에 **별도 worker thread + 별도 mutex + 별도 condvar** 추가.
- yaml 파라미터 추가.
- launch 토글로 `vehicle_detector` 노드 비활성 + parking 활성을 동시 전환.

### 1.4 범위 밖
- map-frame slot occupancy detector (별도 작업).
- 출력 토픽 이름 변경.
- `parking_orchestrator` 변경.
- Python 노드를 components 로 합치기 (rclcpp ↔ rclpy intra-process 미지원).

---

## 2. 현재 코드의 결합 지점 분석 (v2 핵심)

`process_frame` 안에 점유 판정을 그대로 끼워넣지 않는 이유. 현재 [new_obj_detect_lane.cpp](../../src/perception_2/src/new_obj_detect_lane.cpp) 흐름:

```
on_rgb / on_depth / on_caminfo → push to buffer + notify
worker_thread_ (worker_loop):
  ├── (1) 대기: rgb 또는 depth 또는 caminfo 변화
  ├── (2) gate: rgb_buffer_, depth_buffer_, latest_caminfo_ 모두 있어야 진행          ← RGB 의존
  ├── (3) gate: 마지막 처리한 RGB 와 stamp 비교, 새 RGB 없으면 skip                   ← RGB stamp 기반
  ├── (4) gate: process_every_n_frames 에 따라 skip                                   ← thinning
  └── process_frame():
        ├── (5) gate: needs_processing (모든 publisher 의 subscription_count == 0 이면 return) ← subscriber gating
        ├── (6) RGB decode (실패 시 return)                                            ← decode 의존
        ├── (7) depth decode
        ├── (8) YOLO infer
        └── publish ...
```

이 5개 게이트 중 어느 하나라도 막히면 `process_frame` 끝까지 도달 못함. parking 판정을 (5)~(8) 사이에 넣으면 모두 영향 받음. **(1)(2) 사이에 넣어도 (2) 게이트가 막혀 진입 안 됨**.

→ 결론: parking 은 worker_loop 와 **별개의 진입점/스레드**가 필요.

---

## 3. 타깃 구조

### 3.1 노드 구조 변화
```
[Before]
new_obj_detect_lane_node ─ rgb,depth,caminfo ─→ /yolo/detections ...
vehicle_detector         ─ depth,caminfo     ─→ /vehicle_detection
                                              └→ /vehicle_detection/detail  (debug-only, 제거 대상)

[After]
new_obj_detect_lane_node:
  ├── on_rgb      → rgb_buffer_  ─┐
  ├── on_depth    → depth_buffer_ ─┼─→ worker_thread_ (YOLO 경로) ─→ /yolo/detections ...
  ├── on_caminfo  → latest_caminfo_ ┘
  │
  ├── on_depth (parking 경로 추가) ─┐
  └── on_caminfo (parking 경로 추가)─┴─→ parking_worker_thread_ (depth-only) ─→ /vehicle_detection
                                                                              (디버그 로그는 RCLCPP_INFO_THROTTLE 사용)
```

### 3.2 두 worker 의 격리
| 자원 | YOLO worker | Parking worker | 공유? |
|------|-------------|----------------|-------|
| Thread | `worker_thread_` | `parking_worker_thread_` (NEW) | 분리 |
| Mutex | `data_mutex_` | `parking_mutex_` (NEW) | 분리 |
| Condvar | `worker_cv_` | `parking_cv_` (NEW) | 분리 |
| Depth 버퍼 | `depth_buffer_` (deque, RGB stamp 매칭용) | `parking_latest_depth_` (latest 1개만) | 분리 |
| CameraInfo | `latest_caminfo_` | `parking_latest_caminfo_` (NEW, 별도 캐시) | 분리 |
| Frame transform | `frame_transform_` | 같은 객체 read-only 사용 | 공유 (read) |

`on_depth`, `on_caminfo` 콜백은 **두 경로 모두에 데이터를 push** 한다. 콜백 내부에서 mutex 두 개를 순서대로 잡고(짧은 critical section) 각자에게 넣음. 락 경합 없음.

### 3.3 parking_worker_loop 동작
```
while rclcpp::ok():
  wait on parking_cv_ until parking_pending_ || stop
  pick parking_latest_depth_, parking_latest_caminfo_
  parking_pending_ = false
  release lock

  if depth or caminfo missing: continue
  decode depth → cv::Mat
  call parking_checker_->check(depth, fx, fy, cx, cy, stamp)
  publish String to /vehicle_detection
  RCLCPP_INFO_THROTTLE(1Hz) 로 디버그 정보 로그 (튜닝 기간만)
```

특징:
- **latest-only 정책**: depth가 backlog 쌓일 일 없음. 항상 가장 최근 frame 만 처리.
- **RGB 무관**: rgb_buffer_ 도, RGB decode 결과도 보지 않음.
- **YOLO 추론 비용 무관**: TensorRT init 실패 시에도 parking 만 따로 살아 있음 (R4 대응 가능).
- **subscriber gating 없음**: 점유 판정 결과는 항상 publish. 소비자가 늦게 떠도 문제없음.

### 3.4 NF 충족 매트릭스
| 요구 | 충족 메커니즘 |
|------|---------------|
| NF1 (process_every_n_frames 무관) | thinning 로직은 worker_loop 안에만 존재. parking_worker_loop 에 없음. |
| NF2 (RGB decode/subscribe 무관) | parking_worker 가 rgb_buffer_ 를 절대 안 읽음. |
| NF3 (YOLO subscriber 수 무관) | needs_processing 게이트는 process_frame 안에만 존재. parking 은 자체 publisher 만 사용. |
| NF4 (락 경합 없음) | 별도 mutex/condvar/buffer. |

---

## 4. 핵심 알고리즘 매핑 (vehicle_detector.py → ParkingSlotChecker)

### 4.1 매핑 표 (1:1 포팅 — 알고리즘 의미 변경 없음)

| vehicle_detector.py | ParkingSlotChecker.cpp | 비고 |
|---------------------|------------------------|------|
| `_depth_to_meters()` | YoloDepthProcessor::to_depth_view() 사용 | 기존 코드 재활용 (16UC1 mm / 32FC1 m 동일하게 처리) |
| `_build_rois()` (이미지 픽셀 ROI 좌/우) | 첫 프레임에서 1회 계산, 멤버에 캐시 | **로직 그대로**: 비율 → 픽셀 박스 |
| `roi_depth_to_base_xz()` (Xb, Zb 계산) | per-pixel `optical_to_base()` 의 Xb, Zb 만 사용 | Yb 는 사용 안 함 (Python 과 동일) |
| `valid_depth_min/max` 마스크 | 동일 | 그대로 |
| `Xb ∈ [detect_min_xb, detect_max_xb]` 마스크 | 동일 | 그대로 |
| 좌/우 분리 = 픽셀 x 좌표 | **동일하게 픽셀 x 좌표로 분리** | 그대로 |
| adaptive ground filter (percentile + margin) | **동일 알고리즘 포팅** (`std::nth_element` 사용) | 그대로 |
| `min_object_height_m` 고정 임계 + adaptive 결합 | 동일 | 그대로 |
| `close_ratio ≥ occupancy_ratio` | 동일 | 그대로 |
| 좌/우 occupied → 4-상태 | 동일 | 그대로 |

### 4.2 알고리즘 의미 보존 원칙

**vehicle_detector.py 의 검증된 동작을 비트 단위로 보존하는 것**이 이 PR의 1차 목표. 알고리즘 개선/리팩토링은 본 통합 범위 밖. 이유:

- 실차에서 이미 안정 동작 확인된 휴리스틱.
- 의미 변경 + 통합을 한 번에 하면 회귀 발생 시 원인 이분이 어려움.
- 통합 자체의 가치 (subscriber 중복 제거, 자원 효율) 와 알고리즘 개선은 분리 가능한 작업.

따라서 **C++ 로 옮기되, 같은 입력에 같은 출력**을 목표로 한다. 검증 단계에서 차이가 발견되면 그건 포팅 버그로 간주하고 수정한다 (의도된 차이가 아님).

**후속 개선 항목** (별도 PR 로):
- 좌/우 분리를 base_link Y 박스 기반으로 (yaw/카메라 회전 robust)
- 점유 임계를 절대 픽셀 수 (ROI 크기 변경 robust)
- 점유 상태 hysteresis (깜빡임 흡수)
- adaptive ground percentile 의미 있게 튜닝 (현재 margin=0 이슈)

이 항목들은 [vehicle_detector_yolo_merge_analysis.md](vehicle_detector_yolo_merge_analysis.md) 의 약점 정리에서 식별된 것들로, 통합 안정화 후 별도로 다룬다.

---

## 5. 파일별 변경 명세

### 5.1 새 파일

#### 5.1.1 `src/perception_2/include/perception_2/parking_slot_checker.hpp`
```cpp
#pragma once
#include <opencv2/core.hpp>
#include <string>
#include <cstdint>
#include "perception_2/yolo_frame_transform.hpp"

// vehicle_detector.py 의 파라미터를 1:1 미러
struct ParkingSlotConfig {
  // 픽셀 ROI 비율 (Python _build_rois 와 동일)
  double roi_y_min_ratio;          // ex 0.40
  double roi_y_max_ratio;          // ex 1.00
  double left_x_min_ratio;         // ex 0.00
  double left_x_max_ratio;         // ex 0.25
  double right_x_min_ratio;        // ex 0.75
  double right_x_max_ratio;        // ex 1.00

  // base_link 전방 거리 창 (Python detect_min_xb / detect_max_xb)
  double detect_min_xb;            // ex 0.20
  double detect_max_xb;            // ex 1.00

  // depth 유효 범위 (Python valid_depth_min / valid_depth_max)
  double valid_depth_min;          // ex 0.10
  double valid_depth_max;          // ex 5.00

  // 높이 필터 (Python enable_height_filter / min_object_height_m)
  bool   enable_height_filter;     // ex true
  double min_object_height_m;      // ex -0.01

  // adaptive ground filter (Python enable_adaptive_ground_filter 외)
  bool   enable_adaptive_ground_filter; // ex true
  double ground_percentile;        // ex 8.0
  double ground_margin_m;          // ex 0.00

  // 점유 비율 (Python occupancy_ratio)
  double occupancy_ratio;          // ex 0.03
};

// 디버그 로그용 정보 (RCLCPP_INFO_THROTTLE 출력 + 검증 비교용)
struct ParkingSlotInfo {
  bool   has_data;                 // ROI 안에 유효 픽셀이 있었는가
  double median_xb;                // ROI 중앙값 거리 (m)
  double range_ratio;              // 거리창만 통과한 비율
  double close_ratio;              // 거리+높이 모두 통과한 비율 (occupancy_ratio 와 비교 대상)
  double z_threshold;              // 적용된 Z 임계 (adaptive 결과 포함)
};

struct ParkingSlotResult {
  std::string status;              // "left|right|both|none"
  bool left_occupied;
  bool right_occupied;
  ParkingSlotInfo left_info;
  ParkingSlotInfo right_info;
};

class ParkingSlotChecker
{
public:
  ParkingSlotChecker(ParkingSlotConfig cfg, YoloFrameTransform frame_tf);

  // depth_m: float32 meter cv::Mat (YoloDepthProcessor::to_depth_view 결과 가정)
  ParkingSlotResult check(
    const cv::Mat & depth_m,
    double fx, double fy, double cx, double cy);

private:
  // Python check_occupied_base() 의 C++ 버전. 단일 ROI 처리.
  bool check_slot(
    const cv::Mat & depth_m,
    int x0, int y0, int x1, int y1,
    double fx, double fy, double cx, double cy,
    ParkingSlotInfo & info);

  void init_rois_if_needed(int width, int height);

  ParkingSlotConfig cfg_;
  YoloFrameTransform tf_;

  bool roi_initialized_{false};
  int  left_x0_{0},  left_y0_{0},  left_x1_{0},  left_y1_{0};
  int  right_x0_{0}, right_y0_{0}, right_x1_{0}, right_y1_{0};
};
```

#### 5.1.2 `src/perception_2/src/parking_slot_checker.cpp`
구현 원칙: [vehicle_detector.py:142-228](../../src/lab_parking_system/scripts/vehicle_detector.py#L142-L228) 의 `roi_depth_to_base_xz()` + `check_occupied_base()` 를 한 줄씩 옮긴다.

- `init_rois_if_needed(w, h)`: Python `_build_rois()` 와 동일 식. 첫 프레임에서만 호출, 비율 × 해상도 → int 클램프.
- `check_slot(...)`:
  - ROI 패치 순회 (cv::Mat row pointer 사용).
  - 픽셀별로 `valid_depth_min ≤ d ≤ valid_depth_max` 필터.
  - `Yo_optical = ((v - cy) / fy) * d` 계산 (Python 의 `yc`).
  - `optical_to_base(Xo, Yo, d, ...)` 호출해서 Xb, Yb, Zb 받지만 **Xb, Zb 만 사용** (Python 과 동일).
  - close_mask 1차: `detect_min_xb ≤ Xb ≤ detect_max_xb`. range_ratio 기록.
  - 높이 필터 적용 시:
    - z_threshold = `min_object_height_m`.
    - adaptive 켜져 있으면: close_mask 통과한 픽셀들의 Zb 모아서 percentile 계산 (`std::nth_element`), 표본 < 30 개면 ROI 전체 Zb 로 fallback. floor + margin 으로 z_threshold 갱신.
    - close_mask &= (Zb > z_threshold).
  - close_ratio = close_mask 카운트 / valid_xb 카운트. occupancy_ratio 비교.
- `check(...)`:
  - `init_rois_if_needed(width, height)`.
  - 좌/우 ROI 각각에 `check_slot()` 호출.
  - 좌/우 occupied 조합으로 status 결정 (Python 과 동일 if/elif 체인).
  - ParkingSlotResult 채워서 반환.

대략 ~200줄.

**주의 — percentile 구현 동등성**:
NumPy `np.percentile(..., 8.0)` 과 `std::nth_element` 결과는 보간 방식 차이로 미세하게 다를 수 있음. percentile 위치를 `int idx = std::clamp((int)round(p * (n-1) / 100.0), 0, n-1)` 로 잡고 `nth_element` 로 그 위치 값을 뽑는 방식으로 구현. NumPy 기본 (linear interpolation) 과는 1 픽셀 미만 차이라 occupancy_ratio 판정에는 영향 없음. Step 2 회귀 검증에서 확인.

### 5.2 수정 파일

#### 5.2.1 `src/perception_2/src/new_obj_detect_lane.cpp`

**추가 멤버**:
```cpp
// parking 경로 (depth-only, YOLO 와 완전 분리)
std::unique_ptr<ParkingSlotChecker> parking_checker_;
std::thread parking_worker_thread_;
std::mutex parking_mutex_;
std::condition_variable parking_cv_;
bool parking_pending_{false};
bool stop_parking_worker_{false};
DepthMsg::ConstSharedPtr parking_latest_depth_;
CameraInfoMsg::ConstSharedPtr parking_latest_caminfo_;
rclcpp::Publisher<std_msgs::msg::String>::SharedPtr parking_status_pub_;
```

**디버그 출력은 토픽 발행이 아니라 `RCLCPP_INFO_THROTTLE` 로그로 처리** (이전 v2 의 detail publisher 제거).
근거: `/vehicle_detection/detail` 의 유일한 소비자 [simple_parking_orchestrator.py:386-401](../../src/lab_parking_system/scripts/simple_parking_orchestrator.py#L386-L401) 가 단순 로그 출력 용도로만 사용. 미수신 시 `(detail unavailable)` fallback 이미 존재. 의사결정 로직 영향 0.

**생성자 변경** (기존 worker_thread_ 시작 직후):
```cpp
if (cfg_.parking_slot_enabled) {
  ParkingSlotConfig pcfg = build_parking_config(cfg_);
  parking_checker_ = std::make_unique<ParkingSlotChecker>(pcfg, frame_transform_);
  parking_status_pub_ = create_publisher<std_msgs::msg::String>(
    cfg_.parking_status_topic, 10);
  parking_worker_thread_ = std::thread(
    &YoloPathFusionNode::parking_worker_loop, this);
  RCLCPP_INFO(get_logger(),
    "Parking slot checker enabled (depth-only path). status_topic=%s",
    cfg_.parking_status_topic.c_str());
}
```

**소멸자 변경**:
```cpp
~YoloPathFusionNode() {
  // YOLO worker 종료 (기존)
  { std::lock_guard lock(data_mutex_); stop_worker_ = true; worker_pending_ = true; }
  worker_cv_.notify_all();
  if (worker_thread_.joinable()) worker_thread_.join();
  // parking worker 종료 (NEW)
  if (parking_worker_thread_.joinable()) {
    { std::lock_guard lock(parking_mutex_); stop_parking_worker_ = true; parking_pending_ = true; }
    parking_cv_.notify_all();
    parking_worker_thread_.join();
  }
}
```

**on_depth 변경**:
```cpp
void on_depth(const DepthMsg::ConstSharedPtr msg) {
  // 기존: YOLO 경로 buffer push
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    push_bounded<DepthMsg>(depth_buffer_, msg);
    worker_pending_ = true;
  }
  worker_cv_.notify_one();

  // NEW: parking 경로 latest update
  if (parking_checker_) {
    {
      std::lock_guard<std::mutex> lock(parking_mutex_);
      parking_latest_depth_ = msg;
      parking_pending_ = true;
    }
    parking_cv_.notify_one();
  }
}
```

**on_camera_info 변경**:
```cpp
void on_camera_info(const CameraInfoMsg::ConstSharedPtr msg) {
  // 기존
  { std::lock_guard lock(data_mutex_); latest_caminfo_ = msg; worker_pending_ = true; }
  worker_cv_.notify_one();

  // NEW
  if (parking_checker_) {
    { std::lock_guard lock(parking_mutex_); parking_latest_caminfo_ = msg; }
    // caminfo 단독으로는 trigger 안 함 (depth 들어와야 의미 있음)
  }
}
```

**새 함수 parking_worker_loop**:
```cpp
void parking_worker_loop() {
  while (rclcpp::ok()) {
    DepthMsg::ConstSharedPtr depth_msg;
    CameraInfoMsg::ConstSharedPtr caminfo_msg;
    {
      std::unique_lock<std::mutex> lock(parking_mutex_);
      parking_cv_.wait(lock, [&]() {
        return stop_parking_worker_ || parking_pending_;
      });
      if (stop_parking_worker_) break;
      parking_pending_ = false;
      depth_msg = parking_latest_depth_;
      caminfo_msg = parking_latest_caminfo_;
    }
    if (!depth_msg || !caminfo_msg) continue;

    cv::Mat depth;
    if (!depth_processor_->to_depth_view(depth_msg, depth)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "[parking] depth decode failed: %s",
        depth_msg->encoding.c_str());
      continue;
    }
    const double fx = caminfo_msg->k[0];
    const double fy = caminfo_msg->k[4];
    const double cx = caminfo_msg->k[2];
    const double cy = caminfo_msg->k[5];
    if (fx < 1e-3 || fy < 1e-3) continue;

    auto result = parking_checker_->check(depth, fx, fy, cx, cy);

    std_msgs::msg::String status_msg;
    status_msg.data = result.status;
    parking_status_pub_->publish(status_msg);

    // Python detail string format 미러
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
      "[parking] L=%s(med=%.2fm,range=%.2f,conf=%.2f) "
      "R=%s(med=%.2fm,range=%.2f,conf=%.2f) status=%s",
      result.left_occupied ? "T" : "F",
      result.left_info.median_xb, result.left_info.range_ratio, result.left_info.close_ratio,
      result.right_occupied ? "T" : "F",
      result.right_info.median_xb, result.right_info.range_ratio, result.right_info.close_ratio,
      result.status.c_str());
  }
}
```

**참고**: `depth_processor_` 의 `to_depth_view()` 가 thread-safe 한지 확인 필요. YOLO worker 와 parking worker 가 동시에 호출. 안전하려면 const method + 내부 상태 없음 이어야 함. 만약 내부 cv::Mat 캐시가 있으면 mutex 또는 thread-local 필요. (작업 1: 헤더 점검 + 필요 시 thread-safe 처리)

#### 5.2.2 `src/perception_2/include/perception_2/yolo_fusion_config.hpp`
`YoloFusionConfig` 에 추가:
```cpp
// vehicle_detector.py 의 파라미터를 1:1 미러
bool   parking_slot_enabled{false};
std::string parking_status_topic{"/vehicle_detection"};
// 픽셀 ROI 비율
double parking_roi_y_min_ratio{0.40};
double parking_roi_y_max_ratio{1.00};
double parking_left_x_min_ratio{0.00};
double parking_left_x_max_ratio{0.25};
double parking_right_x_min_ratio{0.75};
double parking_right_x_max_ratio{1.00};
// base_link 전방 거리 창
double parking_detect_min_xb{0.20};
double parking_detect_max_xb{1.00};
// depth 유효 범위
double parking_valid_depth_min{0.10};
double parking_valid_depth_max{5.00};
// 높이 필터
bool   parking_enable_height_filter{true};
double parking_min_object_height_m{-0.01};
// adaptive ground
bool   parking_enable_adaptive_ground_filter{true};
double parking_ground_percentile{8.0};
double parking_ground_margin_m{0.00};
// 점유 비율
double parking_occupancy_ratio{0.03};
```

#### 5.2.3 `src/perception_2/src/yolo_fusion_config.cpp`
`load_yolo_fusion_config()` 안에 위 필드들 declare_parameter 추가 (~25줄).

#### 5.2.4 `src/perception_2/CMakeLists.txt`
- 87번 라인 `add_executable(new_obj_detect_lane_node ...)` 에 `src/parking_slot_checker.cpp` 추가:
```cmake
add_executable(new_obj_detect_lane_node
  src/new_obj_detect_lane.cpp
  src/yolo_fusion_config.cpp
  src/yolo_depth_processor.cpp
  src/yolo_trt.cpp
  src/parking_slot_checker.cpp   # NEW
)
```
- 의존성은 기존 OpenCV/std_msgs 가 이미 link 되어 있어 추가 find_package 불필요.

#### 5.2.5 `src/perception_2/params/lab_yolo_fusion.yaml`
새 섹션. 값은 [topics_real.yaml:34-58](../../src/lab_parking_system/config/topics_real.yaml#L34-L58) 의 vehicle_detector 블록과 **숫자 일치**:
```yaml
# parking slot occupancy (replaces vehicle_detector.py, 1:1 포팅)
parking_slot_enabled: true
parking_status_topic: /vehicle_detection
# 픽셀 ROI (Python _build_rois 와 동일)
parking_roi_y_min_ratio: 0.40
parking_roi_y_max_ratio: 1.00
parking_left_x_min_ratio: 0.00
parking_left_x_max_ratio: 0.25
parking_right_x_min_ratio: 0.75
parking_right_x_max_ratio: 1.00
# base_link 전방 거리 창
parking_detect_min_xb: 0.20
parking_detect_max_xb: 1.00
# depth 유효 범위
parking_valid_depth_min: 0.10
parking_valid_depth_max: 5.00
# 높이 필터
parking_enable_height_filter: true
parking_min_object_height_m: -0.01
# adaptive ground
parking_enable_adaptive_ground_filter: true
parking_ground_percentile: 8.0
parking_ground_margin_m: 0.00
# 점유 비율
parking_occupancy_ratio: 0.03
```

실차 운영 중 vehicle_detector.py 가 사용한 값과 1:1 동일. 새 코드가 다른 결과를 낸다면 그건 포팅 버그.

#### 5.2.6 `src/perception_2/params/yolo_fusion.yaml` (sim)
같은 섹션, sim 환경값 (필요 시 박스 좌표만 조정).

### 5.3 launch/config 동시 전환 (단일 commit, 6.3 단계)

#### 5.3.1 `src/lab_parking_system/launch/parking_system.launch.py`
detector Node block 제거.

#### 5.3.2 `src/lab_parking_system/launch/simple_parking.launch.py`
detector Node block 제거.

#### 5.3.3 `src/lab_parking_system/config/topics_real.yaml`
34~58 라인 `vehicle_detector:` 블록 제거.

#### 5.3.4 `src/lab_parking_system/CMakeLists.txt`
17번 라인 `scripts/vehicle_detector.py` install entry 제거.

#### 5.3.5 `src/lab_parking_system/scripts/vehicle_detector.py`
파일 삭제.

→ 이 다섯 파일의 변경은 **하나의 commit 으로 묶어** vehicle_detector.py → parking_slot_checker 전환을 atomic 하게 만든다 (revert 한 번이면 복구).

### 5.4 Launch 파일 변경 상세

실차 운영은 두 launch 의 조합으로 이뤄진다. 각각의 책임과 변경점을 분리해 정리한다.

#### 5.4.1 두 launch 의 책임 (현재)

| Launch | 위치 | 띄우는 노드 | 사용 yaml |
|--------|------|------------|-----------|
| **perception_2 lab.launch.py** | [src/perception_2/launch/lab.launch.py](../../src/perception_2/launch/lab.launch.py) | `obj_detect` (new_obj_detect_lane_node), `obstacle_roi_filter`, `traffic_light_selector` | `lab_yolo_fusion.yaml`, `obstacle_roi_filter.yaml` |
| **lab_parking_system parking_system.launch.py** | [src/lab_parking_system/launch/parking_system.launch.py](../../src/lab_parking_system/launch/parking_system.launch.py) | `parking_orchestrator`, `vehicle_detector`, `parking_sign_trigger`, `legacy_command_to_ackermann` | `topics_real.yaml` |

토픽 의존:
```
[perception_2 lab.launch.py]
  obj_detect(new_obj_detect_lane_node) ─→ /yolo/detections, /vehicle_detection*  (← 통합 후)

[lab_parking_system parking_system.launch.py]
  parking_orchestrator ── subs ──→ /vehicle_detection
                                 → /parking/sign_detected
                                 → /global_planning/...
  vehicle_detector ─→ /vehicle_detection      (← 제거 대상)
  parking_sign_trigger ─→ /parking/sign_detected
  legacy_command_to_ackermann ─→ /ackermann_cmd
```

#### 5.4.2 perception_2 lab.launch.py — **launch 자체는 변경 없음**

현재 [lab.launch.py](../../src/perception_2/launch/lab.launch.py) 가 `obj_detect` 노드를 `lab_yolo_fusion.yaml` 로 띄움. 통합 후에는 같은 노드가 parking checker 까지 자동으로 들고 일어남 (yaml 의 `parking_slot_enabled: true` 한 줄로 토글).

**즉 lab.launch.py 파일은 한 줄도 안 건드림**. 변경은 [params/lab_yolo_fusion.yaml](../../src/perception_2/params/lab_yolo_fusion.yaml) 에서만.

운영자 관점에서 동작 변화:
- 실행 명령 동일: `ros2 launch perception_2 lab.launch.py`
- `obj_detect` 가 시작 시 로그에 다음 한 줄이 추가됨:
  ```
  [obj_detect]: Parking slot checker enabled (depth-only path). status_topic=/vehicle_detection
  ```
- `/vehicle_detection` 토픽이 `obj_detect` 노드로부터 발행 시작.
- `/vehicle_detection/detail` 토픽은 더 이상 발행되지 않음. simple_parking_orchestrator 가 detail 미수신 시 `(detail unavailable)` fallback 으로 정상 동작 — 회귀 영향 없음.

#### 5.4.3 parking_system.launch.py — vehicle_detector Node 제거

현재 (47줄 중 4개 노드):
```python
orchestrator = Node(...)
detector = Node(                            # ← 제거 대상
    package="parking_system",
    executable="vehicle_detector.py",
    name="vehicle_detector",
    output="screen",
    parameters=[real_config],
)
sign_trigger = Node(...)
adapter = Node(...)

return LaunchDescription([
    orchestrator,
    detector,                               # ← 제거
    sign_trigger,
    adapter,
])
```

변경 후:
```python
orchestrator = Node(...)
sign_trigger = Node(...)
adapter = Node(...)

return LaunchDescription([
    orchestrator,
    sign_trigger,
    adapter,
])
```

diff 요약:
- 20~26 라인 `detector = Node(...)` 블록 7줄 삭제
- 44 라인 `detector,` 1줄 삭제
- 합계 8줄 삭제, 추가 0줄

**simple_parking.launch.py 도 같은 패턴으로 detector 블록만 제거** (구조 동일).

#### 5.4.4 launch 실행 순서와 의존성

운영 시 사용자는 (실차 기준) 다음 순서로 launch:
1. `bfmc_global_follow.launch.py` (lane_pf_localizer, global_planning, global_control, rviz2 등)
2. `perception_2 lab.launch.py` (obj_detect, obstacle_roi_filter, traffic_light_selector)
3. `lab_parking_system parking_system.launch.py` (orchestrator, sign_trigger, adapter)

통합 후에도 이 순서 동일. 새로 생기는 의존성:
- `parking_orchestrator` 가 `/vehicle_detection` 을 subscribe → 발행자가 `vehicle_detector` 에서 `obj_detect` 로 바뀜
- 두 launch 는 다른 프로세스라 ROS 2 discovery 가 알아서 매칭. **launch 순서를 바꿔도 동작은 같음** (ROS pub/sub 은 late-join 허용).
- `parking_orchestrator` 가 먼저 떠도 발행자 도착 후 신호 받음. 단 처음 1초 정도 detection_wait_timeout 안에서 신호 기다림은 동일.

**실측 권장 시퀀스** (회귀 검증 시):
```bash
# 터미널 1
ros2 launch perception_2 lab.launch.py

# 새 환경에서 작동 확인 (별도 터미널)
ros2 topic echo /vehicle_detection
# → "none" 5Hz 이상 publish 확인

ros2 topic info /vehicle_detection
# → Publisher count: 1, Type: std_msgs/msg/String
# → Publisher 가 obj_detect (new_obj_detect_lane_node) 인지 확인

# 터미널 2
ros2 launch lab_parking_system parking_system.launch.py

# vehicle_detector 가 더 이상 안 뜨는지 확인
ros2 node list | grep vehicle_detector
# → 출력 없음 (정상)

ros2 topic info /vehicle_detection
# → Publisher count: 1 유지 (obj_detect 만)
# → Subscriber count: 1+ (parking_orchestrator)
```

#### 5.4.5 단계별 launch 적용 매핑

| Step | lab.launch.py | parking_system.launch.py | yaml 변경 | 비고 |
|------|---------------|--------------------------|-----------|------|
| Step 1 (코드 추가, flag OFF) | 변경 없음 | 변경 없음 | `lab_yolo_fusion.yaml` 에 parking 파라미터 추가, `parking_slot_enabled: false` | 새 코드 빌드만, 동작은 기존과 동일 |
| Step 2 (격리 회귀) | 변경 없음 | 변경 없음 | 변경 없음 | flag OFF 상태에서 회귀 |
| Step 3 (atomic 전환) | 변경 없음 | **detector Node 제거** | `parking_slot_enabled: true` 로 변경 + `vehicle_detector:` 블록 제거 | **단일 commit** |
| Step 4 (orchestrator 검증) | 변경 없음 | 변경 없음 | 변경 없음 | 실차 풀코스 |
| Step 5 (모니터링) | 변경 없음 | 변경 없음 | 변경 없음 | 1주 운영 |

→ launch 파일 자체의 직접 수정은 **Step 3 의 parking_system.launch.py 단 한 곳뿐**. perception_2 lab.launch.py 는 yaml 의 flag 만 읽어서 동작 변화.

#### 5.4.6 launch-level 롤백 절차

문제 발생 시 원복 옵션 두 단계:

**옵션 1 — yaml 만 OFF (3초)**
```bash
# lab_yolo_fusion.yaml 에서
parking_slot_enabled: false
# obj_detect 재시작 → parking_worker 안 뜸, /vehicle_detection 발행 멈춤
```
→ 단 이 상태에서 vehicle_detector.py 가 launch 에 없으면 `/vehicle_detection` 무발행 → orchestrator 가 대기. 잠시 vehicle_detector.py 수동 실행으로 복구:
```bash
ros2 run lab_parking_system vehicle_detector.py --ros-args --params-file ...
```
(단 Step 3 atomic commit 후엔 파일 삭제됨. 운영 1주 동안은 git history 에 살아있음.)

**옵션 2 — git revert (5분)**
```bash
git revert <atomic_commit_sha>   # vehicle_detector.py 복구 + launch 복구 + yaml 원복
colcon build --packages-select lab_parking_system perception_2
# 재실행
```
→ 이게 실질적 롤백 표준 경로. atomic commit 의 의의가 여기 있음.

---

## 6. 단계별 진행

### Step 0: 사전 측정 + 단위 검증 (변경 0)
- 두 노드 동시 실행 중 baseline 측정.
- `frame_transform_.optical_to_base()` vs vehicle_detector 변환식 단위 비교 (R3 완화):
  - 같은 (u, v, d, fx, fy, cx, cy) 입력에 대해 (Xb, Yb, Zb) 가 1cm 이내 일치 확인.
  - 불일치 시 캘리브 키 매핑 정정 (`cam_tx → cam_x` 등).

산출: `Research/code_review/parking_merge_baseline_<date>.md`.

### Step 1: ParkingSlotChecker 단독 빌드 + 노드 통합 (config flag OFF 로)
- 새 hpp/cpp 작성, yolo_fusion_config 확장, new_obj_detect_lane.cpp 변경.
- `lab_yolo_fusion.yaml` 에 parking 파라미터 추가, `parking_slot_enabled: false` 로 PR.
- 빌드 통과 확인 (`colcon build --packages-select perception_2`).
- launch 명령은 **기존과 완전 동일**:
  ```bash
  ros2 launch perception_2 lab.launch.py
  ros2 launch lab_parking_system parking_system.launch.py
  ```
- 실차 한 세션 회전:
  - `obj_detect` 시작 로그에 parking checker 활성 메시지가 **안 떠야 함** (flag OFF 확인).
  - `/vehicle_detection` 의 publisher 가 여전히 `vehicle_detector` 한 개인지 확인 (`ros2 topic info /vehicle_detection`).
  - YOLO 출력, orchestrator 동작 모두 변화 없어야 함 (regression check).

이 시점에서 vehicle_detector.py 는 그대로 동작 중. /vehicle_detection 도 vehicle_detector 가 발행.

### Step 2: 격리 회귀 테스트
- 새 코드가 OFF 상태에서:
  - YOLO 출력 hz, content 변화 없음 확인.
  - 워커 join 정상 (노드 종료 시 hang 없음).
  - 메모리 leak 없음 (`pmap` 1분 간격 비교).

### Step 3: parking 활성화 + vehicle_detector 비활성 (atomic 전환)

**단일 commit** 으로 다음 변경을 묶어 적용:

| 파일 | 변경 |
|------|------|
| `src/perception_2/params/lab_yolo_fusion.yaml` | `parking_slot_enabled: true` |
| `src/lab_parking_system/launch/parking_system.launch.py` | `detector` Node 블록 제거 + 리턴 리스트에서 `detector` 제거 (8줄 삭제) |
| `src/lab_parking_system/launch/simple_parking.launch.py` | 동일 패턴 |
| `src/lab_parking_system/config/topics_real.yaml` | `vehicle_detector:` 블록 (34~58 라인) 제거 |
| `src/lab_parking_system/CMakeLists.txt` | `scripts/vehicle_detector.py` install entry 제거 (17 라인) |
| `src/lab_parking_system/scripts/vehicle_detector.py` | 파일 삭제 |

빌드:
```bash
colcon build --packages-select perception_2 lab_parking_system
source install/setup.bash
```

실차 시나리오 검증 (4가지 점유 패턴):
```bash
# 터미널 1
ros2 launch perception_2 lab.launch.py

# 터미널 2
ros2 launch lab_parking_system parking_system.launch.py

# 검증 (별도 터미널)
ros2 node list | grep -E "vehicle_detector|obj_detect"
# → obj_detect 만 보여야 함, vehicle_detector 없어야 함

ros2 topic info /vehicle_detection
# → Publisher count: 1, /obj_detect 발행

# 시나리오별 5초 echo
ros2 topic echo /vehicle_detection
```

1. 빈 슬롯 양쪽 → "none" 안정적
2. 좌만 → "left" 안정적
3. 우만 → "right" 안정적
4. 양쪽 → "both" 안정적

각각 5초 bag 녹화. `/vehicle_detection` echo 결과 90% 이상 기대 상태와 일치 시 통과.

산출: `Research/code_review/parking_merge_validation_<date>.md`.

**Step 3 직전 git tag 작업** (롤백 안전망):
```bash
git tag pre-parking-merge
git push origin pre-parking-merge
```
문제 발생 시 `git revert <atomic_commit_sha>` 한 번으로 5.4.6 옵션 2 경로 복구.

### Step 4: parking_orchestrator 실차 회귀
- 실차 주차 시퀀스 풀 코스 1세션.
- 첫 슬롯 점유 → 다음 슬롯 이동 → 빈 슬롯 진입 → 정차 완료.
- orchestrator 가 detection_topic 로부터 받는 신호가 vehicle_detector 시절과 동등하게 동작하는지 확인.

### Step 5: 1주 모니터링 + 안정화
- Step 3 commit 직전 git tag (`pre-parking-merge`) 찍어두기.
- 1주 운영하며 다음 metric 추적:
  - parking false-empty 횟수 (occupied 인데 none 출력) → **충돌 위험, 0건 목표**
  - parking false-occupied 횟수 (none 인데 occupied 출력) → 비효율, 30% 미만 목표
  - parking detection hz (depth hz 와 비슷한 수준 유지)
- 문제 발생 시 git revert pre-parking-merge 로 즉시 복구 (vehicle_detector.py 도 history 에 남아 있음).

---

## 7. 검증 기준

### 7.1 NF 검증 (v2 핵심)
- [ ] **NF1**: yaml `process_every_n_frames: 5` 설정 후 `/yolo/detections` hz 는 1/5 로 떨어지지만 `/vehicle_detection` hz 는 영향 없음 확인.
- [ ] **NF2**: `/d455f/.../color/image_raw/compressed` 토픽을 강제 publish 중단 (rgb 끊기) 시 `/vehicle_detection` 이 계속 발행되는지 확인.
- [ ] **NF3**: `/yolo/detections` 의 모든 subscriber 종료 후에도 `/vehicle_detection` 이 정상 발행 확인.
- [ ] **NF4**: ThreadSanitizer (`-fsanitize=thread`) 빌드로 short run 해서 race condition 없음 확인.

### 7.2 기능 검증 (1:1 포팅이므로 기준이 strict)
- [ ] **동일 bag 입력에 대해 새 출력이 vehicle_detector 출력과 95% 이상 동일** (1:1 포팅이므로 90% → 95% 로 강화). 차이 발생 시 포팅 버그 의심하고 개별 픽셀 단위 추적.
- [ ] 4 시나리오 (none/left/right/both) 각각에서 status 안정.
- [ ] false-empty 0건.
- [ ] false-occupied 비율이 vehicle_detector 시절 운영 기록과 비슷한 수준 (의미 변경 없으므로 같아야 정상).
- [ ] 디버그 로그의 `median_xb`, `range_ratio`, `close_ratio` 가 Python 의 detail 텍스트 값과 0.01 이내 일치 (단위 검증).

### 7.3 성능 검증
- [ ] tegrastats 평균 CPU 가 통합 후 더 낮거나 같음.
- [ ] depth 토픽 `ros2 topic bw` 가 통합 후 동일 또는 감소.
- [ ] new_obj_detect_lane_node RSS 증가 < 50MB (parking worker thread + 1 slot of state 만 추가).

### 7.4 회귀 검증
- [ ] YOLO detection 출력 변화 없음.
- [ ] parking_orchestrator 정상 동작.
- [ ] 노드 종료 시 hang 없음 (parking_worker join 정상).

---

## 8. 리스크와 완화책

### R1: depth_processor_ 의 thread safety
- 두 worker 가 `depth_processor_->to_depth_view()` 를 동시 호출 가능.
- 헤더 [yolo_depth_processor.hpp](../../src/perception_2/include/perception_2/yolo_depth_processor.hpp) 점검 필요.
- 내부에 mutable cv::Mat 캐시가 있으면 mutex 또는 thread-local 적용. 작업 1.

### R2: bgr_scratch_ (기존 멤버) 와의 무관성
- bgr_scratch_ 는 RGB decode 캐시. parking 은 RGB 안 만지므로 무관.
- 다만 to_bgr_image 와 to_depth_view 가 각각 다른 멤버를 쓰는지 확인.

### R3: 캘리브 키 이름 매핑
- vehicle_detector: `cam_tx, cam_ty, cam_tz, cam_pitch`
- YoloFrameTransform: `cam_x, cam_y, cam_z, cam_pitch, cam_height`
- Step 0 단위 검증으로 1:1 매핑 확인. 미일치 시 yolo_frame_transform 또는 매핑식 수정.

### R4: TensorRT init 실패 시 parking 도 다운
- 현재 main 에서 `std::runtime_error` throw → shutdown.
- 완화: `parking_slot_enabled && !cfg_.engine_path` 인 경우 YOLO 부분만 skip 하고 parking worker 만 띄우는 모드 추가 가능. 단 이번 PR 범위 밖. 별도 후속 PR.

### R5: parking worker latest-only 정책의 누락 가능성
- parking_pending_ flag 가 race 로 false 가 될 수 있는가?
- 시나리오: depth N+1 도착 → mutex lock → latest_depth_ = N+1, pending = true → notify → worker wake → lock → pending = false → 처리 시작 → 처리 중에 N+2 도착 → lock 대기 → worker 가 처리 끝내고 다음 wait 진입 (이때 pending = true 가 되어 있으므로 즉시 다시 처리). OK.
- 시나리오: depth 안 들어옴 → worker 무한 wait. caminfo 만 들어와도 trigger 안 함 (의도된 동작). OK.
- 결론: 누락 없음.

### R6: process_every_n_frames=1 인 경우 parking 의 추가 부담
- depth 30Hz × pre-crop 픽셀 ~270K × per-pixel 정수 연산 = Jetson Orin Nano 에서 ~1ms.
- 별도 thread 라 main worker 와 병렬. 영향 미미.

### R7: vehicle_detector.py 와 parking_slot_checker 가 같은 토픽 동시 publish
- Step 3 atomic commit 이전에 둘 다 enabled 상태가 되면 두 노드가 같은 `/vehicle_detection` 에 동시에 publish.
- orchestrator 가 receive 순서 모름 → 깜빡임.
- 완화: Step 3 단일 commit + 실차 launch 시 빌드 → launch 순서 명확화.

---

## 9. 결정 보류 항목

알고리즘 1:1 포팅 방침으로 결정되어 v2 의 의미 변경 관련 결정 (Y 박스 좌표, adaptive_ground 제거, 절대 픽셀 임계) 은 **모두 해소**. 파라미터 값은 [topics_real.yaml](../../src/lab_parking_system/config/topics_real.yaml) 의 vehicle_detector 블록 그대로 사용.

남은 결정:

### 9.1 R4 완화 (TensorRT 실패 시 parking 단독 모드) 채택 여부
- 이번 PR: 채택 안 함 (범위 관리).
- 후속 PR: 채택 검토.

### 9.2 후속 개선 항목 우선순위 (4.2 의 "후속 개선 항목" 참고)
- 통합 안정화 (Step 5 완료 후) 다음 다룰 개선 항목 순서. 현재 plan 범위는 아니므로 합의 후 별도 plan 작성.
- 후보: ① 좌/우 base_link Y 박스 분리, ② 점유 임계 절대 픽셀 수, ③ adaptive ground margin 정상화, ④ hysteresis.

---

## 10. 일정 (예상)

| Step | 작업 | 예상 시간 |
|------|------|-----------|
| 0 | 사전 측정 + 단위 검증 | 1시간 |
| 1 | ParkingSlotChecker 작성 + 노드 통합 (flag OFF) | 5시간 |
| 1 | 빌드, regression check | 1시간 |
| 2 | 격리 회귀 (메모리/스레드/회귀) | 1시간 |
| 3 | atomic 전환 + 4 시나리오 검증 | 3시간 |
| 4 | orchestrator 풀코스 검증 | 1시간 |
| 5 | 1주 모니터링 (대기) | 1주 |

총 작업 시간: **약 1.5일** (Step 0~4). 안정화 1주 포함 시 1주 + 1.5일.

---

## 11. v1 → v2 변경점 요약

| 항목 | v1 | v2 | v2.1 (현재) |
|------|----|----|-------------|
| parking 진입점 | `process_frame()` 끝부분에 호출 | 별도 parking_worker_thread_ | 동일 |
| 의존성 | RGB+Depth+CameraInfo 모두 필요 | depth+caminfo 만 필요 | 동일 |
| process_every_n_frames | 영향 받음 | 무관 | 동일 |
| RGB decode 실패 영향 | parking 도 skip | 무관 | 동일 |
| YOLO subscriber gating 영향 | parking 도 영향 | 무관 | 동일 |
| 락 경합 | YOLO worker mutex 공유 | 별도 mutex | 동일 |
| 임시 토픽 단계 | `/vehicle_detection_v2` 사용 | 사용 안 함, atomic 전환 | 동일 |
| /vehicle_detection/detail | 발행 | 발행 | **발행 안 함** (debug-only, 로그로 대체) |
| 알고리즘 의미 변경 | 의미 변경 함 (Y 박스, 절대 픽셀, ground 제거) | 동일 | **vehicle_detector.py 1:1 포팅, 의미 변경 없음** |
| 점유 임계 | 비율 → 절대 픽셀 | 동일 | **비율 유지 (occupancy_ratio)** |
| 좌/우 분리 | 픽셀 → base_link Y | 동일 | **픽셀 유지** |
| adaptive ground | 제거 | 동일 | **유지 (Python 동작 미러)** |
| 후속 개선 분리 | – | – | **별도 PR 로 분리, 본 PR 은 통합만** |

---

## 12. 참고 파일

- 본 통합 대상: [src/perception_2/src/new_obj_detect_lane.cpp](../../src/perception_2/src/new_obj_detect_lane.cpp), [src/lab_parking_system/scripts/vehicle_detector.py](../../src/lab_parking_system/scripts/vehicle_detector.py)
- 변환 라이브러리: [src/perception_2/include/perception_2/yolo_frame_transform.hpp](../../src/perception_2/include/perception_2/yolo_frame_transform.hpp)
- depth view 헬퍼: [src/perception_2/include/perception_2/yolo_depth_processor.hpp](../../src/perception_2/include/perception_2/yolo_depth_processor.hpp)
- config 로더: [src/perception_2/src/yolo_fusion_config.cpp](../../src/perception_2/src/yolo_fusion_config.cpp)
- 출력 소비자: [src/lab_parking_system/scripts/parking_orchestrator.py](../../src/lab_parking_system/scripts/parking_orchestrator.py), [src/lab_parking_system/scripts/simple_parking_orchestrator.py](../../src/lab_parking_system/scripts/simple_parking_orchestrator.py)
- 이전 분석: [vehicle_detector_yolo_merge_analysis.md](vehicle_detector_yolo_merge_analysis.md)
