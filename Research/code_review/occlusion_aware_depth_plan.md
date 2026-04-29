# Occlusion-aware Depth 추정 — AD 방식 이식 계획 (v2)

작성일: 2026-04-29
대상 워크스페이스: `/home/dongmin/seame/seame_ros`

> **v2 변경 요약**
> - binary `CV_8UC1` mask → **per-pixel z-buffer** (`CV_32FC1`)
> - mask 갱신 타이밍을 **valid + base_filter 통과 이후**로 강제
> - bbox 전체 마스킹 → **ROI 영역만** 등록 (detection 소실 risk 완화)
> - `mask_depth_margin_m` 파라미터를 **1차 구현에 포함** (binary로는 후행 도입이 어려움)
> - rough depth: median → **하위 percentile** (가까운 표면에 bias)
> - NMS 설명 정정 (class-agnostic)
> - `<numeric>` include, debug 필드(`rough_z`, `masked_pixels`)를 1차에 포함

## 1. 목표

YOLO bbox가 서로 겹쳤을 때, 뒤쪽 객체의 depth 추정에 앞쪽 객체의 픽셀이 섞여 들어가는 문제를 해결한다. AD 프로젝트(`/home/dongmin/seame/AD`)의 `SignFastest.hpp:556-650`에서 사용하는 **2-pass + occlusion 처리** 방식을 [src/perception_2/src/new_obj_detect_lane.cpp](../../src/perception_2/src/new_obj_detect_lane.cpp)에 이식한다.

**핵심 요구사항**:
- 객체끼리 앞/뒤를 구분해서, 앞 객체의 영역을 뒤 객체의 depth 샘플링에서 제외한다.
- Instance segmentation 모델 교체는 불가 — 현재 detection-only YOLO 그대로 사용.
- 기존 `base_x_repeated_min` 모드, fallback, base_link 필터 등 동작은 깨지 않는다.
- Jetson Orin Nano에서 추가 부하가 작아야 한다.
- **실차 frame-to-frame flicker(detection 소실)를 일으키지 않는다.**
- **비슷한 거리의 객체끼리 서로를 불안정하게 지우지 않는다.**

## 2. 현재 코드 흐름과 문제점

### 2.1 호출 구조

[new_obj_detect_lane.cpp:460-525](../../src/perception_2/src/new_obj_detect_lane.cpp#L460-L525) `process_frame()` 안의 detection 루프:

```cpp
for (const auto & det : dets) {
  auto depth_res = depth_processor_->estimate(
      depth, det.box,
      depth_processor_->min_samples_for_class(det.class_id),
      fx, fy, cx, cy);
  ...
}
```

각 detection이 **독립적으로** depth를 계산한다. 다른 detection의 bbox 위치 정보는 전달되지 않는다.

[yolo_depth_processor.cpp:171-272](../../src/perception_2/src/yolo_depth_processor.cpp#L171-L272) `estimate()` 내부:

- `clipped` bbox를 `roi_ratio_` 만큼 줄여 ROI 산출
- 그 ROI 안 픽셀을 stride sampling
- depth 범위 + 수직 ratio 필터만 통과시키면 모두 후보로 채택

**다른 detection의 bbox와 겹치는지 체크하는 로직이 없다.**

### 2.2 발생 시나리오

박스 A(보행자, base_x ≈ 1.5m)가 박스 B(차량, base_x ≈ 4.0m)와 이미지에서 겹치는 경우:

1. B의 ROI에 A의 픽셀(1.5m)이 같이 잡힌다.
2. `depth_repr_mode = base_x_repeated_min` ([yolo_depth_processor.cpp:299-313](../../src/perception_2/src/yolo_depth_processor.cpp#L299-L313))은 base_link X가 가장 작은 클러스터를 선택한다.
3. → B가 1.5m로 끌려가 보행자 위치로 잘못 publish된다.

### 2.3 NMS와의 관계 (정정)

[yolo_trt.cpp:161-200](../../src/perception_2/src/yolo_trt.cpp#L161-L200)의 NMS는 `boxes`, `scores`만 입력으로 받고 `class_id`를 사용하지 않는다 — **class-agnostic NMS**다. 즉 IoU가 큰 다른 클래스 bbox는 NMS 단계에서 이미 한쪽이 제거된다.

→ Occlusion 처리는 **NMS를 통과해서 둘 다 살아남은 bbox 쌍**에만 의미가 있다. 서로 IoU가 작아 둘 다 살아남았지만 부분적으로 겹치는 케이스(보행자가 차량 bbox의 한쪽 가장자리에 들어가는 경우 등)가 주 타깃이다.

## 3. AD 프로젝트 방식 요약

### 3.1 두 단계

**Pass 1 — rough depth (정렬용)**

- 각 bbox 전체 픽셀의 단순 median (100 mm 미만 노이즈 제거)
- 정확도보다는 "누가 더 가까운지" 줄 세우는 용도

**Pass 2 — occlusion mask 적용한 최종 depth**

- 가까운 bbox부터 순차 처리
- 처리 시작 전: 이미 점유된 픽셀(`occlusionMask != 0`) 제외하고 샘플링
- 클래스별 비율(`median_thresholds[class_id]`, 차량 0.25)로 closest N% 골라 그 median 반환
- 처리 종료 후: 자기 bbox 영역을 occlusionMask에 표시

```cpp
// Pass 1
for (each box) rough[i] = computeMedianDepth(boxes[i]);
sort(idx, ascending by rough);

// Pass 2
cv::Mat occlusionMask = zeros(image_size);
for (i in sorted_idx) {
  final_depth = computeMedianDepthExcludingOverlap(
      boxes[i], occlusionMask, class_id);
  // 함수 내부에서 occlusionMask에 자기 bbox 영역 표시
}
```

### 3.2 AD 설계의 한계점 (이식 시 보완 필요)

| AD 결정 | 한계 | seame_ros에서의 대응 |
| --- | --- | --- |
| binary 8UC1 mask | margin 도입이 어렵다, 점유한 박스의 z 정보 손실 | **z-buffer (`CV_32FC1`)로 변경** |
| bbox 전체 마스킹 | 큰 박스가 뒤 객체 샘플을 통째로 날려 detection 소실 가능 | **ROI 영역만 등록** (`roi_ratio_` 적용 후 영역) |
| margin 없음 (단순 선점) | 비슷한 거리 객체가 임의 순서에 따라 서로 지움 | **`mask_depth_margin_m`** 명시적 파라미터 |
| Closest N% median | base_x_repeated_min과 효과 중복 | 도입 안 함 |

## 4. seame_ros v2 설계

### 4.1 핵심 자료구조 — z-buffer

`cv::Mat owner_z_` (`CV_32FC1`, 이미지 크기, 멤버 보관, 매 프레임 재사용)

- 픽셀당 값 = "이 픽셀을 가장 먼저 점유한 valid detection의 rough_z"
- 초기값: `+infinity` (또는 매 프레임 `setTo(FLT_MAX)`)
- valid + base_filter 통과한 detection만 등록

### 4.2 처리 흐름

```
0. 초기화: owner_z_.setTo(FLT_MAX)
   detections는 dets (yolo_->infer 결과)
   결과 저장용 per_det[N], rough_z[N]

1. Pass 1 — rough depth
   for i in 0..N:
     rough_z[i] = estimate_rough_depth(depth, dets[i].box, percentile=0.30)

2. 정렬: rough_z 오름차순. NaN/invalid는 끝으로.
   order = argsort(rough_z)

3. Pass 2 — sorted iteration
   for i in order:
     depth_res = estimate(depth, dets[i].box, min_samples,
                          fx, fy, cx, cy,
                          &owner_z_, rough_z[i], margin)
     # estimate 내부 샘플링 시:
     #   if owner_z[v,u] + margin < my_rough_z: skip (가까운 owner가 선점)
     #   else: 정상 샘플링

     if not depth_res.valid: continue
     compute (Xb, Yb, Zb)
     if not base_filter_.passes(Xb, Yb, Zb): continue

     # ★ valid + base_filter 통과한 다음에만 owner 등록
     register_in_z_buffer(owner_z_, dets[i].box, roi_ratio_, rough_z[i])
     per_det[i] = {valid=true, depth_res, Xb, Yb, Zb}

4. Publish — i = 0..N 원래 순서로 진행
   (per_det[i].valid인 것만)
```

### 4.3 핵심 결정 사항

| 항목 | 선택 | 이유 |
| --- | --- | --- |
| 마스크 자료형 | `CV_32FC1` z-buffer | margin 자연스럽게 지원, owner의 z 정보 보존 |
| 등록 영역 | ROI rect (`roi_ratio_` 적용 후) | bbox 전체는 detection 소실 risk 큼. ROI는 estimate가 실제로 사용한 영역 |
| 등록 시점 | **valid + base_filter 통과 이후** | invalid/필터된 detection이 정상 객체를 가리는 것 방지 |
| 정렬 | rough_z 오름차순 | 가까운 박스가 먼저 owner 등록 |
| 정렬 tie-break | detection index 안정 정렬 | 동률 시 frame 간 일관성 |
| margin | `mask_depth_margin_m` (기본 0.0, AD 1/10 검증값) | 0이면 엄격 분리. 비슷한 거리 객체에서 한쪽 detection 소실 risk는 감수 |
| rough depth | 중앙 ROI 하위 percentile (기본 30%) | 부분 가림 시 background bias 회피, "가까운 표면"에 bias |
| 자기 자신 가리기 | 없음 | Pass 2에서 자기 등록은 estimate 종료 후라 sampling 시 buffer엔 자기 z 없음 |
| 기능 플래그 | `enable_occlusion_mask` (기본 false) | 기존 동작 보존 |

### 4.4 변경 범위 요약

| 파일 | 변경 |
| --- | --- |
| [include/perception_2/yolo_depth_processor.hpp](../../src/perception_2/include/perception_2/yolo_depth_processor.hpp) | `estimate()`에 `owner_z`, `my_rough_z`, `margin` 파라미터 추가. `estimate_rough_depth()` public 헬퍼 추가. `DepthResult`에 디버그 필드 추가 |
| [src/yolo_depth_processor.cpp](../../src/perception_2/src/yolo_depth_processor.cpp) | 샘플링 루프에서 z-buffer 비교 skip. rough depth 헬퍼 구현 |
| [include/perception_2/yolo_fusion_config.hpp](../../src/perception_2/include/perception_2/yolo_fusion_config.hpp) | 새 파라미터 필드 추가 |
| [src/yolo_fusion_config.cpp](../../src/perception_2/src/yolo_fusion_config.cpp) | 새 파라미터 declare/clamp |
| [src/new_obj_detect_lane.cpp](../../src/perception_2/src/new_obj_detect_lane.cpp) | `<numeric>` include, 멤버 추가, 2-pass 루프, publish 분리 |
| [params/yolo_fusion.yaml](../../src/perception_2/params/yolo_fusion.yaml) | 새 파라미터 — **기본값 false 유지** |
| [params/lab_yolo_fusion.yaml](../../src/perception_2/params/lab_yolo_fusion.yaml) | 동일 |

기존 토픽, TF, 메시지 포맷, launch는 변경 없음.

## 5. 파일별 상세 변경

### 5.1 `yolo_depth_processor.hpp`

```cpp
struct DepthResult
{
  bool valid{false};
  float z_m{0.0f};
  float u{0.0f};
  float v{0.0f};
  float x_rep_m{0.0f};
  float y_rep_m{0.0f};
  float z_rep_m{0.0f};
  bool has_base_rep{false};
  float x_min_m{0.0f};
  size_t candidate_count{0};
  size_t near_x_count{0};
  std::string repr_mode_used{"median"};
  cv::Rect roi;
  size_t samples{0};
  size_t masked_pixels{0};   // ← 추가: occlusion z-buffer로 skip된 픽셀 수
  float rough_z{std::numeric_limits<float>::quiet_NaN()};   // ← 추가: 디버그
};

DepthResult estimate(
    const cv::Mat & depth,
    const cv::Rect & box,
    int min_samples,
    double fx, double fy, double cx, double cy,
    const cv::Mat * owner_z = nullptr,        // ← 추가
    float my_rough_z = std::numeric_limits<float>::quiet_NaN(),   // ← 추가
    float margin_m = 0.0f);                   // ← 추가

// Public helper (정렬 + 호출부에서 사용)
float estimate_rough_depth(
    const cv::Mat & depth,
    const cv::Rect & box,
    float center_roi_ratio = 0.5f,
    float lower_percentile = 0.30f) const;
```

기본값 덕분에 기존 호출부와 호환된다 (회귀 영향 없음).

### 5.2 `yolo_depth_processor.cpp`

#### 5.2.1 샘플링 루프 수정

[yolo_depth_processor.cpp:248-272](../../src/perception_2/src/yolo_depth_processor.cpp#L248-L272)에서:

```cpp
const bool occlusion_active =
    owner_z != nullptr &&
    !owner_z->empty() &&
    owner_z->type() == CV_32FC1 &&
    std::isfinite(my_rough_z);

auto skip_by_occlusion = [&](int u, int v) -> bool {
  if (!occlusion_active) return false;
  if (u < 0 || v < 0 ||
      u >= owner_z->cols || v >= owner_z->rows) return false;
  const float owner = owner_z->at<float>(v, u);
  // owner가 충분히 더 가까울 때만 skip. self/동률은 통과.
  return (owner + margin_m) < my_rough_z;
};

if (depth.type() == CV_16UC1) {
  for (int v = roi.y; v < roi.y + roi.height; v += step) {
    const uint16_t * row = depth.ptr<uint16_t>(v);
    for (int u = roi.x; u < roi.x + roi.width; u += step) {
      const uint16_t raw = row[u];
      if (raw == 0U) continue;
      const float z = raw * depth_scale_;
      if (z < min_depth_m_ || z > max_depth_m_) continue;
      if (skip_by_occlusion(u, v)) {
        ++result.masked_pixels;
        continue;
      }
      process_sample(u, v, z);
    }
  }
}
// CV_32FC1 분기에 동일 패턴
```

`result.rough_z = my_rough_z;`도 함수 상단에서 채워둔다 (디버그).

#### 5.2.2 rough depth 헬퍼

```cpp
float YoloDepthProcessor::estimate_rough_depth(
    const cv::Mat & depth,
    const cv::Rect & box,
    float center_roi_ratio,
    float lower_percentile) const
{
  const float NaN = std::numeric_limits<float>::quiet_NaN();
  if (depth.empty()) return NaN;
  const cv::Rect clipped = box & cv::Rect(0, 0, depth.cols, depth.rows);
  if (clipped.area() <= 0) return NaN;

  const float c = std::clamp(center_roi_ratio, 0.1f, 1.0f);
  const int rw = std::max(2, static_cast<int>(clipped.width * c));
  const int rh = std::max(2, static_cast<int>(clipped.height * c));
  const int rx = clipped.x + clipped.width / 2 - rw / 2;
  const int ry = clipped.y + clipped.height / 2 - rh / 2;
  const cv::Rect roi =
      cv::Rect(rx, ry, rw, rh) & cv::Rect(0, 0, depth.cols, depth.rows);
  if (roi.area() <= 0) return NaN;

  const int step = std::max(1, std::min(roi.width, roi.height) / 12);
  std::vector<float> values;
  values.reserve(256);

  if (depth.type() == CV_16UC1) {
    for (int v = roi.y; v < roi.y + roi.height; v += step) {
      const uint16_t * row = depth.ptr<uint16_t>(v);
      for (int u = roi.x; u < roi.x + roi.width; u += step) {
        const uint16_t raw = row[u];
        if (raw == 0U) continue;
        const float z = raw * depth_scale_;
        if (z >= min_depth_m_ && z <= max_depth_m_) values.push_back(z);
      }
    }
  } else if (depth.type() == CV_32FC1) {
    for (int v = roi.y; v < roi.y + roi.height; v += step) {
      const float * row = depth.ptr<float>(v);
      for (int u = roi.x; u < roi.x + roi.width; u += step) {
        const float z = row[u];
        if (z >= min_depth_m_ && z <= max_depth_m_) values.push_back(z);
      }
    }
  }

  // 신뢰도 가드: 유효 샘플이 너무 적으면 NaN
  // (rough_z가 노이즈일 가능성이 높을 때 정렬/owner 등록을 보류)
  constexpr size_t kMinRoughSamples = 8;
  if (values.size() < kMinRoughSamples) return NaN;

  const float p = std::clamp(lower_percentile, 0.05f, 0.95f);
  const size_t k = std::min(values.size() - 1,
                            static_cast<size_t>(values.size() * p));
  std::nth_element(values.begin(), values.begin() + k, values.end());
  return values[k];
}
```

요점:
- 중앙 50% 영역 (`center_roi_ratio = 0.5`) — 가장자리/배경 영향 회피
- **하위 30% percentile** — "가까운 표면"에 bias. 부분 가림 시에도 앞 객체 표면이 어느 정도 잡힘
- 유효 샘플 < 8개면 NaN — rough가 노이즈일 가능성 높을 때 정렬 끝으로 보내고 owner 등록도 보류

### 5.3 `yolo_fusion_config.hpp`

```cpp
// 다른 detection bbox로 인한 occlusion 처리
bool enable_occlusion_mask{false};
double rough_depth_roi_ratio{0.5};        // rough depth 측정용 중앙 ROI 비율
double rough_depth_lower_percentile{0.30}; // rough depth percentile (가까운 표면 bias)
double mask_depth_margin_m{0.0};          // owner_z + margin < my_rough_z 일 때만 skip (AD 1/10 검증값 = 0)
```

### 5.4 `yolo_fusion_config.cpp`

[yolo_fusion_config.cpp:120-160](../../src/perception_2/src/yolo_fusion_config.cpp#L120-L160) 부근에 추가:

```cpp
cfg.enable_occlusion_mask = node.declare_parameter<bool>(
    "enable_occlusion_mask", cfg.enable_occlusion_mask);
cfg.rough_depth_roi_ratio = node.declare_parameter<double>(
    "rough_depth_roi_ratio", cfg.rough_depth_roi_ratio);
cfg.rough_depth_roi_ratio = std::clamp(cfg.rough_depth_roi_ratio, 0.1, 1.0);
cfg.rough_depth_lower_percentile = node.declare_parameter<double>(
    "rough_depth_lower_percentile", cfg.rough_depth_lower_percentile);
cfg.rough_depth_lower_percentile =
    std::clamp(cfg.rough_depth_lower_percentile, 0.05, 0.95);
cfg.mask_depth_margin_m = node.declare_parameter<double>(
    "mask_depth_margin_m", cfg.mask_depth_margin_m);
cfg.mask_depth_margin_m = std::max(0.0, cfg.mask_depth_margin_m);
```

### 5.5 `new_obj_detect_lane.cpp`

#### 5.5.1 Include

```cpp
#include <numeric>   // std::iota
#include <limits>    // std::numeric_limits (이미 다른 곳에서 쓰일 수 있음)
```

#### 5.5.2 멤버 추가

```cpp
cv::Mat owner_z_;                  // CV_32FC1, 이미지 크기, 매 프레임 재사용
std::vector<size_t> det_order_;
std::vector<float> det_rough_z_;
```

#### 5.5.3 detection 루프 재작성 (의사코드)

```cpp
const bool occlusion_on = cfg_.enable_occlusion_mask && dets.size() >= 2U;

const float * rough_z_ptr = nullptr;
cv::Mat * owner_ptr = nullptr;

if (occlusion_on) {
  // owner_z_ 준비 (지연 할당)
  if (owner_z_.empty() ||
      owner_z_.cols != depth.cols ||
      owner_z_.rows != depth.rows ||
      owner_z_.type() != CV_32FC1) {
    owner_z_ = cv::Mat(depth.rows, depth.cols, CV_32FC1,
                       cv::Scalar(std::numeric_limits<float>::max()));
  } else {
    owner_z_.setTo(std::numeric_limits<float>::max());
  }
  owner_ptr = &owner_z_;

  // Pass 1: rough depth
  det_rough_z_.assign(dets.size(), std::numeric_limits<float>::quiet_NaN());
  for (size_t i = 0; i < dets.size(); ++i) {
    det_rough_z_[i] = depth_processor_->estimate_rough_depth(
        depth, dets[i].box,
        static_cast<float>(cfg_.rough_depth_roi_ratio),
        static_cast<float>(cfg_.rough_depth_lower_percentile));
  }

  // 정렬: NaN을 끝으로, 같은 z는 detection index 오름차순 (안정 tie-break)
  det_order_.resize(dets.size());
  std::iota(det_order_.begin(), det_order_.end(), 0u);
  std::stable_sort(det_order_.begin(), det_order_.end(),
    [&](size_t a, size_t b) {
      const float za = det_rough_z_[a];
      const float zb = det_rough_z_[b];
      const bool nan_a = std::isnan(za);
      const bool nan_b = std::isnan(zb);
      if (nan_a && nan_b) return a < b;
      if (nan_a) return false;
      if (nan_b) return true;
      if (za != zb) return za < zb;
      return a < b;
    });
} else {
  // 기존 동작: 원래 순서, occlusion 미적용
  det_order_.resize(dets.size());
  std::iota(det_order_.begin(), det_order_.end(), 0u);
}

// 결과 임시 저장
struct PerDetResult {
  bool valid{false};
  YoloDepthProcessor::DepthResult depth_res;
  float Xb{0.f}, Yb{0.f}, Zb{0.f};
};
std::vector<PerDetResult> per_det(dets.size());

// Pass 2
for (size_t order_i = 0; order_i < det_order_.size(); ++order_i) {
  const size_t i = det_order_[order_i];
  const auto & det = dets[i];

  const float my_rough = occlusion_on
      ? det_rough_z_[i]
      : std::numeric_limits<float>::quiet_NaN();

  auto depth_res = depth_processor_->estimate(
      depth, det.box,
      depth_processor_->min_samples_for_class(det.class_id),
      fx, fy, cx, cy,
      owner_ptr, my_rough,
      static_cast<float>(cfg_.mask_depth_margin_m));

  // 디버그 그리기 (기존 wants_debug_image 블록 그대로 옮김)
  // ...

  if (!depth_res.valid) continue;

  float Xb=0, Yb=0, Zb=0;
  if (depth_res.has_base_rep) {
    Xb = depth_res.x_rep_m;
    Yb = depth_res.y_rep_m;
    Zb = depth_res.z_rep_m;
  } else {
    const float Xo = (depth_res.u - cx) / fx * depth_res.z_m;
    const float Yo = (depth_res.v - cy) / fy * depth_res.z_m;
    frame_transform_.optical_to_base(Xo, Yo, depth_res.z_m, Xb, Yb, Zb);
  }
  if (!base_filter_.passes(Xb, Yb, Zb)) continue;

  // ★ valid + base_filter 통과한 detection만 owner 등록
  if (occlusion_on && std::isfinite(my_rough)) {
    register_owner_z(owner_z_, det.box,
                     static_cast<float>(depth_processor_roi_ratio_value()),
                     my_rough);
  }

  per_det[i] = PerDetResult{true, depth_res, Xb, Yb, Zb};
}

// Publish 단계는 i = 0..dets.size() 원래 순서로 진행
// (marker id 안정성 + det_array 순서 보존)
for (size_t i = 0; i < dets.size(); ++i) {
  if (!per_det[i].valid) continue;
  // 기존 publish 코드 재사용
}
```

`register_owner_z()` 헬퍼 (file-local 익명 namespace에 둔다):

```cpp
void register_owner_z(cv::Mat & owner, const cv::Rect & bbox,
                      float roi_ratio, float rough_z)
{
  if (!std::isfinite(rough_z)) return;
  const cv::Rect clipped =
      bbox & cv::Rect(0, 0, owner.cols, owner.rows);
  if (clipped.area() <= 0) return;

  // ROI rect 계산 — estimate()의 ROI 산출 로직과 동일하게
  const float r = std::clamp(roi_ratio, 0.1f, 1.0f);
  const int rw = std::max(2, static_cast<int>(clipped.width * r));
  const int rh = std::max(2, static_cast<int>(clipped.height * r));
  const int rx = clipped.x + clipped.width / 2 - rw / 2;
  const int ry = clipped.y + clipped.height / 2 - rh / 2;
  const cv::Rect roi =
      cv::Rect(rx, ry, rw, rh) & cv::Rect(0, 0, owner.cols, owner.rows);
  if (roi.area() <= 0) return;

  // ROI 영역에서 owner_z를 min(현재값, rough_z)로 갱신
  cv::Mat sub = owner(roi);
  cv::min(sub, cv::Scalar(rough_z), sub);
}
```

> **참고**: `roi_ratio_`는 `YoloDepthProcessor` private 멤버다. 노드에서 직접 접근할 수 없으므로 둘 중 하나로 처리:
> - (a) `YoloDepthProcessor`에 `float roi_ratio() const { return roi_ratio_; }` getter 추가
> - (b) `cfg_.roi_ratio`를 노드에서 그대로 사용 (`cfg_`는 이미 멤버)
>
> (b)가 변경 최소. config의 값이 곧 processor의 `roi_ratio_`이므로 동일.

#### 5.5.4 marker / publish 순서

기존 marker id가 `marker_array.markers.size()` 기반이라 정렬 순서로 처리하면 id가 흔들린다. 위 의사코드처럼 **결과를 임시 저장 후 원래 detection index 순서로 publish**하면 marker id, det_array 순서가 모두 안정.

debug image의 박스 그리기는 정렬 순서로 처리해도 시각적 차이만 있으므로 그대로 둔다.

#### 5.5.5 JSON 디버그 출력

[new_obj_detect_lane.cpp:596-611](../../src/perception_2/src/new_obj_detect_lane.cpp#L596-L611) `wants_det_json` 블록에 다음 필드 추가:

```cpp
ss << ",\"rough_z\":" << depth_res.rough_z;
ss << ",\"masked_pixels\":" << depth_res.masked_pixels;
ss << ",\"samples\":" << depth_res.samples;
ss << ",\"repr_mode\":\"" << depth_res.repr_mode_used << "\"";
```

이 정보 없이는 occlusion mask가 실제로 픽셀을 잘라냈는지 정량 확인이 어렵다.

### 5.6 `params/yolo_fusion.yaml` / `lab_yolo_fusion.yaml`

```yaml
# 기존 항목 아래에 추가 — 1차에는 false로 두고 검증 후 켠다
enable_occlusion_mask: false
rough_depth_roi_ratio: 0.5
rough_depth_lower_percentile: 0.30
mask_depth_margin_m: 0.0
```

## 6. 새 파라미터 정리

| 파라미터 | 타입 | 기본값 | 의미 | 권장 범위 |
| --- | --- | --- | --- | --- |
| `enable_occlusion_mask` | bool | `false` | 2-pass + z-buffer 활성화 | 검증 후 실차에서 `true` |
| `rough_depth_roi_ratio` | double | `0.5` | rough depth 측정용 중앙 ROI 비율 | `0.4`~`0.6` |
| `rough_depth_lower_percentile` | double | `0.30` | rough depth percentile (가까운 표면 bias) | `0.20`~`0.40` |
| `mask_depth_margin_m` | double | `0.0` | owner_z + margin < my_rough_z 일 때만 skip. AD 1/10 스케일에서 검증된 값 | `0.0`~`0.10` |

## 7. 엣지 케이스와 대응

| 상황 | 동작 | 비고 |
| --- | --- | --- |
| 박스 1개 | occlusion 비활성 (`dets.size() < 2U` 가드) | 기존 동작 |
| 두 박스 비슷한 depth (rough 차이 < margin) | 양쪽 모두 owner 영향 안 받음 | margin이 보호 |
| rough_z가 NaN인 박스 | 정렬 끝, owner 등록 보류 | 신뢰도 가드 |
| invalid/base_filter drop된 detection | owner 등록 안 됨 | 정상 객체를 가리는 시나리오 차단 |
| 앞 박스가 뒤 박스를 거의 완전 덮음 | 뒤 박스 ROI에서 점유 영역만큼 샘플 차감. `min_samples` 미달 시 invalid | 정상 동작 |
| 큰 차량 bbox 안에 작은 표지판 | 표지판이 더 가까우면 표지판 ROI만 owner 등록 → 차량 영향 미미 | ROI 등록의 이점 |
| ROI 등록 영역 밖에 앞 객체 픽셀이 잡힘 | 그 픽셀은 owner 미등록 → 뒤 박스 sampling에 들어옴 | trade-off (7.1) |
| depth 해상도 ≠ RGB 해상도 | aligned_depth_to_color 가정 위반 | 기존 코드도 동일 가정 |

### 7.1 ROI 등록의 trade-off

**ROI만 등록**하면 detection 소실 risk는 줄지만, 앞 객체의 bbox 가장자리 픽셀(ROI 밖)은 마스킹되지 않는다. 이 픽셀들이 뒤 객체 ROI에 들어오면 occlusion 보호가 부분적으로만 작동한다.

대응:
- 1차에서는 ROI 등록으로 간다 (소실 risk가 우선).
- 실차에서 보호가 부족하면 `roi_ratio_`보다 약간 큰 등록 영역(`registration_ratio = roi_ratio_ + 0.1` 정도)으로 미세 조정.
- 이건 새 파라미터로 빼지 않고 1차에서는 `cfg_.roi_ratio` 그대로 사용.

### 7.2 self-mask 안전성

각 detection은 자기 estimate가 끝난 **후에** owner를 등록한다. 따라서 자기가 sampling하는 동안 z-buffer에는 자기 z가 없다. 자기 자신이 자기를 가리는 일은 발생하지 않는다.

또한 이미 등록된 더 가까운 owner들의 z는 자기 rough_z보다 작거나 같으므로, `owner + margin < my_rough_z` 조건은 자기 자신과는 무관하다.

## 8. 성능 영향

- `owner_z_.setTo(FLT_MAX)`: 640×480 × 4byte = 1.2MB 쓰기, 매 프레임 1회. 측정값 < 1ms.
- Pass 1: detection N개 × ROI당 ~144 샘플 = N×144 픽셀 read + percentile. N=10에서도 무시 가능.
- Pass 2: ROI 픽셀당 `at<float>` 1번. ROI당 ~400 샘플 × N. < 1ms.
- `cv::min` ROI 등록: ROI당 수천 픽셀 1회. detection당 < 0.5ms.

종합: Jetson Orin Nano에서 frame당 +2~3ms 미만 추정. `process_every_n_frames=1` 환경에서도 충분히 여유.

메모리: 1.2MB 추가 (owner_z 멤버). 기존 depth 버퍼 대비 미미.

## 9. 동작 검증 방법

### 9.1 회귀 (occlusion OFF)

`enable_occlusion_mask: false` 상태에서 기존 토픽 출력이 변경 전과 비트 단위로 동일한지 1회 확인. 같으면 OFF 경로가 안전하게 분기됐다는 증거.

### 9.2 단위 시나리오 (rosbag 재생)

1. 보행자 + 차량 겹침 장면이 들어간 rosbag 준비.
2. OFF로 실행 → 차량 detection의 `position.x`가 보행자 거리로 끌려가는지 확인.
3. ON으로 실행 → 차량이 자기 거리로 분리되는지 확인.
4. `publish_debug_image: true`로 ROI 사각형, `publish_detections_json: true`로 `rough_z`, `masked_pixels`, `samples`, `repr_mode` 정량 확인.
5. `repr_mode_used`가 여전히 `base_x_repeated_min`인지 확인 — fallback으로 자주 빠지면 ROI 등록이 너무 공격적이라는 신호.

### 9.3 detection 소실 회귀 테스트

가장 큰 risk는 ON으로 켰을 때 정상 detection이 사라지는 것. 다음 시나리오에서 detection 개수가 OFF 대비 감소하는지 확인:

- 단일 차량 정면, 거리 변화 1.5m → 4m: 변화 없어야 함.
- 단일 보행자: 변화 없어야 함.
- 가까운 표지판 + 멀리 차량 (겹침 없음): 변화 없어야 함.
- 차량 bbox 가장자리에 표지판 일부 겹침: 둘 다 살아남아야 함. `mask_depth_margin_m` 조정으로 보정.

### 9.4 핵심 시나리오

- **앞 보행자 + 뒤 차량 겹침**: ON에서 차량 거리 정상화.
- **앞 차 + 뒤 차 같은 차로**: 앞 차 ROI 등록, 뒤 차가 자기 거리.
- **비슷한 거리 두 객체**: rough_z 차이가 margin 미만이면 서로 영향 없음. ON/OFF 결과 거의 동일해야 함 (정상).

### 9.5 프레임 안정성

ON으로 켜고 정지 상태에서 30초 녹화 → detection 개수 시계열에서 flicker(짧은 누락)가 있는지 확인. flicker 빈도가 OFF 대비 유의하게 증가하면 ROI 등록이 과한 것이므로 `mask_depth_margin_m`을 키우거나 등록 영역을 줄인다.

## 10. 단계별 적용 순서

1. **(1)** Header API 확장 (`estimate` 기본값 nullptr/NaN/0 추가, 기존 호출부 무영향).
2. **(1)** `yolo_depth_processor.cpp` 샘플링 루프에 z-buffer skip 적용. `estimate_rough_depth` 추가. 빌드. **OFF 회귀 테스트 (9.1)**.
3. **(2)** Config / YAML 파라미터 4개 추가, **기본값 false 유지**. 빌드.
4. **(3)** `new_obj_detect_lane.cpp` 2-pass 리팩토링, `<numeric>` include, `register_owner_z` 헬퍼, publish 분리. 빌드. **OFF 회귀 테스트 재확인**.
5. **(3)** JSON 디버그 필드 추가.
6. **(4)** rosbag으로 ON 검증 (9.2~9.5).
7. **(4)** 실차에서 `mask_depth_margin_m` 튜닝 후 YAML에서 `enable_occlusion_mask: true`로 전환.

각 단계 후 워크스페이스 빌드 통과를 기준으로 끊는다.

## 11. 도입하지 않은 옵션

| 옵션 | 도입 안 한 이유 |
| --- | --- |
| Closest N% median (AD `median_thresholds`) | `kBaseXRepeatedMin`이 이미 비슷한 효과. 파라미터 폭증 우려 |
| 3D voxel mask | 메모리/연산 오버. z-buffer로 BFMC 충분 |
| Per-class mask 정책 | 1차에서는 모두 동일 처리. 실차 결과 보고 도입 검토 |
| owner의 owner-detection-index 저장 | 디버그용으로는 좋지만 1차 구현 부담. `rough_z` 하나면 검증 충분 |
| bbox 전체 대신 estimate가 실제 채택한 sample 위치만 등록 | 자료구조 복잡. ROI 등록이 충분히 보수적 |
| 동적으로 등록 영역 크기 조정 | 1차에서는 `cfg_.roi_ratio` 그대로. 필요 시 별도 파라미터 |

## 12. 주의 사항

- `owner_z_` 초기화에 `FLT_MAX` 사용. `+infinity`도 가능하나 OpenCV 일부 연산에서 inf 처리가 미묘하므로 큰 finite 값이 안전.
- `cv::min(sub, cv::Scalar(rough_z), sub)`은 OpenCV에서 지원. 같은 영역에 여러 detection이 등록되면 자동으로 더 작은 z(=가까운 owner)가 남는다.
- `process_every_n_frames > 1`일 때 skip된 frame에서는 occlusion 처리도 자동으로 건너뛴다 (estimate 자체가 호출 안 됨). 일관됨.
- aligned_depth_to_color 가정이 깨지면 occlusion 처리도 무효화된다. 이는 기존 base_x_repeated_min과 동일 전제이므로 추가 가드 불필요.

## 13. 한 줄 요약

`YoloDepthProcessor::estimate()`에 z-buffer(`CV_32FC1`)와 `my_rough_z`, `margin_m`을 인자로 추가하고, `process_frame()`에서 detection을 rough_z(중앙 ROI 하위 percentile) 오름차순으로 정렬해 가까운 박스부터 처리하면서 **valid + base_filter 통과 후에만** 자기 ROI를 z-buffer에 등록한다. binary mask 대신 z-buffer를 써서 `mask_depth_margin_m`이 자연스럽게 작동하고, ROI 등록으로 detection 소실 risk를 줄인다. 기능은 `enable_occlusion_mask` 플래그로 켜고 끄며 1차 YAML 기본값은 false다.
