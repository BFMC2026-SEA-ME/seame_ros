# Class-aware NMS 적용 계획

작성일: 2026-04-29
대상 워크스페이스: `/home/dongmin/seame/seame_ros`

## 1. 문제 정의

YOLO postprocess의 NMS([yolo_trt.cpp:161-200](../../src/perception_2/src/yolo_trt.cpp#L161-L200))가 **class-agnostic**으로 동작하고 있어, 보행자(class 11)와 차량(class 12)처럼 **다른 클래스의 bbox**가 IoU > `nms_threshold`(0.45)면 score 낮은 쪽이 통째로 사라진다.

### 1.1 실측 증상

- 차량 bbox 안에 보행자가 들어간 장면: 보행자 score(0.7)가 차량 score(0.87)보다 낮으면 **보행자가 NMS에서 제거**
- `/yolo/roi_debug`에는 보행자 박스 자체가 안 그려짐 (NMS 후 detection이 사라졌으니 후속 단계에 입력으로 넘어가지 않음)
- `/yolo/detections_info`에도 차량만 나타남
- 차량을 치우면 보행자가 다시 나타남 → IoU 비교 대상이 사라져서 NMS에서 살아남기 때문

### 1.2 왜 이게 잘못인가 — NMS의 본래 목적

NMS는 "같은 객체를 중복으로 잡은 박스들"을 합치는 것이다.

- 한 차량을 box 2개가 잡았으면 → 둘 중 하나만 남기는 게 맞음 (같은 객체)
- 보행자와 차량이 IoU 큰 위치에 있으면 → **둘 다 남겨야 함** (서로 다른 객체)

class-agnostic NMS는 후자의 케이스를 잘못 처리한다. BFMC처럼 **여러 클래스가 한 화면에 공존**하는 환경에서 부적합.

### 1.3 사용자 직관과 일치

> "근데 nms는 같은 클래스끼리 겹쳤을 때 아님??"

정확히 표준 동작이며, 현재 코드가 표준에서 벗어나 있는 상태. 이번 변경은 **새 기능 추가가 아니라 표준으로 정정**하는 것.

## 2. "2D 이미지 겹침이 흔한데 NMS를 약화하면 문제없나?"에 대한 답

### 2.1 같은 클래스 중복 — 그대로 정리됨

- 차 1대를 box 2개가 잡음 → IoU 큼, **클래스 같음** → NMS 적용, 하나만 남음 ✓
- 보행자 1명을 box 2개가 잡음 → 마찬가지 ✓

NMS의 본래 기능은 그대로 유지된다.

### 2.2 다른 클래스 겹침 — 둘 다 살아남음

- 보행자 + 차량 겹침 → **클래스 다름** → IoU 무관하게 통과
- 차량 + 신호등(등 위) → 클래스 다름 → 통과
- 표지판 + 횡단보도(가까이) → 클래스 다름 → 통과

이게 의도한 동작이고, 이후 단계의 occlusion mask 로직이 제대로 작동하기 위한 전제 조건이기도 하다.

### 2.3 잠재적 부작용 — 모델 혼동

같은 박스를 모델이 두 가지 클래스로 동시에 출력하는 경우 (예: 학습 데이터에 노이즈가 있어 작은 차량을 차량/표지판 둘 다로 분류):

- 현재 (class-agnostic): score 높은 쪽만 남음 (의도치 않게 tie-breaker 역할)
- 변경 후 (class-aware): 둘 다 살아남음

이는 다운스트림에서 score 기반으로 한 번 더 거를 수 있는 문제고, BFMC YOLO 모델이 이런 혼동을 자주 일으키지는 않을 것으로 보임. 실제 발생 시 `score_threshold`(현재 0.7) 상향으로 대응 가능.

→ **얻는 이득(다른 클래스 보존)이 잠재 부작용보다 압도적으로 큼**.

## 3. 현재 코드 흐름

### 3.1 postprocess 안에서 NMS 호출

[yolo_trt.cpp:203-266](../../src/perception_2/src/yolo_trt.cpp#L203-L266) `postprocess()`:

```cpp
std::vector<cv::Rect> boxes_list;
std::vector<float> scores_list;
std::vector<int> classes_list;

for (int i = 0; i < num_boxes; ++i) {
  // best_class, best_score 추출
  ...
  boxes_list.emplace_back(...);
  scores_list.push_back(best_score);
  classes_list.push_back(best_class);   // ★ 이미 모으고 있음
}

std::vector<int> keep_idx = nms(boxes_list, scores_list);   // ★ classes_list 안 넘김
```

**핵심 관찰**: `classes_list`는 이미 만들어져 있는데 nms 호출에 전달되지 않는다. 단순히 인자로 넘기면 끝.

### 3.2 NMS 내부 루프

[yolo_trt.cpp:161-201](../../src/perception_2/src/yolo_trt.cpp#L161-L201):

```cpp
std::vector<int> YoloTRT::nms(
  const std::vector<cv::Rect> & boxes,
  const std::vector<float> & scores)
{
  // score 내림차순 정렬
  std::sort(indices.begin(), indices.end(), [&](int a, int b) {
    return scores[a] > scores[b];
  });

  std::vector<int> keep;
  while (!indices.empty()) {
    int i = indices[0];
    keep.push_back(i);
    if (keep.size() >= top_k_) break;

    std::vector<int> new_indices;
    for (size_t j = 1; j < indices.size(); ++j) {
      int current_idx = indices[j];
      cv::Rect intersection = boxes[i] & boxes[current_idx];
      float iou = ...;
      if (iou <= nms_thresh_) {
        new_indices.push_back(current_idx);
      }
      // class_id 비교 없음 ← 여기가 문제
    }
    indices = new_indices;
  }
  return keep;
}
```

## 4. 변경 설계

### 4.1 핵심 아이디어

NMS 루프에서 `i`(현재 keep할 박스)와 `current_idx`(비교 대상)의 **class_id가 다르면 IoU 비교를 건너뛰고 무조건 살린다**. class_id가 같을 때만 기존 IoU 로직을 적용.

```cpp
if (class_ids[i] != class_ids[current_idx]) {
  new_indices.push_back(current_idx);   // 다른 클래스 → 무조건 살림
  continue;
}
// 같은 클래스만 IoU 비교
cv::Rect intersection = ...;
float iou = ...;
if (iou <= nms_thresh_) {
  new_indices.push_back(current_idx);
}
```

### 4.2 변경 범위 요약

| 파일 | 변경 |
|---|---|
| [include/perception_2/yolo_trt.hpp](../../src/perception_2/include/perception_2/yolo_trt.hpp) | `nms()` 시그니처에 `const std::vector<int> & class_ids` 추가 |
| [src/yolo_trt.cpp](../../src/perception_2/src/yolo_trt.cpp) | `nms()` 구현에 클래스 비교 분기 추가, `postprocess()`에서 호출 시 `classes_list` 전달 |

총 3군데 수정, 각각 1~3줄.

YAML/launch/topic/메시지 포맷 변경 없음.

## 5. 파일별 상세 변경

### 5.1 `yolo_trt.hpp`

```cpp
// 현재
std::vector<int> nms(
    const std::vector<cv::Rect> & boxes,
    const std::vector<float> & scores);

// 변경 후
std::vector<int> nms(
    const std::vector<cv::Rect> & boxes,
    const std::vector<float> & scores,
    const std::vector<int> & class_ids);   // ← 추가
```

### 5.2 `yolo_trt.cpp` — `nms()` 구현

[yolo_trt.cpp:161-201](../../src/perception_2/src/yolo_trt.cpp#L161-L201):

```cpp
std::vector<int> YoloTRT::nms(
  const std::vector<cv::Rect> & boxes,
  const std::vector<float> & scores,
  const std::vector<int> & class_ids)   // ← 추가
{
  if (boxes.empty()) {
    return {};
  }

  std::vector<int> indices(scores.size());
  std::iota(indices.begin(), indices.end(), 0);

  std::sort(indices.begin(), indices.end(), [&](int a, int b) {
    return scores[a] > scores[b];
  });

  std::vector<int> keep;
  while (!indices.empty()) {
    int i = indices[0];
    keep.push_back(i);
    if (keep.size() >= static_cast<size_t>(top_k_)) {
      break;
    }

    std::vector<int> new_indices;
    for (size_t j = 1; j < indices.size(); ++j) {
      int current_idx = indices[j];

      // ★ 추가: 다른 클래스는 IoU 비교 없이 통과
      if (class_ids[i] != class_ids[current_idx]) {
        new_indices.push_back(current_idx);
        continue;
      }

      cv::Rect intersection = boxes[i] & boxes[current_idx];
      float inter_area = static_cast<float>(intersection.area());
      float union_area =
        static_cast<float>(boxes[i].area() + boxes[current_idx].area()) - inter_area;
      float iou = inter_area / (union_area + 1e-7f);

      if (iou <= nms_thresh_) {
        new_indices.push_back(current_idx);
      }
    }
    indices = new_indices;
  }

  return keep;
}
```

### 5.3 `yolo_trt.cpp` — `postprocess()` 호출 부분

[yolo_trt.cpp:257](../../src/perception_2/src/yolo_trt.cpp#L257):

```cpp
// 현재
std::vector<int> keep_idx = nms(boxes_list, scores_list);

// 변경 후
std::vector<int> keep_idx = nms(boxes_list, scores_list, classes_list);
```

`classes_list`는 이미 [yolo_trt.cpp:207, 250](../../src/perception_2/src/yolo_trt.cpp#L207-L250)에서 만들어져 있으므로 **추가 자료구조 불필요**.

## 6. 엣지 케이스와 동작 비교

| 시나리오 | 현재 (class-agnostic) | 변경 후 (class-aware) |
|---|---|---|
| 같은 차량 1대, box 2개 | IoU > 0.45 → 1개만 남음 | 같음 — 1개만 남음 ✓ |
| 같은 보행자 1명, box 2개 | 1개만 남음 | 같음 ✓ |
| 보행자 + 뒤 차량 (IoU > 0.45) | 보행자 사라짐 ✗ | **둘 다 살아남음** ✓ |
| 표지판 + 신호등 (가까이 위치) | 한쪽 사라질 수 있음 | 둘 다 살아남음 ✓ |
| 모델이 같은 박스를 두 클래스로 출력 (드문 케이스) | score 높은 쪽 1개 | 둘 다 살아남음 (downstream에서 score로 정리 가능) |
| 차량 + 차량 (다른 차 2대 인접) | 같은 클래스라 IoU 비교 → 겹침 크면 1개만 | 같음 — 겹침 크면 1개만 |
| 모든 클래스 detection 0개 | 빈 결과 | 같음 |

## 7. 성능 영향

NMS 루프 안에 정수 비교 1번(`class_ids[i] != class_ids[current_idx]`) + 분기 1개 추가. detection 수 N개에서 O(N²) 복잡도는 그대로, 상수항만 미미하게 증가. **측정 불가능한 수준의 부하**.

`classes_list` 인자 추가는 vector reference라 복사 없음.

## 8. 동작 검증 방법

### 8.1 회귀 — 단일 클래스 시나리오

같은 차량 1대를 정면에서 촬영. 변경 전후 detection 수가 동일해야 함 (NMS가 같은 클래스 중복 제거를 정상적으로 수행).

```bash
ros2 topic echo /yolo/detections_info --full-length
# detection 1개만 나오는지 확인
```

### 8.2 핵심 — 다른 클래스 겹침

보행자 + 차량을 겹치게 배치 (보행자가 차량 bbox 안에 들어가도록).

- 변경 전: `/yolo/detections_info`에 차량(class 12) 1개만
- 변경 후: 차량 + 보행자(class 11) **둘 다 publish**

`/yolo/roi_debug`에서도 둘 다 초록 박스가 그려지는지 확인.

### 8.3 다중 클래스 정상

표지판, 신호등, 차량, 보행자가 한 화면에 있는 장면. 모두 살아남는지 확인.

### 8.4 occlusion mask와의 연동 확인

이번 NMS 수정 후 `enable_occlusion_mask: true`로 전환하면 비로소 occlusion 로직이 의미를 가짐 (다른 클래스 둘 다 살아남아야 occlusion 처리할 대상이 생기므로). 보행자(앞) + 차량(뒤) 겹침에서:

- 보행자 자기 거리로 publish
- 차량이 보행자 distance로 끌려가지 않고 자기 거리로 publish

→ 보행자/차량 둘 다 정확한 distance로 분리된다는 게 최종 검증.

## 9. 단계별 적용 순서

1. **(1)** `yolo_trt.hpp` nms 시그니처 수정.
2. **(1)** `yolo_trt.cpp` nms 구현 안에 클래스 비교 분기 추가.
3. **(1)** `yolo_trt.cpp` postprocess의 nms 호출에 `classes_list` 전달.
4. **(1)** 빌드 통과 확인 (`colcon build --packages-select perception_2`).
5. **(2)** rosbag 또는 실차로 8.1 회귀 테스트.
6. **(2)** 8.2 핵심 시나리오 (보행자 + 차량 겹침) 검증.
7. **(3)** 8.3 다중 클래스 검증.
8. **(4)** `enable_occlusion_mask: true`로 전환 후 8.4 연동 검증.

각 단계 후 빌드/동작 확인을 기준으로 끊는다.

## 10. 도입하지 않은 옵션

| 옵션 | 도입 안 한 이유 |
|---|---|
| `nms_threshold: 0.45 → 0.7` (수치만 완화) | 같은 클래스 중복까지 같이 살림 — 부작용 발생. 근본 해결 아님 |
| Soft-NMS | 구현 복잡도 증가. BFMC 시나리오에 과한 변경 |
| 클래스 그룹 NMS (예: 보행자/차량은 같은 그룹, 표지판은 별도) | 그룹 정의가 모호. 단순 class-aware로 충분 |
| Class-aware threshold per class | 파라미터 폭증. 1차 구현 단순화 우선 |

## 11. 한 줄 요약

`yolo_trt.cpp`의 NMS에 `class_ids` 인자를 추가하고 루프 안에서 다른 클래스끼리는 IoU 비교를 건너뛰게 하면, 보행자/차량 같은 다른 클래스 객체들이 한 화면에서 겹쳐도 둘 다 살아남아 BFMC가 요구하는 표준 multi-class detection 동작이 된다. 변경량은 3군데 (시그니처/구현/호출) 1~3줄씩, 자료구조 추가 없음, 성능 영향 없음.
