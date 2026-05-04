# YOLO Fusion 파라미터 분석

작성일: 2026-04-27

## 검토 대상

- C++ 노드: `src/perception_2/src/new_obj_detect_lane.cpp`
- YAML: `src/perception_2/params/yolo_fusion.yaml`
- 파라미터 로더: `src/perception_2/src/yolo_fusion_config.cpp`
- 관련 처리 코드: `yolo_trt.cpp`, `yolo_depth_processor.cpp`, `yolo_frame_transform.hpp`

`new_obj_detect_lane.cpp`는 `YoloPathFusionNode`라는 ROS 2 노드를 만들고, `load_yolo_fusion_config()`로 ROS 파라미터를 읽은 뒤 TensorRT YOLO 추론, depth 기반 3D 위치 추정, base_link 필터링, 선택적 map 변환 및 디버그 출력을 수행한다.

## 전체 실행 흐름

1. 노드 시작 시 `load_yolo_fusion_config(*this)`로 파라미터를 읽는다.
2. `engine_path`, `score_threshold`, `nms_threshold`, `top_k`로 `YoloTRT`를 생성한다.
3. depth 처리기는 전체 config를 받아 ROI, depth range, 대표 depth 선택 방식, 카메라 외부 파라미터를 사용한다.
4. RGB compressed image, aligned depth image, camera info를 항상 subscribe한다.
5. 출력 publisher는 publish flag가 켜진 항목만 생성한다.
6. worker thread는 최신 RGB에 가장 가까운 depth를 `sync_tolerance_sec` 안에서 찾는다.
7. `process_every_n_frames` 조건에 따라 일부 RGB frame은 추론하지 않고 버린다.
8. 실제 추론은 적어도 하나의 출력 topic에 subscriber가 있을 때만 수행된다.
9. YOLO 2D bbox마다 depth ROI에서 대표 depth/base 좌표를 계산하고 `BaseLinkFilter`를 통과한 객체만 publish한다.

중요한 운영 포인트: `publish_detections_msg: true`여도 `/yolo/detections`에 subscriber가 없으면 해당 출력은 `wants_det_msg == false`가 된다. 모든 출력에 subscriber가 없으면 `needs_processing == false`가 되어 YOLO 추론 자체를 하지 않는다.

## YAML 적용값과 코드 기본값 차이

| 그룹 | 파라미터 | YAML 값 | 코드 기본값 | 차이 |
| --- | --- | ---: | ---: | --- |
| 모델 | `engine_path` | `/home/dongmin/seame/seame_simulation/src/perception/model/model.engine` | `/home/seame/bfmc_ws/seame_simulation/src/perception/model/model.engine` | 실행 환경 의존 경로가 다름 |
| 입력 topic | `rgb_topic` | `/d455f/d455f/color/image_raw/compressed` | `/camera/color/image_raw/compressed` | D455f용으로 override |
| 입력 topic | `depth_topic` | `/d455f/d455f/aligned_depth_to_color/image_raw` | `/camera/aligned_depth_to_color/image_raw` | D455f용으로 override |
| 입력 topic | `camera_info_topic` | `/d455f/d455f/color/camera_info` | `/camera/color/camera_info` | D455f용으로 override |
| 처리 주기 | `process_every_n_frames` | `1` | `2` | YAML은 매 frame 추론 |
| TF | `use_tf_latest` | `false` | `true` | YAML은 RGB stamp 기준 TF 조회 |
| 디버그 | `publish_debug_image` | `true` | `false` | YAML은 디버그 이미지 publisher 생성 |
| Depth ROI | `roi_ratio` | `0.8` | `0.25` | YAML은 bbox 중심의 큰 ROI 사용 |
| Depth 샘플 | `min_samples` | `20` | `30` | YAML은 더 적은 샘플도 허용 |
| 대표값 | `depth_repr_mode` | `base_x_repeated_min` | `median` | YAML은 base_link x 기준 가장 가까운 반복 cluster 사용 |
| base filter | `min_base_x_m` | `0.15` | `0.0` | 차량 바로 앞 15 cm 이내 제거 |
| z filter | `min_base_z_m` | `-0.06` | `-0.5` | 지면 아래 노이즈를 더 강하게 제거 |
| z filter | `max_base_z_m` | `1.0` | `1.5` | 높은 객체/노이즈를 더 강하게 제거 |
| 카메라 외부값 | `cam_height` | `0.27` | `0.2742` | 약간 다름 |
| 카메라 외부값 | `cam_pitch` | `0.3735005` | `0.3548264884` | YAML pitch가 더 큼 |
| 카메라 외부값 | `cam_x` | `-0.042` | `-0.032` | 1 cm 뒤로 보정 |
| 카메라 외부값 | `cam_y` | `-0.02` | `0.0` | 좌우 offset 적용 |
| 카메라 외부값 | `cam_z` | `0.195` | `0.24` | 4.5 cm 낮게 보정 |

## 모델 및 YOLO 후처리 파라미터

| 파라미터 | YAML 값 | 사용 위치 | 의미 및 영향 |
| --- | ---: | --- | --- |
| `engine_path` | `/home/dongmin/seame/seame_simulation/src/perception/model/model.engine` | `YoloTRT` 생성자 | TensorRT engine 파일 경로. 비어 있으면 `MODEL_ENGINE_PATH` 환경변수 fallback을 시도하지만, YAML 값이 비어 있지 않으면 해당 경로를 그대로 사용한다. 파일이 없으면 노드 시작 실패. |
| `score_threshold` | `0.7` | `YoloTRT::postprocess()` | 각 anchor/box의 class score 중 최고값이 이 값보다 낮으면 detection 제거. 높이면 false positive는 줄지만 작은/먼 객체 누락 가능성이 커진다. |
| `nms_threshold` | `0.45` | `YoloTRT::nms()` | NMS IoU threshold. 기존 keep box와 IoU가 이 값보다 크면 중복으로 보고 제거한다. 낮추면 중복 제거가 강해지고, 너무 낮으면 가까운 객체가 하나로 합쳐질 수 있다. |
| `top_k` | `100` | `YoloTRT::nms()` | NMS 후 최대 keep 개수. BFMC 주행에서는 100이면 충분히 크며, 너무 크게 잡아도 후속 depth 계산 횟수가 늘 수 있다. |

현재 YOLO 출력은 bbox, score, class_id만 사용한다. class name 매핑은 이 노드 안에 없고, marker color에서 class `12`와 `0`만 특별 처리한다.

## 입력 Topic 및 동기화 파라미터

| 파라미터 | YAML 값 | 사용 위치 | 의미 및 영향 |
| --- | ---: | --- | --- |
| `rgb_topic` | `/d455f/d455f/color/image_raw/compressed` | RGB subscription | `sensor_msgs::msg::CompressedImage`로 받는다. OpenCV `imdecode()`로 BGR frame으로 변환한다. |
| `depth_topic` | `/d455f/d455f/aligned_depth_to_color/image_raw` | depth subscription | `sensor_msgs::msg::Image`로 받는다. RGB bbox와 같은 image 좌표계를 쓰려면 aligned depth여야 한다. |
| `camera_info_topic` | `/d455f/d455f/color/camera_info` | camera info subscription | `K[0], K[4], K[2], K[5]`에서 `fx, fy, cx, cy`를 읽는다. intrinsics가 없거나 `fx/fy`가 비정상이면 frame 처리를 중단한다. |
| `sync_tolerance_sec` | `0.05` | `find_nearest_depth_locked()` | RGB stamp와 depth stamp 차이가 50 ms 이하인 depth 중 가장 가까운 것을 사용한다. 너무 작으면 처리 frame이 줄고, 너무 크면 움직이는 상황에서 depth/RGB mismatch가 커진다. |
| `frame_buffer_size` | `4` | RGB/depth deque | RGB와 depth buffer 각각의 최대 크기. 코드에서 최소 1로 보정한다. |
| `process_every_n_frames` | `1` | worker loop | `1`이면 모든 처리 가능 RGB frame을 추론한다. `2`이면 2 frame마다 1번만 추론한다. 로더에서 최소 1로 clamp한다. |

동기화는 message_filters를 쓰지 않고, 직접 deque에서 최신 RGB와 가장 가까운 depth를 찾는 구조다. depth buffer prune cutoff는 `max(0.1, sync_tolerance_sec * 2.0)`초를 사용하므로 현재 YAML 기준 오래된 depth는 RGB 처리 시점보다 0.1초 이전이면 제거된다.

## 출력 및 publish 제어 파라미터

| 파라미터 | YAML 값 | 출력 타입 | 실제 동작 |
| --- | ---: | --- | --- |
| `publish_detections_msg` | `true` | `vision_msgs::msg::Detection3DArray` | `/yolo/detections` publisher 생성. detection pose와 bbox center는 `base_frame` 기준이다. |
| `detections_msg_topic` | `/yolo/detections` | topic name | class_id는 문자열로 저장되고, bbox size는 임시로 `0.1 x 0.1 x 0.1` 고정이다. |
| `publish_detections_json` | `false` | `std_msgs::msg::String` | true이면 JSON 배열 형태로 base_link 좌표를 publish한다. |
| `detections_info_topic` | `/yolo/detections_info` | topic name | JSON 출력 topic. 현재 YAML에서는 publisher 미생성. |
| `publish_detections_map` | `false` | `vision_msgs::msg::Detection3DArray` | true이면 base_link 좌표를 `map_frame`으로 TF 변환해 publish한다. |
| `detections_map_topic` | `/yolo/detections_map` | topic name | map 좌표 Detection3DArray. 현재 YAML에서는 publisher 미생성. |
| `publish_detections_map_xy` | `false` | `std_msgs::msg::String` | true이면 `class_id,map_x,map_y` 줄 단위 문자열을 publish한다. |
| `detections_map_xy_topic` | `/yolo/detections_map_xy` | topic name | 현재 YAML에서는 publisher 미생성. |
| `publish_markers` | `false` | `visualization_msgs::msg::MarkerArray` | true이면 base_link 기준 sphere marker를 publish한다. |
| `marker_topic` | `/yolo/obstacle_markers` | topic name | marker lifetime은 0.2초. class 12는 green, class 0은 red, 기타는 blue. |
| `publish_debug_image` | `true` | `sensor_msgs::msg::Image` | `/yolo/roi_debug` publisher 생성. subscriber가 있으면 디버그 이미지를 만들기 위해 frame clone과 drawing을 수행한다. |
| `debug_image_topic` | `/yolo/roi_debug` | topic name | 녹색 YOLO bbox, 빨간 depth ROI, 대표 depth/mode/count 텍스트를 그린다. |

주의: publisher 생성 여부와 별개로 `process_frame()`은 각 publisher의 `get_subscription_count() > 0` 조건을 확인한다. 따라서 rosbag 기록, tracker, RViz, image viewer 등 실제 subscriber가 없으면 추론이 돌지 않는다. 실차 테스트 중 노드가 조용해 보이면 먼저 `/yolo/detections` 또는 `/yolo/roi_debug` subscriber 존재 여부를 확인해야 한다.

## Frame 및 TF 파라미터

| 파라미터 | YAML 값 | 사용 위치 | 의미 및 영향 |
| --- | ---: | --- | --- |
| `base_frame` | `base_link` | Detection3D header, marker header, map TF source | 기본 3D detection 출력 좌표계. |
| `map_frame` | `map` | map 출력 TF target | map 출력 flag가 켜져 있을 때만 사용한다. |
| `use_tf_latest` | `false` | TF lookup | false이면 RGB stamp 시점의 `map <- base_link` TF를 찾는다. true이면 최신 TF를 쓴다. |

현재 YAML에서는 map 출력이 모두 false라서 `map_frame`과 `use_tf_latest`는 실질적으로 사용되지 않는다. map 출력을 켤 경우 `use_tf_latest: false`는 시간적으로 더 정확하지만, TF buffer에 해당 RGB stamp의 transform이 없으면 출력이 누락된다. global pose가 흔들리는 환경에서는 base_link 출력만 쓰는 현재 설정이 더 단순하고 디버깅하기 쉽다.

## Depth ROI 및 대표 depth 파라미터

| 파라미터 | YAML 값 | 사용 위치 | 의미 및 영향 |
| --- | ---: | --- | --- |
| `roi_ratio` | `0.8` | depth ROI 생성 | YOLO bbox 중심을 기준으로 bbox width/height의 80% 크기 ROI를 만든다. 큰 ROI는 샘플 수가 안정적이지만 배경 depth가 섞일 수 있다. |
| `min_samples` | `20` | depth 유효성 검사 | ROI 안에서 depth range를 통과한 샘플 수가 이 값보다 적으면 detection을 버린다. |
| `min_samples_by_class` | `""` | class별 min sample override | `"12:30,0:15"` 같은 문자열을 parsing한다. 현재는 비어 있어서 모든 class가 `min_samples=20`을 사용한다. 잘못된 token은 조용히 무시된다. |
| `depth_scale` | `0.001` | 16UC1 depth 변환 | 16-bit depth raw 값을 meter로 바꾸는 scale. RealSense aligned depth가 mm 단위 16UC1이면 0.001이 맞다. 32FC1 depth에서는 raw float 값을 그대로 meter로 사용한다. |
| `min_depth_m` | `0.05` | depth sample filter | 이보다 가까운 depth sample은 제거한다. 0 값과 극근거리 noise 방지 목적. |
| `max_depth_m` | `3.0` | depth sample filter | 3 m보다 먼 sample은 제거한다. BFMC 1/10 차량에서 계산량과 오탐을 줄이는 실용 범위. |
| `depth_repr_mode` | `base_x_repeated_min` | 대표 depth/base 좌표 선택 | base_link x가 가장 가까운 cluster를 찾고, 충분히 반복되면 그 cluster의 median base 좌표를 사용한다. 실패하면 median fallback. |
| `base_x_eps_m` | `0.06` | base_x cluster 범위 | ROI 후보 중 최소 Xb에서 +6 cm 이내 sample을 같은 가까운 cluster로 본다. |
| `base_x_min_count` | `6` | cluster 신뢰도 | 가까운 cluster sample이 최소 6개 이상이어야 한다. |
| `base_x_min_ratio` | `0.15` | cluster 신뢰도 | 가까운 cluster sample이 후보 sample의 15% 이상이어야 한다. 실제 요구량은 `max(base_x_min_count, ceil(base_x_min_ratio * candidate_count))`. |
| `repr_exclude_bottom_v_ratio` | `0.05` | 후보 ROI vertical 제한 | ROI 하단 5%를 base_x 후보에서 제외한다. 바닥/그림자 depth가 섞이는 것을 줄이는 목적. |
| `repr_min_v_ratio` | `0.35` | 후보 ROI vertical 제한 | ROI 상단 35%는 base_x 후보에서 제외한다. |
| `repr_max_v_ratio` | `0.92` | 후보 ROI vertical 제한 | ROI normalized vertical 위치가 0.92 이하인 sample만 base_x 후보가 된다. |

현재 mode에서 모든 valid sample은 `min_samples`와 median fallback에는 포함된다. 다만 `base_x_repeated_min` 대표값 후보는 ROI의 세로 구간 `0.35 <= v_norm <= min(0.92, 1 - 0.05)`에 해당하는 sample만 사용한다. 현재 값에서는 `0.35 <= v_norm <= 0.92`다.

`depth_repr_mode`는 로더에서 `median`, `repeated_min`, `base_x_repeated_min`만 허용하고, 다른 문자열은 `median`으로 바꾼다. 하지만 현재 `YoloDepthProcessor` 구현상 `repeated_min`은 별도 repeated-min 로직이 없고 median fallback 경로로 동작한다. 실제 특수 로직은 `base_x_repeated_min`에만 있다.

## Base Link 필터 파라미터

| 파라미터 | YAML 값 | 의미 및 영향 |
| --- | ---: | --- |
| `use_base_link_filter` | `true` | true이면 base_link 좌표가 지정 범위를 벗어난 detection을 publish하지 않는다. |
| `use_base_link_z_filter` | `true` | true이면 z 범위까지 검사한다. false이면 x/y만 검사한다. |
| `min_base_x_m` | `0.15` | 차량 기준 전방 15 cm보다 가까운 detection 제거. 차량 본체/센서 근처 noise 제거에 유리하지만 바로 앞 장애물 누락 가능성이 있다. |
| `max_base_x_m` | `3.0` | 3 m보다 먼 detection 제거. `max_depth_m`과 같은 상한이라 이중 제한 역할을 한다. |
| `min_base_y_m` | `-1.0` | 좌우 범위 하한. base_link convention에 따라 부호 해석 필요. |
| `max_base_y_m` | `1.0` | 좌우 범위 상한. 트랙 폭 대비 넉넉한 값. |
| `min_base_z_m` | `-0.06` | 지면보다 약간 아래까지 허용. 더 낮은 값은 depth noise로 보고 제거. |
| `max_base_z_m` | `1.0` | 너무 높은 detection 제거. BFMC scale에서는 충분히 큰 값. |

필터는 depth 대표값 계산 이후, publish 직전에 적용된다. 필터를 통과하지 못한 detection은 Detection3D, JSON, map, marker 모두에서 제거된다.

## 카메라 외부 파라미터

| 파라미터 | YAML 값 | 사용 위치 | 의미 및 영향 |
| --- | ---: | --- | --- |
| `cam_height` | `0.27` | `YoloFrameTransform` | 이름상 카메라 높이지만 현재 수식에서는 최종 `Zb` 계산에서 더했다가 다시 빠져 결과에 실질적으로 영향을 주지 않는다. |
| `cam_pitch` | `0.3735005` rad | `YoloFrameTransform` | optical 좌표를 base_link 좌표로 회전할 때 사용한다. 약 21.4도. Xb/Zb 모두에 직접 영향을 준다. |
| `cam_x` | `-0.042` m | `YoloFrameTransform` | base_link 기준 카메라 x offset. 최종 Xb에 더해진다. |
| `cam_y` | `-0.02` m | `YoloFrameTransform` | base_link 기준 카메라 y offset. 최종 Yb에 더해진다. |
| `cam_z` | `0.195` m | `YoloFrameTransform` | base_link 기준 카메라 z offset. 최종 Zb에 더해진다. |

현재 변환식은 다음과 같다.

```text
rot_y = -Xo
rot_z = -Yo
rot_x = Zo

dx     = rot_x * cos(pitch) + rot_z * sin(pitch)
dz_cam = -rot_x * sin(pitch) + rot_z * cos(pitch)
dy     = rot_y

Xb = dx + cam_x
Yb = dy + cam_y
Zb = dz_cam + cam_z
```

코드에는 `dz = dz_cam + cam_height`, `Zb = dz + cam_z - cam_height` 형태로 작성되어 있어 `cam_height`가 상쇄된다. 의도한 모델이 `cam_z` 대신 `cam_height`를 쓰는 것이었다면 현재 파라미터 이름과 실제 효과가 어긋나 있다. 실차에서 z filter를 쓰므로 pitch와 z offset 검증이 중요하다.

## 현재 YAML 설정의 실차 관점 해석

- 매 frame 추론(`process_every_n_frames: 1`)이므로 지연은 줄지만 Jetson Orin Nano에서 GPU/CPU 부하가 커질 수 있다.
- `publish_debug_image: true` 자체는 publisher 생성만 의미하지만, `/yolo/roi_debug`에 subscriber가 붙으면 매 frame clone/draw가 추가된다. 실차 주행 중에는 디버그 구독을 끊거나 YAML에서 false로 낮추는 편이 안정적이다.
- `roi_ratio: 0.8`과 `base_x_repeated_min` 조합은 큰 ROI에서 가장 가까운 반복 cluster를 잡으려는 설정이다. 장애물 앞면을 잡는 데는 유리하지만, bbox 하단이나 주변 바닥/배경 depth가 섞이면 fallback이 자주 날 수 있다.
- `min_base_x_m: 0.15`는 차량 앞 아주 가까운 노이즈 제거에는 좋지만, 정지 직전의 가까운 장애물 판단에는 누락 가능성이 있다.
- map 출력이 꺼져 있어 global pose 흔들림의 영향을 받지 않는다. 현재 주석과 로그도 base_link output only 흐름과 맞다.
- `engine_path`가 simulation workspace 쪽 절대경로다. Jetson 배포 환경에서 같은 경로가 없으면 시작 즉시 실패한다.

## 검증 방법

1. 파라미터 적용 확인
   - `ros2 param get /yolo_path_fusion_node engine_path`
   - `ros2 param get /yolo_path_fusion_node depth_repr_mode`
   - `ros2 param get /yolo_path_fusion_node process_every_n_frames`

2. 입력 topic 확인
   - `ros2 topic hz /d455f/d455f/color/image_raw/compressed`
   - `ros2 topic hz /d455f/d455f/aligned_depth_to_color/image_raw`
   - `ros2 topic echo --once /d455f/d455f/color/camera_info`

3. 추론이 실제로 도는지 확인
   - `/yolo/detections` 또는 `/yolo/roi_debug`에 subscriber를 붙인다.
   - `ros2 topic hz /yolo/detections`
   - `ros2 topic hz /yolo/roi_debug`

4. depth 대표값 확인
   - `/yolo/roi_debug`를 image viewer로 보고 초록 bbox, 빨간 ROI, `repr_mode_used`, `candidate_count`, `near_x_count`, `xmin`을 확인한다.
   - `base_x_repeated_min_fallback_threshold`가 자주 보이면 `base_x_eps_m`, `base_x_min_count`, `base_x_min_ratio`, ROI 세로 제한값을 조정 후보로 본다.

5. base_link 좌표 sanity check
   - 정지한 차량 앞 0.5 m, 1.0 m, 1.5 m에 객체를 두고 `/yolo/detections`의 x/y/z를 기록한다.
   - x가 실제 거리와 일정하게 어긋나면 `cam_pitch`, `cam_x`, `cam_z`를 우선 확인한다.
   - z filter로 객체가 사라지면 `min_base_z_m`, `max_base_z_m` 또는 카메라 외부 파라미터를 확인한다.

## 개선/주의 제안

1. `engine_path`는 실차 Jetson 경로 기준으로 정리하는 것이 안전하다. 절대경로를 계속 쓸 경우 launch/YAML이 환경별로 갈라질 수 있다.
2. `repeated_min` mode는 현재 실질적으로 median fallback처럼 동작한다. 사용할 계획이 없다면 문서에서 제외하거나, 필요하면 실제 repeated-min 구현을 추가하는 편이 혼동이 적다.
3. `cam_height`가 현재 변환 결과에 영향을 주지 않는 점은 확인이 필요하다. 의도한 파라미터가 `cam_z` 하나라면 이름을 정리하고, 높이와 z offset을 분리하려던 의도라면 수식을 재검토해야 한다.
4. 실차 주행 중에는 `publish_debug_image` 또는 디버그 subscriber 때문에 부하가 증가하지 않는지 확인해야 한다.
5. `process_every_n_frames: 1`에서 프레임 드랍이나 제어 지연이 보이면 먼저 `2`로 올려서 안정성을 비교하는 것이 간단한 완화책이다.
6. `min_samples_by_class`는 작은 표지판/신호등과 큰 차량이 같은 `min_samples`를 쓰는 문제를 줄일 수 있다. class별 detection 크기 차이가 크면 `"class_id:sample_count"` 형태로 튜닝할 가치가 있다.
