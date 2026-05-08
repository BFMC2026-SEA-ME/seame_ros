# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 프로젝트 개요

BFMC 1/10 스케일 자율주행 대회용 ROS 2 스택. 하드웨어: **Jetson Orin Nano 8GB** + **Intel RealSense D455f**.
목표: 이론적 복잡도보다 실차 안정성 우선.

## 빌드 및 실행

```bash
# Jetson에서만 빌드 가능 (맥북 환경에는 ROS 2 미설치 → 빌드 검증 생략)
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# 실행 (DL 기반 Lab 모드 — 주 사용 launch)
ros2 launch seame_ros dl_global_follow.launch.py

# 실행 (HSV 기반 Lab 모드)
ros2 launch seame_ros global_follow.launch.py use_rviz:=true

# BFMC 시뮬레이션 모드
ros2 launch seame_ros bfmc_global_follow.launch.py use_sim_time:=true
```

## 아키텍처: 인식 → 계획 → 제어

### DL 파이프라인 (`dl_global_follow.launch.py`)

```
RealSense D455f
      ↓
[bisenet_lane_node.py]  ─── /lane_mask_perspective (class 1, 차선)
                        └── /stopline_mask_perspective (class 2, 정지선)
                                  ↓                           ↓
                     [ipm_lane_detection_model]   [ipm_lane_detection_model]
                       /lane_points_base            /stopline_points_base
                                  └──────────────────────┘
                                              ↓
                                   [lane_pf_localizer]
                                   ├─ 차선: occupancy grid map 매칭
                                   └─ 정지선: stopline_mask.png 매칭 (독립)
                                              ↓
                              /global_pose (PoseStamped) + TF: map→odom
                                              ↓
                                   [global_planning]
                              /global_path, /control_path (nav_msgs/Path)
                                              ↓
                                   [global_control_node]
                              /ackermann_cmd (AckermannDriveStamped)
```

**중요:** bisenet GPU 추론(40~60ms)이 카메라 주기(33ms)보다 길어 파이프라인 실효 주기는 ~15Hz.
`lane_callback`은 무거운 PF 연산을 mutex 밖에서 수행하고 결과만 lock하여 commit한다 (`laneLocalizerNode.cpp`).

**이중 맵 매칭:** PF가 `LanePFMapModel` 인스턴스 두 개를 유지. 차선 포인트는 OccupancyGrid 기반 `map_model_`에, 정지선 포인트는 `stopline_mask.png` 기반 `stopline_map_model_`에 각각 독립 매칭 후 가중치를 곱셈 융합(multiplicative)한다. 정지선이 보이지 않으면 stopline contribution은 중립(1.0)으로 처리된다.

## 패키지별 핵심 역할

| 패키지 | 주요 노드 | 소스 | 역할 |
|--------|-----------|------|------|
| `perception` | `bisenet_lane_node.py` | Python | BiSeNetV2 세그멘테이션 (launch에서 n_classes=3) |
| `perception` | `ipm_lane_detection_model` | `Ipm_lane_detection_model.cpp` | DL 마스크 BEV 변환 → lane/stopline points |
| `perception` | `lane_pf_localizer` | `laneLocalizerNode.cpp` | 파티클 필터 위치추정 |
| `perception_2` | `yolo_trt` / `tracking_node` | `yolo_trt.cpp`, `tracking_node.cpp` | TensorRT YOLO 추론 + 장애물 추적 |
| `planning` | `global_planning` | `global_planning.cpp` | A\* / CSV 경로 로드, 경로 평활화 |
| `planning` | `obstacle_path_patcher` | `scripts/` | 장애물 회피 패치 경로 생성 |
| `control` | `global_control_node` | `global_control_node.cpp` | Pure Pursuit + RAPP 속도 제어 |
| `lab_parking_system` | `simple_parking_orchestrator.py` | Python | 주차 오케스트레이터 |
| `robot_localization` | (외부 패키지) | — | IMU + Odom EKF → `/odometry/filtered` |

**서브패키지별 상세 CLAUDE.md:** `src/planning/CLAUDE.md`, `src/control/CLAUDE.md` (토픽 목록, 알고리즘 상세 포함)

## 파라미터 파일 위치

모든 파라미터는 `src/Params/`에 집중 관리:

| 파일 | 용도 |
|------|------|
| `config.yaml` | planning/control 공통 (lookahead 0.47~0.80m, 제어 30Hz) |
| `config_bfmc.yaml` | BFMC 대회용 설정 |
| `LanePF.yaml` | 파티클 필터 설정 |
| `lane_filtering.yaml` | IPM 차선 검출 파라미터 |
| `lab_lane_change.yaml` | 차선 변경 구간 정의 |
| `obstacle_path_patcher.yaml` | 장애물 회피 패치 경로 파라미터 |

## Perception 파라미터 영향

### `bisenet_lane_node.py`

- 입력 토픽: `/d455f/d455f/color/image_raw`
- 출력 토픽: `/lane_mask_perspective`, `/stopline_mask_perspective`
- `dl_global_follow.launch.py`는 `n_classes: 3`으로 실행한다. 노드 소스의 기본값은 `2`이므로 단독 실행 시 `n_classes:=3`을 명시하지 않으면 class 2 정지선 head가 맞지 않을 수 있다.
- `model_width/model_height`는 추론 입력 크기다. 현재 640x352. 크기를 키우면 멀리 있는 차선은 좋아질 수 있지만 Jetson에서 지연이 바로 증가한다.
- weight 로딩은 shape이 다른 key를 건너뛴다. 로그의 `skipped mismatched keys`가 크면 모델 head/class 수가 맞는지 먼저 확인한다.
- `device`는 기본 `cuda`. CUDA가 없으면 CPU로 fallback되지만 실차 주행용 속도가 나오지 않는다.

### `lane_filtering.yaml` / `ipm_lane_detection_model`

- `cam_height`, `cam_pitch`, `cam_x`, `cam_y`는 BEV 좌표계의 핵심 보정값이다. global pose가 전체적으로 앞/뒤/좌/우로 밀리면 PF보다 이 값을 먼저 의심한다.
- `x_min/x_max/y_min/y_max`는 IPM으로 펼칠 바닥 영역이다. 너무 넓히면 옆 차선/바닥 노이즈가 들어오고, 너무 좁히면 코너에서 point가 부족해진다.
- `x_filter_min/x_filter_max`는 publish되는 point의 전방 범위다. 현재 IPM은 최대 0.8m까지만 내보내는데, PF의 `lane_point_max_forward_x: 1.5`보다 먼저 이 필터가 적용된다.
- `downsample_stride`와 `target_points`는 point 수와 지연의 tradeoff다. point가 너무 적으면 `pts=3` 같은 PF 붕괴가 생기고, 너무 많으면 처리 지연이 커진다.
- HSV/BGR threshold는 HSV 기반 모드와 일부 전처리에 영향이 있다. DL 모드의 주 입력은 mask지만, 코드 경로를 바꿀 때 이 값들이 다시 영향권에 들어올 수 있다.
- `centerline_filter`는 현재 false. 켜면 centerline 생성 로직이 개입하므로 lane point 분포가 바뀌고 PF/제어 튜닝도 같이 봐야 한다.

### `LanePF.yaml` / `lane_pf_localizer`

- `num_particles`는 안정성과 CPU 사용량을 동시에 바꾼다. Jetson 기준 현재 700을 기준값으로 본다.
- `motion_*` noise는 odom 예측을 얼마나 믿을지 결정한다. 너무 작으면 잘못된 odom을 과신하고, 너무 크면 lane measurement가 불안정할 때 pose가 흔들린다.
- `lane_point_min_forward_x: 0.4` 때문에 가까운 0.4m 이내 lane point는 PF correction에 쓰이지 않는다. near-field만 잘 보이는 상황에서는 PF가 point 부족으로 약해질 수 있다.
- `likelihood_sigma`는 map-lane 거리 허용폭이다. 작으면 직선은 날카롭지만 코너/캘리브레이션 오차에 약하고, 크면 코너는 버티지만 직선 pose가 둔해진다.
- `likelihood_gain`은 weight 차이를 키우는 정도다. 너무 크면 순간 오검출에 빨려가고, 너무 작으면 map correction이 약하다.
- `map_odom_*_smoothing_gain`은 최종 TF가 PF 추정으로 따라가는 속도다. 높이면 회복은 빠르지만 흔들림도 커진다.
- 정지선 매칭은 `/stopline_points_base`와 `stopline_mask.png`가 둘 다 있어야 작동한다. 정지선이 안 보이는 구간에서는 contribution이 중립이라 차선 PF만 동작한다.

## 현재 주요 파라미터 상태 (LanePF.yaml)

튜닝 이력이 있는 값들. 변경 시 이 섹션도 업데이트할 것.

```yaml
num_particles: 700
likelihood_sigma: 0.038        # 0.030(원래) → 0.050(코너 허용) → 0.038(직선 안정성 절충)
likelihood_gain: 9.0           # 12.0 → 7.0 → 9.0
ema_alpha_min: 0.50
ema_alpha_max: 0.58            # 0.72(원래) → 0.58(흔들림 감소)
map_odom_xy_smoothing_gain: 0.40  # 0.25 → 0.30 → 0.40
map_odom_yaw_smoothing_gain: 0.35 # 0.20 → 0.25 → 0.35
map_odom_xy_coast_gain: 0.35
debug: false                   # true로 바꾸면 상세 [gate] 로그 복원
# 정지선 이중 매칭 파라미터
filter_partial_stoplines: false    # 구버전 옵션, 이중 맵으로 대체되어 비활성
stopline_mask_path: "stopline_mask.png"  # 상대경로 → share/perception/maps/ 자동 해석
stopline_likelihood_sigma: 0.04
stopline_likelihood_gain: 9.0
max_stopline_points: 30
stopline_point_min_forward_x: 0.1
stopline_point_max_forward_x: 1.5
stopline_point_max_abs_lateral_y: 0.28
```

**절대 켜지 말 것 (실차 테스트로 문제 확인됨):**
```yaml
use_path_prior: false              # 경로 쪽으로 끌어당김 → 실차에서 문제
use_path_proximity_filter: false   # 동일 이유
```

**조건부 활성 (tight threshold로 재활성):**
```yaml
use_low_confidence_path_recovery: true   # prior_sigma_m: 0.13, prior_mix: 0.55
low_confidence_path_recovery_match_confidence_max: 0.20
low_confidence_path_recovery_required_frames: 5
# 원래 비활성이었으나 더 타이트한 임계값으로 재활성. 문제 시 false로 되돌릴 것.
```

## 핵심 알고리즘 참고사항

**파티클 필터 게이팅** (`laneLocalizerNode.cpp:4272`):
- `final_weak_block`: `weighted_score < 0.45` OR `inlier_ratio < 0.55` → map→odom TF 업데이트 차단
- 원래 0.60/0.70이었으나 코너 IPM 오차 허용을 위해 낮춤

**PF 로그 해석:**
```
[PF] pts=50 match=0.92 inlier=1.00 mconf=0.77 allow_xy=1 allow_yaw=1 jhold=0  ← 정상
[PF] BLOCKED match=0.43 inlier=0.50 mconf=0.55 weak=1 jhold=0 allow_xy=0     ← TF 업데이트 차단
```
- `match`: weighted_score (map-lane 매칭 품질)
- `mconf`: match confidence (TF 업데이트 허용 여부 결정)
- `weak=1`: final_weak_block 활성 → TF 동결
- `jhold=1`: jump hold 활성 → 급격한 pose 변화 억제

**Pure Pursuit 제어** (`global_control_node.cpp`):
- RAPP adaptive lookahead: `Ld = min_ld + (v - min_v)/(max_v - min_v) × (max_ld - min_ld)`, 범위 0.47~0.80m
- 곡률 기반 감속 (전방 1.2m 스캔), 횡방향 오차 감속 (0.02m 이상)
- `steer_debug: false`, `control_debug_logs: false` (정상 운행 시 로그 없음)
- 상세 알고리즘·토픽 목록: `src/control/CLAUDE.md`

**BiSeNet 모델** (`bisenet_lane_node.py`):
- n_classes=3: 0=배경, 1=차선, 2=정지선
- class 1 → `/lane_mask_perspective`, class 2 → `/stopline_mask_perspective` 별도 발행
- `ipm_lane_detection_model`이 각각을 독립 BEV 변환 → `/lane_points_base`, `/stopline_points_base`
- PF는 두 포인트 클라우드를 별도 맵 모델에 매칭: 차선↔OccupancyGrid, 정지선↔stopline_mask.png

## Global Pose 디버깅 순서

1. `/lane_points_base`를 먼저 확인한다. base_link 기준 x/y 분포가 실제 차선 위치와 맞지 않으면 PF가 아니라 IPM/camera calibration 문제다.
2. `/stopline_points_base`는 정지선이 보일 때만 나와야 한다. 일반 차선이 stopline으로 섞이면 종방향 pose가 튈 수 있다.
3. `map->odom` TF 발행자가 하나인지 확인한다. PF의 `publish_map_odom_tf`가 true이면 다른 노드가 같은 TF를 동시에 publish하지 않게 한다.
4. `/control_path` 시작 pose와 실제 차량 시작 위치가 맞는지 확인한다. path 시작점이 틀리면 PF 초기화도 틀어진 상태에서 시작한다.
5. `debug: true`로 `[PF] pts/match/inlier/mconf/weak/jhold` 로그를 본다. `pts`가 낮으면 perception, `match/inlier`가 낮으면 map/IPM 정합, `jhold/weak`가 계속 1이면 gating 문제다.
6. map 파일(`track*.graphml`, `.pgm`, `stopline_mask.png`)과 CSV path가 같은 좌표계/스케일인지 확인한다. 맵 버전이 섞이면 global pose가 정상적으로 수렴할 수 없다.

**정지선 맵 관리** (`src/perception/scripts/mark_stoplines.py`):
- 인터랙티브 GUI로 bfmc_track.pgm 위에 정지선 영역을 마우스 드래그로 지정
- `map/bfmc/stoplines.yaml` (좌표 기록) + `map/bfmc/stopline_mask.png` (바이너리 마스크) 생성
- 빌드 시 `share/perception/maps/`에 자동 설치됨 (CMakeLists.txt 조건부 install)

## 알려진 문제 및 미해결 과제

- **pts=3 구간**: 특정 트랙 구간(교차로/횡단보도)에서 차선 포인트가 3개로 급감 → PF 붕괴 후 잘못된 위치로 수렴 가능. 근본 해결 미완.
- **파이프라인 구조적 지연**: camera→global_pose까지 ~100ms 고유 지연 (bisenet 추론 한계).
- **직선 흔들림**: global_pose가 직선에서도 약간 흔들릴 수 있음 — PF 추정 특성, 절대값 신뢰 금지.

## 개발 전제

- **맥북에서는 빌드/실행 불가** — colcon build 검증 단계 생략.
- **global pose는 흔들릴 수 있음** — 절대값으로 신뢰하지 말 것.
- **기존 topic/TF/launch 구조 유지** — 함부로 바꾸지 말 것.
- Jetson 환경: 연산량·지연·메모리 항상 고려. 불필요한 subscriber/복사/무거운 모델 금지.
- 큰 리팩토링보다 작은 patch 우선.

## Git 협업 원칙

- `main`은 여러 명이 push하므로 `fetch first`는 정상 상황이다. 원격 변경을 통합한 뒤 push한다.
- `git pull`에서 divergent branches가 나오면 의도를 명시한다. 일반적으로 이 repo에서는 히스토리를 깔끔하게 유지하려면 `git pull --rebase origin main`을 우선 고려한다.
- rebase/merge 전에는 `git status`로 로컬 수정 파일을 확인한다. 덮어쓰기 경고가 나오는 파일은 commit 또는 stash 후 진행한다.
- 강제 push는 명시 요청 없이는 하지 않는다.

## 코드 수정 원칙

1. 실행 흐름과 root cause 먼저 파악
2. 왜 문제가 생겼는지 설명 후 수정
3. 무엇을 왜 바꿨는지 함께 설명
4. 실차 테스트 기준 검증 방법 제시

**Think Before Coding** — 가정을 명시적으로 밝히고, 해석이 여럿이면 물어보고 시작.

**Surgical Changes** — 수정 요청된 곳만 변경. 인접 코드 개선·리팩토링 금지.
