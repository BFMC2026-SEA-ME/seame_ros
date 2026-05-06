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
[bisenet_lane_node.py]         /lane_mask_perspective (mono8, GPU 추론 ~40-60ms)
      ↓
[ipm_lane_detection_model]     /lane_points_base (PointCloud2, base_link 기준)
      ↓
[lane_pf_localizer]            /global_pose (PoseStamped) + TF: map→odom
      ↓
[global_planning]              /global_path, /control_path (nav_msgs/Path)
      ↓
[global_control_node]          /ackermann_cmd (AckermannDriveStamped)
```

**중요:** bisenet GPU 추론(40~60ms)이 카메라 주기(33ms)보다 길어 파이프라인 실효 주기는 ~15Hz.
`lane_callback`은 무거운 PF 연산을 mutex 밖에서 수행하고 결과만 lock하여 commit한다 (`laneLocalizerNode.cpp:2764`).

## 패키지별 핵심 역할

| 패키지 | 주요 노드 | 소스 | 역할 |
|--------|-----------|------|------|
| `perception` | `bisenet_lane_node.py` | Python | BiSeNetV2 세그멘테이션 (n_classes=3) |
| `perception` | `ipm_lane_detection_model` | `Ipm_lane_detection_model.cpp` | DL 마스크 BEV 변환 → lane points |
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

## 현재 주요 파라미터 상태 (LanePF.yaml)

튜닝 이력이 있는 값들. 변경 시 이 섹션도 업데이트할 것.

```yaml
num_particles: 700
likelihood_sigma: 0.038        # 0.030(원래) → 0.050(코너 허용) → 0.038(직선 안정성 절충)
likelihood_gain: 9.0           # 12.0 → 7.0 → 9.0
ema_alpha_max: 0.58            # 0.72(원래) → 0.58(흔들림 감소)
map_odom_xy_smoothing_gain: 0.30  # 0.25 → 0.40 → 0.30
map_odom_yaw_smoothing_gain: 0.25 # 0.20 → 0.35 → 0.25
map_odom_xy_coast_gain: 0.35
debug: false                   # true로 바꾸면 상세 [gate] 로그 복원
```

**절대 켜지 말 것 (실차 테스트로 문제 확인됨):**
```yaml
use_path_prior: false              # 경로 쪽으로 끌어당김 → 실차에서 문제
use_low_confidence_path_recovery: false  # 동일 이유
use_path_proximity_filter: false   # 동일 이유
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
- 세 클래스 모두 map matching에 사용 (pred > 0 → 마스크 포함)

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

## 코드 수정 원칙

1. 실행 흐름과 root cause 먼저 파악
2. 왜 문제가 생겼는지 설명 후 수정
3. 무엇을 왜 바꿨는지 함께 설명
4. 실차 테스트 기준 검증 방법 제시

**Think Before Coding** — 가정을 명시적으로 밝히고, 해석이 여럿이면 물어보고 시작.

**Surgical Changes** — 수정 요청된 곳만 변경. 인접 코드 개선·리팩토링 금지.
