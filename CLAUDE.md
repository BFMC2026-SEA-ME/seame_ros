# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 프로젝트 개요

BFMC 1/10 스케일 자율주행 대회용 ROS 2 스택. 하드웨어: **Jetson Orin Nano 8GB** + **Intel RealSense D455f**.
목표: 이론적 복잡도보다 실차 안정성 우선.

## 빌드 및 실행

```bash
# 빌드 (맥북 환경에서는 실행 불가 - Jetson에서만 가능)
source /opt/ros/humble/setup.zsh
colcon build --symlink-install
source install/setup.bash

# 실행 (Lab 모드)
ros2 launch seame_ros global_follow.launch.py use_rviz:=true

# BFMC 시뮬레이션 모드
ros2 launch seame_ros bfmc_global_follow.launch.py use_sim_time:=true
```

> **주의**: 이 개발 환경(맥북)에는 ROS 2가 설치되어 있지 않습니다. `colcon build` 실행 불가. 빌드 검증 단계 생략.

## 아키텍처: 인식 → 계획 → 제어

```
RealSense D455f
      ↓
[ipm_lane_detection_cpp]    /lane_points_base (PointCloud2, base_link 기준)
      ↓
[lane_pf_localizer]         /global_pose (PoseStamped) + TF: map→odom
      ↓
[global_planning]           /global_path, /control_path (nav_msgs/Path)
      ↓
[global_control_node]       /ackermann_cmd (AckermannDriveStamped)
```

## 패키지별 핵심 역할

| 패키지 | 주요 노드 | 역할 |
|--------|-----------|------|
| `perception` | `ipm_lane_detection_cpp`, `lane_pf_localizer` | IPM 차선 검출 + 파티클 필터 위치추정 |
| `planning` | `global_planning` | A\* 또는 CSV 경로 로드, 경로 평활화 |
| `control` | `global_control_node` | Pure Pursuit 조향 + 속도 조절 (RAPP) |
| `seame_msgs` | - | 커스텀 ROS 2 메시지 정의 |
| `bfmc_parking_system` / `lab_parking_system` | - | 주차 로직 (환경별 분리) |

## 파라미터 관리

모든 파라미터는 `src/Params/`에 집중 관리:
- `config.yaml` — planning/control 공통 (lookahead: 0.41~0.65m, 제어 주기: 40Hz)
- `config_bfmc.yaml` — BFMC 대회용 설정
- `lane_filtering.yaml` — IPM 차선 검출 파라미터 (카메라 높이 0.27m, HSV 임계값 등)
- `LanePF.yaml` — 파티클 필터 설정 (500 파티클)
- `lab_lane_change.yaml` / `sim_lane_change.yaml` — 차선 변경 구간 정의

## 핵심 알고리즘 참고사항

**IPM 차선 검출** (`src/perception/src/Ipm_lane_detector.cpp`):
- BEV 변환 → HSV+BGR 이중 임계값 → 극좌표 최근접 필터링 (120 bins, ±30°)

**파티클 필터 위치추정** (`src/perception/src/laneLocalizerNode.cpp`):
- 500 파티클, OccupancyGrid 맵 기반 likelihood, 클러스터 지배 감지 (0.40m gating)

**경로 계획** (`src/planning/src/global_planning.cpp`):
- 상태: (prev_node, curr_node) — 방향 전환 패널티 포함 A\*
- 0.03m 간격 균일 재샘플링 + Chaikin/Catmull-Rom/B-spline 평활화
- 모드: `default`(CSV 로드), `click_node`(A\*), `local`(차선 변경), `parking`

**Pure Pursuit 제어** (`src/control/src/global_control_node.cpp`):
- RAPP adaptive lookahead: `Ld = clamp(v × 1.5, 0.41, 0.65)`
- 차선 중심선 보정 (2차 다항식 피팅, 최대 ±0.15 rad)
- 곡률 기반 감속, 횡방향 오차 감속 (0.02m 이상 시 감속 시작)

## 개발 전제 (AGENTS.md 요약)

- Jetson 환경: 연산량·지연·메모리 항상 고려. 불필요한 subscriber/복사/무거운 모델 금지.
- **global pose는 흔들릴 수 있음** — 절대값으로 신뢰하지 말 것.
- **기존 topic/TF/launch 구조 유지** — 함부로 바꾸지 말 것.
- D455f 노이즈 존재 — 경계값 설계 시 마진 확보.
- 큰 리팩토링보다 작은 patch 우선.

## 코드 수정 원칙

1. 실행 흐름과 root cause 먼저 파악
2. 왜 문제가 생겼는지 설명 후 수정
3. 무엇을 왜 바꿨는지 함께 설명
4. 실차 테스트 기준 검증 방법 제시

## 코딩 가이드라인

**Think Before Coding** — 가정을 명시적으로 밝히고, 해석이 여럿이면 물어보고 시작.

**Simplicity First** — 요청된 것만 구현. 불필요한 추상화/유연성/에러핸들링 추가 금지.

**Surgical Changes** — 수정 요청된 곳만 변경. 인접 코드 개선·리팩토링 금지.
