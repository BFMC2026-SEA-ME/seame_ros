# 직선 구간 yaw 흔들림 → 조향 oscillation 해결 플랜 (2026-05-09)

## 문제

직선 구간에서 lane point 수 부족 → PF yaw 추정 불안정 → `global_pose` yaw
흔들림 → Pure Pursuit lookahead point가 vehicle frame 기준으로 좌우로
왔다갔다 → 조향 oscillation → 차선 이탈.

PF는 `map_odom_*_smoothing_gain`으로 어느 정도 완화하고 있지만, lane point
수가 극단적으로 적은 구간(pts=3~10)에서는 근본적으로 yaw 품질이 낮다.

---

## 핵심 통찰

| 소스 | 단기 yaw 안정성 | 장기 yaw 정확도 |
|------|----------------|----------------|
| `/odometry/filtered` (IMU+EKF) | 높음 | 낮음 (드리프트) |
| `/global_pose` (PF) | 낮음 (noise) | 높음 (map 보정) |

두 소스의 장점을 합치는 **complementary filter**가 핵심 아이디어.

---

## 방법 A: Complementary filter on yaw (권장)

**구현 위치:** `src/control/src/global_control_node.cpp`

### 구조

1. `/odometry/filtered` 추가 구독 (이미 PF가 쓰고 있어 토픽 존재)
2. Pure Pursuit에서 pose yaw를 직접 쓰는 대신 filtered yaw 사용:

```
control_yaw = β * pf_yaw + (1 - β) * odom_yaw
```

- `β` 낮을수록 odom 의존 → 직선 안정성↑, 장기 드리프트↑
- `β` 높을수록 PF 의존 → 글로벌 일관성↑, 단기 흔들림↑
- 권장 시작값: `β = 0.40` (실차 튜닝 필요)

### 주의사항

- odom yaw와 PF yaw는 누적 드리프트로 angle wrap이 다를 수 있음.
  각도 차이는 반드시 `atan2(sin(Δ), cos(Δ))` 로 normalize 해서 계산.
- odom yaw는 `/odometry/filtered`의 `pose.pose.orientation` quaternion을
  yaw로 변환해서 사용.

### 파라미터

`src/Params/config.yaml`에 추가:

```yaml
yaw_complementary_beta: 0.40   # 0.0=odom only, 1.0=pf only
```

---

## 방법 B: Path tangent 기준 heading error (더 근본적)

Pure Pursuit에서 vehicle yaw 대신 **path nearest point의 tangent 방향**을
heading reference로 사용.

```
path_tangent_yaw = atan2(path[i+1].y - path[i].y,
                         path[i+1].x - path[i].x)
heading_error = angle_to_lookahead - path_tangent_yaw
```

직선 구간에서는 path tangent가 일정 → PF yaw 흔들림이 heading error에
영향 없음. 커브에서는 tangent가 자연스럽게 방향을 따라가므로 일반성도 유지.

**단점:** Pure Pursuit 내부 lookahead point 탐색 로직을 수정해야 함.
방법 A보다 변경 범위가 넓다.

---

## 방법 C: Steering 출력 low-pass filter (가장 간단)

```
steer_out = (1 - γ) * prev_steer + γ * raw_steer
```

- 구현은 가장 단순
- 응답성이 떨어져 코너 진입/탈출 시 지연이 생길 수 있음
- 다른 방법과 병행 보조 수단으로만 사용

---

## 구현 순서

| 순서 | 작업 | 난이도 | 효과 |
|------|------|--------|------|
| 1 | 방법 A: complementary filter | C++ ~40줄 + YAML | 직선 즉각 안정화 |
| 2 | β 실차 튜닝 | 파라미터 조정 | 커브/직선 balance |
| 3 | 방법 B: path tangent heading | C++ 로직 수정 | 근본 해결 |
| 4 | 방법 C: steering low-pass | C++ ~5줄 | 보조 |

**최소 권장:** 방법 A만으로 충분히 효과가 날 가능성이 높음.

---

## 검증 방법

1. `steer_debug: true` 로 바꿔 조향 출력 로그 확인
2. 직선 구간에서 `/global_pose` yaw 와 `control_yaw` 를 동시에 plot →
   complementary 효과 시각화
3. 직선 구간 oscillation 감소 + 코너 추종 성능 유지 확인

---

## 관련 파일

| 파일 | 역할 |
|------|------|
| `src/control/src/global_control_node.cpp` | Pure Pursuit 메인 구현 |
| `src/control/CLAUDE.md` | 토픽 목록, 알고리즘 상세 |
| `src/Params/config.yaml` | control 파라미터 |
