# Regulated Adaptive Pure Pursuit (RAPP) 개발 계획

## 개요

현재 Pure Pursuit 기반 컨트롤러를 RAPP으로 개선한다.  
기존 Nearest Index 안정화, Lane Correction, Steering Rate Limit은 **그대로 유지**하고,  
Adaptive Lookahead와 Speed Regulation 두 부분만 교체한다.

---

## 파이프라인

```
Global Path
   ↓
Nearest Index 안정화         ← 현재 코드 유지 (branch hop, heading consistency)
   ↓
Adaptive Lookahead           ← [변경] 속도 비례로 교체
   ↓
Curvature 계산               ← [추가] 경로 3점 기반 곡률 계산
   ↓
Steering Command             ← 현재 PP 공식 유지
   ↓
Lane Correction              ← 현재 코드 유지
   ↓
Curvature-based Speed Limit  ← [변경] 물리 기반으로 교체
   ↓
Steering Rate Limit          ← 현재 코드 유지
   ↓
Ackermann Command
```

---

## 개발 항목

### P1 — 핵심 변경 (먼저 진행)

#### 1. Speed-proportional Adaptive Lookahead

**파일:** `src/global_control_node.cpp`, `include/control/global_control_node.hpp`

**현재 문제:**  
속도와 무관하게 lookahead가 고정 → 저속 오버슈팅, 고속 반응 지연

**변경 내용:**
```
현재: Ld = clamp(lookahead_distance_, min_lookahead_, max_lookahead_)
변경: Ld = clamp(v_current × lookahead_time_, min_lookahead_, max_lookahead_)
```

**추가 파라미터:**
```yaml
lookahead_time: 1.5        # [s] 속도 비례 계수 (튜닝 대상)
```

**제거 파라미터:**
```yaml
lookahead_distance         # 고정값 제거 (min/max는 유지)
```

**구현 위치:** `on_timer()` 내 Ld 계산부, `compute_lookahead_target_base_windowed()` 호출 전

---

#### 2. 경로 곡률 계산 함수

**파일:** `src/global_control_node.cpp`, `include/control/global_control_node.hpp`

**내용:**  
nearest_idx 근처 3점으로 경로 곡률 κ 계산 (Menger curvature 공식)

```
κ = 2 * |cross(b-a, c-a)| / (|b-a| * |c-a| * |b-c|)
```

**새 함수:**
```cpp
double compute_path_curvature(
    const nav_msgs::msg::Path & path,
    int anchor_idx) const;
```

**반환값:** κ (1/m), 계산 불가 시 0.0

**구현 시 주의:**
- 3점 간격이 너무 좁으면 수치 오차 → 최소 간격(e.g. 0.05m) 보장
- 직선 구간에서 κ → 0 처리 필요 (분모 0 방지)
- nearest_idx 기준 ±N개 범위 내에서 충분히 떨어진 두 점 선택

---

#### 3. Curvature-based Speed Limit

**파일:** `src/global_control_node.cpp`

**현재 문제:**  
헤딩 오차 기반 감속은 휴리스틱 → 파라미터 의존도 높고 물리적 의미 없음

**변경 내용:**
```
현재: speed_scale = f(heading_error_preview)
변경: v_regulated = sqrt(max_lateral_accel_ / max(κ, κ_min_))
      requested_speed = min(requested_speed, v_regulated)
```

**추가 파라미터:**
```yaml
max_lateral_accel: 1.5     # [m/s²] 최대 횡가속도 (1/10 스케일 기준 튜닝)
min_curvature: 0.001       # [1/m] 직선 구간 0 나눔 방지
```

**제거 파라미터:**
```yaml
adaptive_speed_enable              # 구조에 통합
speed_preview_distance             # 제거
target_heading_slow_start_deg      # 제거
target_heading_slow_full_deg       # 제거
target_heading_min_scale           # 제거
```

**구현 위치:** `on_timer()` 내 speed 계산부, lane error 감속 앞에 삽입

---

### P2 — 파라미터 정리 (P1 완료 후)

**목적:** 교체된 로직의 잔여 파라미터 제거, config.yaml 정리

| 제거 대상 파라미터 | 이유 |
|--------------------|------|
| `lookahead_distance` | `lookahead_time`으로 대체 |
| `adaptive_speed_enable` | 항상 활성화 (구조에 통합) |
| `speed_preview_distance` | curvature-based로 대체 |
| `target_heading_slow_start_deg` | 제거 |
| `target_heading_slow_full_deg` | 제거 |
| `target_heading_min_scale` | 제거 |

**수정 파일:**
- `src/global_control_node.cpp` — LoadParam(), on_timer()
- `include/control/global_control_node.hpp` — 멤버 변수
- `src/Params/config.yaml` — 파라미터 항목
- `src/Params/config_bfmc.yaml` — 파라미터 항목
- `src/control/CLAUDE.md` — 파라미터 문서 업데이트

---

### P3 — 검증 및 튜닝 (P2 완료 후)

#### 튜닝 순서

1. **lookahead_time 튜닝**
   - rosbag 재생 + RViz로 lookahead target 시각화
   - 직선: 목표점이 너무 멀거나 가깝지 않은지 확인
   - 코너: 코너 진입 전 Ld가 자연스럽게 줄어드는지 확인

2. **max_lateral_accel 튜닝**
   - 코너에서 감속 시작 지점 확인
   - 값이 크면 감속 없음 → 코너에서 이탈
   - 값이 작으면 과도한 감속 → 직선에서도 느림
   - 1/10 스케일 초기값: `1.5 m/s²` 권장

3. **통합 테스트**
   - lab track 전체 주회
   - 코너 진입/탈출 속도 확인
   - 주차 구간 저속 정밀도 확인

#### 확인 지표

| 지표 | 목표 |
|------|------|
| 코너 이탈 없음 | 기존 대비 동등 이상 |
| 직선 평균 속도 | 기존 대비 유지 또는 향상 |
| 조향 진동 | 기존 대비 감소 |
| 파라미터 수 | 60개 → 45개 이하 |

---

## 진행 일정 (3주)

```
Week 1
├── Day 1~2: P1-1 (Speed-proportional Lookahead) 구현 + rosbag 검증
├── Day 3~4: P1-2 (경로 곡률 계산 함수) 구현 + 단위 검증
└── Day 5:   P1-3 (Curvature-based Speed Limit) 구현

Week 2
├── Day 1~2: P1 통합 + rosbag 전체 검증
├── Day 3:   P2 파라미터 정리
└── Day 4~5: 실차 기본 튜닝 (lookahead_time, max_lateral_accel)

Week 3
├── Day 1~3: 실차 코스 전체 튜닝
├── Day 4:   엣지 케이스 (주차, 교차로, 램프) 확인
└── Day 5:   최종 파라미터 고정 + 백업
```

---

## 변경하지 않는 부분

- Nearest Index 안정화 (branch hop, heading consistency, strict path order)
- Lane centerline 보정 전체 (`lane_kp_`, `lane_heading_kp_` 등)
- Steering Rate Limit (alpha filter, flip rate)
- 주차 모드 분리 구조 (parking_cmd_split)
- Pose staleness 처리 (aging threshold, stop threshold)
- Goal stop 로직

---

## 파일별 변경 범위

| 파일 | 변경 내용 |
|------|-----------|
| `include/control/global_control_node.hpp` | 멤버 변수 추가/제거, `compute_path_curvature` 선언 |
| `src/global_control_node.cpp` | `LoadParam()`, `on_timer()`, 새 함수 구현 |
| `src/Params/config.yaml` | 파라미터 추가/제거 |
| `src/Params/config_bfmc.yaml` | 파라미터 추가/제거 |
| `src/control/CLAUDE.md` | 알고리즘 설명 업데이트 |
