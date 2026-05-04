# Regulated Adaptive Pure Pursuit (RAPP) 개발 계획

## 진행 상태

| 단계 | 상태 | 완료일 |
|------|------|--------|
| P1 — 핵심 알고리즘 구현 | ✅ 완료 | 2026-04-28 이전 |
| P2 — 파라미터 정리 | ✅ 완료 | 2026-04-28 이전 |
| P3-A — LanePF 튜닝 | ✅ 완료 | 2026-04-28 |
| P3-B — False attractor 코드 fix | 🔲 미완료 | — |
| P3-C — max_lateral_accel 실차 튜닝 | 🔲 미완료 | — |
| P3-D — 전체 랩 검증 | 🔲 미완료 | — |

---

## 개요

Pure Pursuit 기반 컨트롤러를 RAPP으로 개선.  
기존 Nearest Index 안정화, Lane Correction, Steering Rate Limit은 **그대로 유지**하고,  
Adaptive Lookahead와 Speed Regulation 두 부분만 교체.

---

## 파이프라인

```
Global Path
   ↓
Nearest Index 안정화         ← 유지 (branch hop, heading consistency)
   ↓
Adaptive Lookahead           ← [P1 완료] 속도 비례
   ↓
Curvature 계산               ← [P1 완료] 경로 3점 Menger curvature
   ↓
Steering Command             ← PP 공식 유지
   ↓
Lane Correction              ← 유지 (현재 disabled)
   ↓
Curvature-based Speed Limit  ← [P1 완료] 물리 기반
   ↓
Steering Rate Limit          ← 유지
   ↓
Ackermann Command
```

---

## P1 — 핵심 변경 ✅ 완료

### 1. Speed-proportional Adaptive Lookahead
```
Ld = clamp(v_current × lookahead_time_, min_lookahead_, max_lookahead_)
```

### 2. 경로 곡률 계산
```
κ = 2 * |cross(b-a, c-a)| / (|b-a| * |c-a| * |b-c|)   (Menger curvature)
```
전방 `curvature_preview_dist` 거리 안에서 최대 κ를 스캔.

### 3. Curvature-based Speed Limit
```
v_regulated = sqrt(max_lateral_accel_ / κ_max)
requested_speed = min(requested_speed, v_regulated)
```

---

## P2 — 파라미터 정리 ✅ 완료

제거된 파라미터:
- `lookahead_distance` → `lookahead_time`으로 대체
- `adaptive_speed_enable` → 항상 활성 (구조에 통합)
- `speed_preview_distance` → curvature-based로 대체
- `target_heading_slow_start_deg`, `target_heading_slow_full_deg`, `target_heading_min_scale` → 제거

---

## P3-A — LanePF 튜닝 ✅ 완료 (2026-04-28)

### 변경 내용 (`src/Params/LanePF.yaml`)

| 파라미터 | 이전 | 현재 | 이유 |
|----------|------|------|------|
| `lane_point_max_abs_lateral_y` | 0.40 | 0.25 | 횡단보도/교차로 노이즈 필터 강화 |
| `odom_yaw_prior_sigma_deg` | 6.0 | 3.0 | 차선 희박 구간 yaw 드리프트 억제 |
| `odom_yaw_prior_mix` | 0.45 | 0.70 | odom 헤딩 prior 강화 |

### 효과
- 횡단보도 구간 이탈 감소
- 교차로/직선 희박 구간 PF yaw 드리프트 억제 → 직진 안정성 개선

### 시도 후 롤백한 것
- **motion noise 감소** (`motion_yaw_noise_deg_base: 0.6→0.3` 등) → global_pose lag 발생 확인, 원래값으로 복구

---

## P3-B — False attractor 코드 fix 🔲

### 문제
직선 희박 구간에서 PF가 맵의 유사한 다른 위치에 락됨.  
로그 패턴: `match=0.99 inlier=1.00` → 이후 `match=0.00` 영구 coast.

### 원인
`pf_confident` 판단이 OR 조건:
```cpp
const bool pf_confident = cluster_compact && (
  (dominance >= cfg_.dominance_thresh) ||    // dom=0.01 < 0.10 → 실패
  (has_cluster_stats && cluster_mass >= cfg_.cluster_mass_thresh));  // mass=1.00 → 통과
// 결과: dom이 낮아도 mass만 높으면 update 허용 → false attractor 락
```

### fix (코드 변경 필요)
**파일:** `src/perception/src/laneLocalizerNode.cpp`
```cpp
// OR → AND 변경
const bool pf_confident = cluster_compact && (
  (dominance >= cfg_.dominance_thresh) &&
  (has_cluster_stats && cluster_mass >= cfg_.cluster_mass_thresh));
```

**주의:** AND 조건으로 바꾸면 초기 수렴 구간처럼 dom이 낮은 정상 케이스에서도 update가 막힐 수 있음. 실차 테스트 필요.

---

## P3-C — max_lateral_accel 실차 튜닝 🔲

현재값 `681.0` — 단위 불일치 가능성 있음 (원래 설계는 m/s² 단위였으나 실제 속도 단위계가 다름).  
실차에서 코너 진입 시 실제 감속이 일어나는지 확인 후 조정.

---

## P3-D — 전체 랩 검증 🔲

| 확인 항목 | 목표 |
|-----------|------|
| 코너 이탈 | 없음 |
| 직선 평균 속도 | `base_speed: 30` 유지 |
| 교차로 직진 안정성 | false attractor fix 이후 재검증 |
| 주차 구간 정밀도 | 저속 제어 유지 |

---

## 현재 주요 파라미터 (`src/Params/config.yaml`)

```yaml
base_speed: 30
min_speed: 20
max_lateral_accel: 681.0
curvature_preview_dist: 1.2
speed_cmd_max_down_per_s: 30
```

## 현재 주요 파라미터 (`src/Params/LanePF.yaml`)

```yaml
lane_point_max_abs_lateral_y: 0.25
odom_yaw_prior_sigma_deg: 3.0
odom_yaw_prior_mix: 0.70
reset_on_weight_collapse: false   # true 하면 불안정 (과거 경험)
motion_xy_noise_base: 0.0025      # 줄이면 global_pose lag 발생
motion_yaw_noise_deg_base: 0.6   # 줄이면 global_pose lag 발생
```

---

## 변경하지 않는 부분

- Nearest Index 안정화 (branch hop, heading consistency, strict path order)
- Lane centerline 보정 전체 (현재 disabled 상태로 유지)
- Steering Rate Limit (alpha filter, flip rate)
- 주차 모드 분리 구조 (parking_cmd_split)
- Pose staleness 처리 (aging threshold, stop threshold)
- Goal stop 로직
- Path 기반 PF recovery (`use_path_proximity_filter`, `use_low_confidence_path_recovery`) — 활성화 시 데이터 이상
