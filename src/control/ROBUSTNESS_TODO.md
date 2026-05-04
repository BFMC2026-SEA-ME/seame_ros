# 강건성 개선 TODO (2026-04-28)

전체 랩 검증 완료 이후 남은 이슈 및 개선 항목 정리.

---

## 우선순위 요약

| 순서 | 항목 | 난이도 | 임팩트 |
|------|------|--------|--------|
| 1 | False attractor 코드 fix | 낮음 (한 줄) | 높음 |
| 2 | `max_lateral_accel` 단위 검증 | 낮음 | 중간 |
| 3 | Lane timestamp 동기화 | 중간 | 중간 |
| 4 | `final_weak_block` 임계값 완화 | 낮음 | 중간 |

---

## 1. False attractor 코드 fix 🔲

### 증상
직선/희박 구간 coast 중 PF가 맵의 유사한 다른 위치에 락됨.  
로그 패턴: `match=0.99 inlier=1.00 dom=0.01` → 이후 `match=0.00` 영구 coast.

### 원인
**파일:** `src/perception/src/laneLocalizerNode.cpp`

`pf_confident` 판단이 OR 조건이라서 `dom=0.01`처럼 파티클이 불안정해도  
`mass=1.00`이면 update가 허용됨:

```cpp
// 현재 (OR 조건 — false attractor 취약)
const bool pf_confident = cluster_compact && (
  (dominance >= cfg_.dominance_thresh) ||
  (has_cluster_stats && cluster_mass >= cfg_.cluster_mass_thresh));
```

### fix

```cpp
// 수정 (AND 조건 — dom이 낮으면 mass가 높아도 차단)
const bool pf_confident = cluster_compact && (
  (dominance >= cfg_.dominance_thresh) &&
  (has_cluster_stats && cluster_mass >= cfg_.cluster_mass_thresh));
```

### 주의사항
- AND 조건으로 바꾸면 초기 수렴 구간처럼 dom이 낮은 정상 케이스에서도 update가 막힐 수 있음
- 적용 후 실차에서 초기 lock 속도 확인 필요
- `dominance_thresh: 0.10` 값도 함께 검토

---

## 2. `max_lateral_accel` 단위 검증 🔲

### 증상
현재값 `681.0` — 설계 단위는 m/s²이지만 실제 속도 단위계(`base_speed: 30` 등 펌웨어 내부 단위)와 맞지 않을 가능성 있음.

### 확인 방법
주행 로그에서 코너 구간 `speed_dbg` 확인:
```
speed_dbg req=XX kappa=YY v_reg=ZZ reason=curvature_cap
```
- `v_reg`가 `base_speed(30)`보다 의미 있게 낮은 값으로 나오는지 확인
- `reason=curvature_cap`이 실제 코너에서 트리거되는지 확인
- `reason=curvature`만 나오고 감속이 없다면 값이 너무 큰 것

### 파라미터 위치
`src/Params/config.yaml`:
```yaml
max_lateral_accel: 681.0
curvature_preview_dist: 1.2
```

---

## 3. Lane timestamp 동기화 문제 🔲

### 증상
오늘 로그에서 반복적으로 발생:
```
Lane stamp is 8.6 ms ahead of latest odom; clamping to odom time
Skipping late lane update: no PF snapshot for lane_stamp=1777390714.895 (pf_stamp=1777390714.905)
```

### 원인
lane detection 노드와 odom 노드의 타임스탬프가 맞지 않아서:
- lane이 odom보다 앞선 타임스탬프 → odom 시간으로 clamp (정확도 손실)
- lane update가 PF snapshot보다 늦게 도착 → 해당 프레임 스킵

PF 보정 기회가 반복적으로 손실됨.

### 개선 방향
- lane detection 노드의 타임스탬프 소스 확인 (카메라 캡처 시각 vs 처리 완료 시각)
- odom 버퍼 크기 확인 (`lookup_odom_pose` 실패율)
- 필요 시 lane detection에서 타임스탬프를 처리 완료 시각이 아닌 캡처 시각으로 고정

---

## 4. `final_weak_block` 임계값 완화 🔲

### 증상
오늘 로그에서 coast 비율이 높음. 정상 주행 구간에서도 `weak=1`이 자주 발생.

### 현재 임계값 (`src/Params/LanePF.yaml`)
```yaml
match_confidence_min_for_tf_update: 0.65  # final_weak_block 기준 1
# 코드 내 하드코딩:
# pose_match_metrics.weighted_score < 0.60
# pose_match_metrics.inlier_ratio < 0.70
```

`final_weak_block` 조건 (셋 중 하나라도 해당 시 coast 강제):
```
match_confidence < 0.65
weighted_score < 0.60
inlier_ratio < 0.70
```

### 개선 방향
- `match_confidence_min_for_tf_update: 0.65 → 0.55` 완화 검토
- `weighted_score`, `inlier_ratio` 임계값은 코드에 하드코딩되어 있어 코드 수정 필요
- 완화 시 false attractor 위험 증가 → 항목 1(false attractor fix) 먼저 완료 후 진행 권장
