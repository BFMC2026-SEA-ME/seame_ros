# Stopline PF 오염 문제 해결 플랜 (2026-05-09)

## 배경

정지선을 차선에서 분리해 각각 별도 맵에 매칭하도록 구조를 바꿨으나,
정지선이 도로 전체 폭에 걸친 landmark이기 때문에 옆차선 파티클도 high
score를 받아 PF가 옆차선으로 수렴하는 문제가 남아 있다.

증상: 코너 탈출 후 yaw가 살짝 틀어진 상태에서 글로벌 포즈가 옆차선으로
수렴 → 조향 보정 없이 직진 → 이탈.

**원인 분석 (2026-05-10):**
yaw 오차 ~8°가 있을 때 옆차선 정지선(실제 y=0.35m)이 base_link 기준
y_bl ≈ 0.07m으로 투영되어 `stopline_point_max_abs_lateral_y: 0.28m` 필터를
통과한다. 이 포인트를 옆차선 파티클이 투영하면 stopline_mask.png에 맞아
score가 높아지고, PF가 옆차선으로 수렴.

---

## Step 0: 사전 확인 (구현 전 필수)

stopline_mask.png 폭이 실제로 옆차선까지 커버하는지 확인한다.

```bash
cd /workspace/seame_ros
python3 - <<'EOF'
import cv2, numpy as np
img = cv2.imread('src/map/bfmc/stopline_mask.png', cv2.IMREAD_GRAYSCALE)
n, labels, stats, _ = cv2.connectedComponentsWithStats(img)
for i in range(1, n):
    w = stats[i, cv2.CC_STAT_WIDTH]
    h = stats[i, cv2.CC_STAT_HEIGHT]
    print(f'stopline {i}: {w}px wide x {h}px tall'
          f'  ({w*0.00995:.3f}m x {h*0.00995:.3f}m)')
EOF
```

- 폭 > 0.40m → 옆차선 포함 → Step 1 (마스크 재마킹) 필요
- 폭 ≤ 0.40m → Step 1 생략, Step 2부터 진행

---

## Step 1: stopline_mask.png 재마킹 [조건부]

Step 0에서 마스크 폭이 0.40m 초과인 경우에만 수행.

```bash
python3 src/perception/scripts/mark_stoplines.py \
  --map src/map/bfmc/bfmc_track.pgm
```

마킹 기준:
- 정지선 사각형을 ego lane 폭(약 0.35m)에만 맞게 좁게 그린다.
- 차선 폭 기준: 약 35px (= 0.35m / 0.00995m·px⁻¹)
- 교차로에서 양방향·옆차선이 겹치는 곳은 보수적으로 줄인다.
- 저장 후 `colcon build --packages-select perception` 으로 share/maps/ 재설치.

---

## Step 2: stopline_likelihood_gain 낮추기 ✅ 적용완료

**파일:** `src/Params/LanePF.yaml`

```yaml
# 변경 전
stopline_likelihood_gain: 9.0

# 변경 후 (2026-05-10 적용)
stopline_likelihood_gain: 3.0
```

근거: 정지선은 lane과 동급의 신뢰도 cue가 아니다.
"lane이 이미 맞을 때 종방향을 살짝 잠그는 보조 cue" 수준이면 충분하다.

실차 결과에 따라 조정 범위: 2.0 ~ 4.0

---

## Step 3: path corridor gate 추가 ✅ 적용완료 (2026-05-10)

**파일:** `src/perception/src/laneLocalizerNode.cpp`

### 목적

`update_weights_stopline()` worker 람다 내에서, 각 파티클이 global path corridor
안에 있는지 확인한다. path 밖 파티클은 stopline score 이득을 받지 못한다.
→ 옆차선 파티클이 stopline으로 살아남는 경로를 차단한다.

### 동작 원리

- **올바른 차선 파티클** (path와 거리 < 0.22m): corridor 내 → stopline score 받음
  → 옆차선에 있는 정지선도 올바르게 map 위치에 투영해 score ✓
- **옆차선 파티클** (path와 거리 ≈ 0.35m > 0.22m): corridor 밖 → score 차단 ✓

즉 "옆차선 정지선을 보고 내가 올바른 차선임을 확인하는" 자연스러운 기하학적
차별화 메커니즘은 보존하면서, 잘못된 차선 파티클의 score 폭등만 차단한다.

### 변경 내용 요약

**`LanePFConfig` struct에 필드 추가:**
```cpp
double stopline_path_corridor_m = 0.22;    // path로부터 허용 횡방향 거리 [m]
double stopline_path_yaw_deg    = 30.0;    // path yaw와 허용 편차 [deg]
```

**`update_weights_stopline()` 시그니처 변경:**
```cpp
void update_weights_stopline(
  const LanePointView &stopline,
  const LanePFMapModel &stopline_map,
  double stopline_gain,
  const std::vector<LanePFPoseEstimate> &path_points,  // 추가
  double corridor_m,                                    // 추가
  double corridor_yaw_deg)                              // 추가
```

worker 람다 내 파티클별 최근접 path point까지 거리 + yaw 편차 계산.
초과 시 `continue` (stopline score 미적용, weight 그대로 유지).

**호출부 조건 추가:**
```cpp
if (!local_stopline_view.empty() && local_stopline_map_model.has_map()
    && !local_path_points.empty()) {   // path 없으면 corridor gate 불가 → skip
  measurement_filter.update_weights_stopline(
    local_stopline_view, local_stopline_map_model, cfg_.stopline_likelihood_gain,
    local_path_points, cfg_.stopline_path_corridor_m, cfg_.stopline_path_yaw_deg);
}
```

**`src/Params/LanePF.yaml` 추가:**
```yaml
stopline_likelihood_gain: 3.0          # 9.0 → 3.0
stopline_path_corridor_m: 0.22         # 차선 폭 0.35m의 절반보다 좁게
stopline_path_yaw_deg: 30.0
```

---

## Step 4: lane confidence gate 추가 [Step 3 후 불충분하면]

코너에서 lane 관측 자체가 불안정할 때 stopline이 PF를 끌고 가지 않도록,
pre-update lane match quality를 게이트로 쓴다.

**구현 위치:** `lane_callback` 내부, stopline 호출 직전

```cpp
// lane match quality gate for stopline
// pre-update match가 충분히 좋을 때만 stopline update 허용
const bool lane_healthy =
  (pre_update_match_result.weighted_score >= 0.45) &&
  (pre_update_match_result.inlier_ratio   >= 0.50);

if (lane_healthy && !local_stopline_view.empty() && ...) {
  measurement_filter.update_weights_stopline(...);
}
```

`pre_update_match_result`는 `compute_pre_update_match()`가 이미 계산하는
값이므로 추가 연산 없이 재사용 가능하다.

---

## 실행 순서 요약

| 순서 | 작업 | 난이도 | 효과 | 상태 |
|------|------|--------|------|------|
| 0 | mask 폭 확인 | 스크립트 실행 | 방향 결정 | 미실행 |
| 1 | mask 재마킹 | mark_stoplines.py | 근본 해결 | 조건부 대기 |
| 2 | gain 3.0 | YAML 1줄 | 즉시 완화 | ✅ 완료 |
| 3 | path corridor gate | C++ ~60줄 | 핵심 fix | ✅ 완료 |
| 4 | lane confidence gate | C++ ~10줄 | 추가 안전망 | 미구현 |

**최소 권장:** Step 2 + Step 3 (현재 상태)
**가장 효과 큰 조합:** Step 1 + Step 2 + Step 3

---

## 실차 테스트 확인 포인트

### 사전 설정
```yaml
# LanePF.yaml — 테스트 시에만
debug: true
```

### 핵심 로그 패턴

```
# 정상 (corridor gate 동작)
[PF] pts=40 match=0.85 inlier=0.90 mconf=0.75 allow_xy=1 allow_yaw=1 jhold=0

# 경고 — stopline gain이 여전히 강함
[PF] BLOCKED match=0.35 inlier=0.40 mconf=0.30 weak=1 jhold=0
→ stopline_likelihood_gain: 2.0 으로 낮추기
```

### 구간별 확인 사항

| 구간 | 확인 항목 |
|------|-----------|
| 코너 탈출 직후 | `/lane_pf_particles` 파티클 분포가 0.35m 이내로 집중되는지 |
| 정지선 진입 | `match/mconf` 값이 급락하지 않는지 (stopline이 PF 안정화에 기여해야 함) |
| 정지선 통과 후 | `weak=1` 빈도가 이전보다 줄었는지 |
| 이탈 재현 구간 | 반복 주행 시 옆차선 수렴 재현율 감소 확인 |

### 튜닝 기준

| 현상 | 조치 |
|------|------|
| 옆차선 수렴 여전히 발생 | `stopline_path_corridor_m: 0.18` 으로 좁히기 |
| 정지선 통과 후 종방향 localization 약해짐 | `stopline_path_corridor_m: 0.26` 으로 넓히기 |
| 코너에서 stopline 기여가 아예 없음 | `stopline_path_yaw_deg: 40.0` 으로 넓히기 |
| gain 낮춰도 여전히 수렴 | Step 4 (lane confidence gate) 구현 |

---

## 주의 사항

- `use_path_proximity_filter: false` 유지 — lane 매칭에는 여전히 금지
- path corridor gate는 stopline에만 적용, lane weight update에는 건드리지 않음
- `stopline_path_corridor_m: 0.22` — BFMC 차선 폭(~0.35m)의 절반보다 약간 좁게.
  코너에서 path 추정 자체가 약간 틀어질 수 있으므로 너무 좁히면 올바른 차선 파티클도 막힘
- path가 아직 수신되지 않은 경우 stopline update 전체 skip (안전 측)
