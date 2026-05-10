# 옆차선 수렴 문제 분석 및 해결 플랜 (2026-05-10)

## 현상

직선 구간에서 차선 포인트가 약한 구간에 진입하면:
1. PF yaw 추정이 불안정해지며 global_pose yaw가 흔들림
2. 조향 oscillation → 차량이 물리적으로 ~8° 틀어짐
3. 틀어진 상태에서 카메라가 옆차선의 정지선을 인지
4. PF가 옆차선에 매칭 → global_pose가 잘못된 위치로 수렴
5. 차량은 옆차선으로 진입하면서 제어가 그 상태를 '정상'으로 판단

추가 증상: 초기 global_pose 불안정으로 조향이 좌우 끝까지 꺾이는 경우 존재.

---

## 원인 분석

### 문제 체인 (전체)

```
[직선 lane points 부족 (pts < 10)]
        ↓
[PF yaw 추정 노이즈]
        ↓
[control tracking_yaw 흔들림]
        ↓
[조향 oscillation → 차량 물리적으로 ~8° tilt]
        ↓
[카메라 IPM 투영 오류 — 물리적 tilt 기인]
        ↓
[base_link 기준 lane points 위치 자체가 왜곡]     ← 핵심
        ↓
[lane matching으로 PF가 옆차선에 수렴]            ← 주요 경로
        ↓
[stopline이 수렴 고착화]                          ← 보조 경로
        ↓
[global_pose 옆차선 고정 → 제어가 이탈을 모름]
```

### 인과관계 핵심 포인트

- **주요 경로는 lane matching**: stopline이 아니라, IPM 왜곡으로 인한 lane point 위치 오류가
  PF를 옆차선으로 끌어당기는 1차 원인이다.
- **stopline은 고착화 역할**: 이미 옆차선에 수렴한 PF를 stopline이 강화하여 회복을 막는다.
- **기존 stopline 방어층(corridor gate, path-ahead gate)의 한계**:
  lane matching이 선행 오류를 만든 이후에만 작동 → 트리거 자체를 막지 못함.

---

## 현재 적용된 방어층 상태

| 수정 | 상태 | 막는 것 | 막지 못하는 것 |
|------|------|---------|----------------|
| `stopline_likelihood_gain: 3.0` | ✅ 완료 | stopline 영향 약화 | lane matching 오류 |
| path corridor gate | ✅ 완료 | 옆차선 파티클이 stopline 이득 받는 것 | lane matching으로 이미 수렴한 파티클 |
| path-ahead gate | ✅ 완료 | 경로 전방에 없는 정지선 업데이트 | lane matching 오류 |
| recovery counter 개선 | ✅ 완료 | 수렴 후 복구 속도 | 수렴 자체 방지 |
| **complementary yaw filter** | ❌ 미구현 | **물리적 tilt 유발 트리거 차단** | PF 자체 ambiguity |
| **lane confidence gate** | ❌ 미구현 | lane 품질 나쁠 때 stopline 차단 | lane matching 오류 |
| stopline mask 폭 확인/재마킹 | ❌ 미실행 | 근본적 mask 범위 오류 | — |

---

## 구현 전 필수 테스트 (원인 분리)

구현에 앞서 **어떤 경로로 수렴하는지** 먼저 확인한다.

### 테스트 A: stopline 기여 여부 확인

```yaml
# LanePF.yaml 임시 변경
stopline_likelihood_gain: 0.0
```

- 옆차선 수렴이 **사라지면** → stopline이 주 원인 → corridor gate / path-ahead gate 재점검
- 여전히 **발생하면** → lane matching이 주 원인 → Fix 1이 핵심

### 테스트 B: 파티클 분포 관찰

```yaml
# LanePF.yaml 임시 변경
debug: true
```

RViz에서 `/lane_pf_particles` 관찰:
- 파티클이 **갑자기 옆차선으로 점프** → lane matching이 한 번에 당김
- 파티클이 **서서히 drift** → 누적 오차, recovery 속도 문제

---

## Fix 1: Yaw Complementary Filter (Control) — 가장 중요

### 위치

`src/control/src/global_control_node.cpp` + `src/Params/config.yaml`

### 목적

`/odometry/filtered` (IMU + EKF, 단기 안정) 를 추가 구독해서
`tracking_yaw`를 blending → 물리적 tilt 유발 트리거 차단.

```
control_yaw = β × global_pose_yaw + (1 - β) × odom_yaw
```

| β 값 | 특성 |
|------|------|
| 0.0 | odom yaw 100% — 직선 완전 안정, 장기 드리프트 위험 |
| 0.40 | 권장 시작값 — 직선 안정 + PF 장기 보정 유지 |
| 1.0 | PF yaw 100% — 현재 상태와 동일 |

### 효과

| 증상 | Fix 1 적용 후 |
|------|--------------|
| 직선 조향 oscillation | 크게 감소 (odom yaw가 안정적) |
| 물리적 차량 tilt | oscillation 감소로 예방 |
| 초기 극단적 조향 | PF 수렴 전 odom yaw가 지배 → 완화 |

### 주의사항

- odom yaw와 PF yaw의 angle wrap이 다를 수 있음
  → 각도 차이 계산은 반드시 `atan2(sin(Δ), cos(Δ))`로 normalize
- 파라미터: `yaw_complementary_beta: 0.40` (config.yaml에 추가)

### Fix 1의 한계

물리적 tilt 없이도 **weak lane points 자체가 PF constraint 부족**으로 파티클이
인접 차선으로 drift하는 경우는 complementary filter로 해결 안 됨.
→ 이 경우는 PF recovery 메커니즘(이미 개선됨)이 처리해야 함.

---

## Fix 2: Lane Confidence Gate for Stopline — 방어층

### 위치

`src/perception/src/laneLocalizerNode.cpp`, stopline update 호출 직전

### 목적

lane 관측 품질이 나쁠 때 stopline이 PF를 이끌지 못하게 차단.
"lane이 잘 안 보이는 구간에서 stopline이 PF를 혼자 당기는" 경로 차단.

### 구현 (PF.md Step 4)

```cpp
const bool lane_healthy =
  has_pre_update_match &&
  pre_update_match_metrics.weighted_score >= 0.40 &&
  pre_update_match_metrics.inlier_ratio   >= 0.45;

if (lane_healthy && !local_stopline_view.empty() && ...) {
  measurement_filter.update_weights_stopline(...);
}
```

### 효과 및 한계

- `pts < 7` (has_pre_update_match = false) → stopline 완전 차단 ✅
- lane match 저조 (match < 0.40) → stopline 차단 ✅
- lane은 보이지만 물리적 tilt로 lane points 위치가 왜곡된 경우 → match 값에 따라 차단 여부 결정
  (match 값이 여전히 0.40+ 이면 차단 안 됨 → Fix 1이 더 중요한 이유)

---

## Fix 3: Stopline Mask 폭 확인 및 재마킹 — Jetson 수동 작업

### Jetson에서 실행

```bash
cd /workspace/seame_ros
python3 - <<'EOF'
import cv2
img = cv2.imread('src/map/bfmc/stopline_mask.png', cv2.IMREAD_GRAYSCALE)
n, _, stats, _ = cv2.connectedComponentsWithStats(img)
for i in range(1, n):
    w = stats[i, cv2.CC_STAT_WIDTH]
    print(f'stopline {i}: {w}px = {w * 0.00995:.3f}m wide')
EOF
```

- 폭 > 0.40m → 옆차선까지 mask 포함 → 재마킹 필요
- 폭 ≤ 0.40m → 현재 mask 적절

### 재마킹 방법

```bash
python3 src/perception/scripts/mark_stoplines.py \
  --map src/map/bfmc/bfmc_track.pgm
```

마킹 기준: ego lane 폭(약 35px = 0.35m)에만 맞게 좁게 그리기.

---

## 구현 순서 요약

| 순서 | 작업 | 위치 | 효과 | 선행 조건 |
|------|------|------|------|-----------|
| 0 | **테스트 A/B** | Jetson 실차 | 원인 분리 | — |
| 1 | **Fix 1: complementary filter** | `global_control_node.cpp` | 트리거(물리적 tilt) 차단 | 테스트 A 결과와 무관하게 권장 |
| 2 | **Fix 3: mask 폭 확인** | Jetson 스크립트 | stopline 근본 범위 수정 | — |
| 3 | **Fix 2: lane confidence gate** | `laneLocalizerNode.cpp` | 방어층 추가 | Fix 1 적용 후 |

**최소 권장**: Fix 1 단독 적용 후 실차 테스트.
**완전한 방어**: Fix 1 + Fix 2 + Fix 3.

---

## 로그로 확인하는 방법

```yaml
# 실차 테스트 시 임시 활성화
debug: true
```

### 정상 주행 로그 패턴

```
[PF] pts=40 match=0.85 inlier=0.90 mconf=0.75 allow_xy=1 allow_yaw=1 jhold=0
```

### 옆차선 수렴 징조

```
[PF] pts=5 match=0.30 inlier=0.40 mconf=0.25 weak=1 jhold=0  ← lane 품질 급락
[PF] pts=12 match=0.72 inlier=0.80 mconf=0.68 allow_xy=1     ← 갑자기 회복? → 옆차선에 수렴한 것
```

`match`가 한 번 낮아졌다가 다시 높아지면 → 옆차선 lane에 새로 수렴했을 가능성.
`[path_recovery]` 로그가 찍히면 → recovery counter 발동 확인.

---

## 관련 파일 목록

| 파일 | 역할 |
|------|------|
| `src/control/src/global_control_node.cpp` | Fix 1 구현 위치 |
| `src/Params/config.yaml` | `yaw_complementary_beta` 추가 위치 |
| `src/perception/src/laneLocalizerNode.cpp` | Fix 2 구현 위치 |
| `src/Params/LanePF.yaml` | stopline 파라미터 |
| `src/map/bfmc/stopline_mask.png` | Fix 3 대상 |
| `src/perception/scripts/mark_stoplines.py` | Fix 3 도구 |
| `PF.md` | stopline 방어층 상세 플랜 |
| `YAW.md` | complementary filter 상세 플랜 |
