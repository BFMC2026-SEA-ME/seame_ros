# GPS Integration Plan — LanePF Localizer

## GPS 사양 (가정)

| 항목 | 값 |
|------|----|
| 최대 오차 반경 | 20cm (1-sigma 기준) |
| 최대 지연 시간 | 0.5초 |
| 데이터 주파수 | 0.2 ~ 5 Hz (가변) |
| 메시지 타입 | `geometry_msgs/PoseWithCovarianceStamped` |
| 토픽 | `/gps` |
| 좌표계 | `map` frame (PF map과 동일 기준) |

---

## 기존 코드 현황

### 이미 구현된 것

`src/laneLocalizerNode.cpp` 에 GPS 통합이 이미 상당 부분 구현되어 있음:

| 기능 | 구현 위치 | 동작 |
|------|-----------|------|
| GPS 구독 | `gps_callback()` | `use_gps=true` 시 `/gps` 구독 |
| 지연 GPS 처리 | `lookup_pf_snapshot()` | GPS stamp 기준 PF 스냅샷에서 replay |
| Relocalization | `finalize_gps_reset()` | lane 불안정 + 큰 residual 시 PF 강제 리셋 |
| Drift guard | `gps_drift_guard_*` | 작은 drift를 soft correction으로 처리 |
| Lane hop | `gps_lane_hop_*` | 횡방향 오차만 큰 경우 (차선 변경 감지) |
| Recovery hold prior | `apply_recent_gps_hold_prior()` | 리셋 직후 일정 시간 GPS prior 유지 |
| Raw GPS 시각화 | `/global_pose_gps_raw` | debug 토픽 |

### 현재 파라미터 vs 목표 GPS 사양 비교

| 파라미터 | 현재값 | 문제점 |
|----------|--------|--------|
| `gps_position_sigma_m` | 0.25 | GPS 오차 20cm 기준이면 0.20으로 맞춰야 함 |
| `gps_replay_lag_s` | 0.75 | 최대 지연 0.5s → 여유 있게 0.55로 설정 가능 |
| `gps_future_tolerance_s` | 0.10 | GPS가 odom보다 최대 100ms 앞에 있어도 허용 (적절) |
| `gps_relocalize_dist_m` | 0.80 | 80cm 이상 벗어날 때 relocalize (20cm GPS면 너무 관대) |
| `gps_drift_guard_dist_m` | 0.60 | 60cm drift 감지 (마찬가지로 완화됨) |
| `gps_relocalize_required_updates` | 2 | 0.2Hz에서 2회 확인 = 10초 필요 (너무 느릴 수 있음) |

---

## 작업 항목

### Step 1 — GPS 소스 노드 확인 (전제 조건)

**확인 사항:**
- `/gps` 토픽을 `map` frame 기준으로 publish하는 노드가 있는지 확인
- GPS 드라이버 → `robot_localization navsat_transform` → map 좌표 변환 파이프라인 필요
- frame_id가 `"map"`이 아니면 `gps_callback()` 에서 즉시 reject됨 (`return;`)

```cpp
// laneLocalizerNode.cpp:2439
if (!gps_msg->header.frame_id.empty() &&
    gps_msg->header.frame_id != cfg_.tf_parent_frame)  // tf_parent_frame = "map"
{
  return;
}
```

**필요한 것:**
```
GPS 드라이버 → /fix (sensor_msgs/NavSatFix)
                      ↓
             navsat_transform_node  (robot_localization)
                      ↓
             /odometry/gps (nav_msgs/Odometry)  →  변환
                      ↓
             /gps (geometry_msgs/PoseWithCovarianceStamped, frame=map)
```

또는 GPS가 이미 map 기준 XY를 직접 출력한다면 타입 변환 노드만 추가.

---

### Step 2 — launch 파일 수정

**파일:** `global_follow.launch.py`

`use_gps:=true` 시 lane_pf_localizer에 파라미터가 제대로 전달되는지 확인.

현재 구조상 `cfg_.use_gps`는 ROS 파라미터로 선언되어 있으므로 launch 인자 → node 파라미터 연결이 필요:

```python
# global_follow.launch.py 에 추가 확인 필요
lane_pf_localizer_node = Node(
    ...
    parameters=[
        lanepf_yaml,
        {
            'use_gps': LaunchConfiguration('use_gps'),
            'gps_topic': '/gps',
        }
    ],
)
```

**확인 포인트:**
- `use_gps` launch 인자가 localizer node 파라미터로 전달되는지
- GPS 소스 노드가 launch에 포함되는지

---

### Step 3 — LanePF.yaml 파라미터 조정

**파일:** `src/Params/LanePF.yaml`

GPS 사양에 맞게 수정할 값들:

```yaml
# === GPS 기본 설정 ===
use_gps: false  # launch 인자로 override됨

# GPS 오차 모델: 최대 오차 20cm → sigma = 0.20
gps_position_sigma_m: 0.20      # 기존 0.25

# 지연 시간: 최대 0.5s → 여유 포함 0.55s
gps_replay_lag_s: 0.55          # 기존 0.75

# GPS가 odom보다 앞서 도착 허용 (타임스탬프 지터)
gps_future_tolerance_s: 0.10    # 유지

# === Relocalization (PF 강제 리셋) ===
# GPS 20cm 오차 기준: 40cm 이상 벗어나면 reloc 후보
gps_relocalize_dist_m: 0.40     # 기존 0.80 (너무 관대)
# 연속 2회 확인 (0.2Hz → 10초, 1Hz → 2초)
gps_relocalize_required_updates: 2  # 유지
gps_relocalize_cooldown_s: 3.0  # 기존 1.0 (너무 짧음, 저주파 GPS 대응)

# === Drift Guard (소프트 보정) ===
# 20cm GPS로 30cm drift 감지 가능
gps_drift_guard_dist_m: 0.30    # 기존 0.60
gps_drift_guard_required_updates: 3  # 기존 2 (저주파 시 성급한 보정 방지)
gps_drift_guard_cooldown_s: 2.0  # 기존 0.25

# === GPS Prior (weight 보정) ===
# GPS 20cm 오차 → sigma 0.20m의 Gaussian prior
gps_position_mix: 0.50          # 기존 0.45 (약간 강화)

# === Recovery Hold (리셋 후 유지) ===
# 리셋 직후 일정 시간 GPS prior 계속 적용
gps_recovery_hold_s: 1.50       # 기존 1.00
gps_recovery_prior_sigma_m: 0.20  # GPS 오차와 동일
gps_recovery_prior_mix: 0.90    # 기존 0.90 유지

# === Lane Hop (횡방향 보정) ===
gps_lane_hop_lateral_dist_m: 0.20  # 기존 0.22 (20cm GPS 대응)
gps_lane_hop_longitudinal_gate_m: 0.45  # 기존 유지
gps_lane_hop_required_updates: 2    # 기존 유지
gps_lane_hop_cooldown_s: 2.0    # 기존 0.20 (저주파 GPS 대응)
```

---

### Step 4 — odom 버퍼 크기 확인

**파일:** `src/laneLocalizerNode.cpp`

GPS 지연 0.5s를 replay하려면 odom 스냅샷이 0.5s치 버퍼에 있어야 함.

확인할 것:
```cpp
// odom 버퍼에 0.5초치 데이터가 충분히 쌓이는지 확인
// lookup_pf_snapshot() / lookup_odom_pose() 함수의 버퍼 크기 검토
```

버퍼가 부족하면 `Skipping late GPS update: no PF snapshot` 경고 발생.  
버퍼 크기가 파라미터화되어 있지 않다면 코드 수정 필요.

---

### Step 5 — 저주파 GPS (0.2Hz) 전용 처리 검토

0.2Hz(5초 간격)에서는 GPS 1회 측정으로 5초치 odom 누적 오차를 보정해야 함.

**문제:** `gps_relocalize_required_updates: 2` = 연속 2회 필요  
→ 0.2Hz에서 relocalization 확인에 최소 10초 소요

**개선 방안:**
- 저주파 GPS 상황에서 required_updates를 낮추거나
- GPS 수신 간격을 측정해 동적으로 required_updates 조정 (코드 수정 필요)
- 또는 required_updates: 1 로 단순화하고 cooldown으로 연속 발동 방지

---

### Step 6 — 고주파 GPS (5Hz) 전용 처리 검토

5Hz에서는 GPS가 사실상 lane data와 동등한 주파수로 들어옴.

**문제:** 현재 GPS prior가 lane update 중에만 적용됨 (`apply_recent_gps_hold_prior` → lane callback 안에서 호출)

5Hz GPS가 lane update와 별개로 독립적으로 PF를 보정하도록 구성되어 있는지 확인 필요.  
`gps_callback()`이 lane과 독립적으로 `measurement_filter`에 weight를 적용하는지 코드 재확인.

---

## 변경 파일 목록

| 파일 | 변경 내용 |
|------|-----------|
| `src/Params/LanePF.yaml` | GPS 파라미터 조정 (Step 3) |
| `global_follow.launch.py` | GPS 소스 노드 추가, use_gps 전달 확인 (Step 2) |
| `src/perception/src/laneLocalizerNode.cpp` | odom 버퍼 크기 확인 (Step 4), 저주파 처리 (Step 5) |

---

## 테스트 계획

### Phase 1 — 정적 검증

1. GPS 토픽 발행 확인: `ros2 topic echo /gps`
2. frame_id가 `"map"`인지 확인
3. localizer 시작 후 `use_gps=true` 파라미터 적용 여부 확인 (로그에서 `use_gps=1` 출력)

### Phase 2 — 시뮬레이션 (rosbag)

1. rosbag에서 GPS 토픽 발행 + lane 데이터 재생
2. 주요 시나리오:
   - **lane 정상 + GPS 정상**: GPS가 불필요한 relocalize 유발하지 않는지
   - **lane 희박 + GPS 정상**: GPS prior로 pose 안정화 확인
   - **GPS 지연 0.5s**: `gps_replay_lag_s` 내에서 처리되는지
   - **GPS 0.2Hz**: relocalization 타이밍 확인
   - **GPS 5Hz**: lane update와 충돌 없는지

### Phase 3 — 실차 검증

체크리스트:
- [ ] `[gps]` 로그에서 relocalize / drift_guard 트리거 타이밍 확인
- [ ] GPS prior 적용 후 global_pose 튀는 현상 없는지
- [ ] 교차로/직선 희박 구간에서 GPS + odom_yaw_prior 조합 안정성
- [ ] high-freq GPS (5Hz) 구간에서 pose 진동 없는지
- [ ] low-freq GPS (0.2Hz) 구간에서 5초 간격 보정 자연스러운지

---

## 주의사항

1. **GPS prior는 position만 보정, heading은 보정하지 않음**  
   heading은 오dom_yaw_prior와 lane update에 의존 → GPS 수신 중에도 `odom_yaw_prior` 유지 필요

2. **path 기반 recovery는 비활성 상태 유지**  
   `use_path_proximity_filter: false`, `use_low_confidence_path_recovery: false`  
   → GPS가 path recovery 역할을 대신하게 됨

3. **false attractor 문제는 GPS 도입 후에도 유효**  
   GPS가 position prior를 주더라도, `pf_confident` OR 조건이 fix되지 않으면 false lock 가능  
   → `ROBUSTNESS_TODO.md` 항목 1 (false attractor 코드 fix) 먼저 완료 권장

4. **GPS 오차와 map 오차의 합성**  
   GPS 20cm 오차 + map 제작 오차가 있으면 실질적 residual이 커짐  
   → `gps_relocalize_dist_m` 값을 실차에서 재조정 필요할 수 있음
