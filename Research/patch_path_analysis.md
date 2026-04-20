# patch_path 미작동 원인 분석 및 방향성 검토

작성일: 2026-04-20

---

## 1. 현재 데이터 흐름 정리

```
global_planning.cpp (2Hz)
  ├─ /global_path        (TRANSIENT_LOCAL, full path) ──► obstacle_path_patcher.py
  ├─ /control_path       (TRANSIENT_LOCAL, full path) ──► global_control_node
  └─ subscribes /planning/patch_path ◄──────────────────── obstacle_path_patcher.py

obstacle_path_patcher.py (20Hz timer)
  ├─ subscribes /global_path    (base path)
  ├─ subscribes /global_pose    (ego 위치)
  ├─ subscribes /planning/locked_obstacle_state
  └─ publishes /planning/patch_path (TRANSIENT_LOCAL, full modified path)
```

`global_planning.cpp` 타이머 루프 (`PUBLISH_RATE_HZ = 2.0`):
```cpp
// 2812: selected_path_ stamp refresh → /global_path 발행
// 2821: patch_age = now - latest_patch_path_received_stamp_
// 2825: patch_fresh = (patch_age <= patch_path_timeout_s_)  // 0.8s
// 2827: if (patch_fresh) control_path_msg = latest_patch_path_
// 2844: /control_path 발행
```

---

## 2. 확인된 문제 원인

### 2-1. 핵심: `/global_path` 경로 트리밍 → uid 변경 → patch 강제 해제

`global_planning.cpp`은 차량이 경로를 진행하면서 `set_active_path_global_trimmed_from_pose()`를 호출해 **지나간 waypoint를 앞에서 제거**한다. 이 trim이 2Hz마다 발생하면:

```
selected_path_ 포인트 좌표 변경
  → /global_path 재발행
  → obstacle_path_patcher._base_path_cb() 호출
  → path_uid_from_points() 재계산 → _base_path_uid 변경
  → _update_active_patch_state()에서 base_path_changed = True
  → _resolve_clear_candidate("base_path_changed") 호출
  → patch 해제 후보 등록
```

**`patch_min_hold_sec = 8.0s`** 가 8초 이내 해제를 막아주긴 하지만, 8초 이후에는 2Hz로 들어오는 trim마다 patch가 해제될 수 있다.

### 2-2. `_inactive_state_published` 단방향 플래그

patch가 비활성화되면 empty path를 **딱 한 번**만 발행하고 멈춘다. global_planning은 이 시점에 `patch_path_empty_ = true`를 기록하고 이후 patch를 사용하지 않는다.

문제는 **patch가 재활성화됐을 때**: patcher가 20Hz로 patch를 발행하기 시작해도, global_planning이 2Hz로 도는 타이머에서 이를 인식하기까지 최대 **500ms 지연**이 발생한다.

### 2-3. `patch_path_timeout_s_ = 0.8s` vs. 2Hz 발행 주기

global_planning 타이머 주기는 **500ms**. 만약 Jetson 부하로 타이머 지터가 발생하거나 처리가 밀리면:

```
patcher 마지막 발행 시각: t=0ms
global_planning 체크 시각: t=850ms (지터로 지연)
patch_age = 850ms > 800ms → patch_fresh = false → 기본 경로 사용
```

Jetson Orin Nano에서 ROS 2 타이머는 CPU 부하에 따라 수백ms 지연이 발생할 수 있으므로 0.8s timeout은 2Hz 발행 주기(500ms)에 대해 여유가 **충분하지 않다**.

### 2-4. `/control_path`로 전체 경로 전달의 비효율

`control_path_msg = latest_patch_path_.value()` — patch path는 전체 global path(수천 개 waypoint)를 담고 있다. 2Hz로 이 크기의 메시지를 주고받으면:

- `/control_path` subscriber인 `global_control_node`도 2Hz 기준으로만 경로 갱신
- 제어 루프가 최신 경로를 기반으로 동작하려면 더 높은 Hz 필요
- 메시지 크기가 크면 DDS 직렬화/역직렬화 지연도 발생

---

## 3. 유저 방향성 평가

### 제안 A: `global_planning.cpp` 2Hz 문제 해결

**맞는 방향이다.** 2Hz publish가 다음 두 가지를 동시에 일으킨다:
1. `/global_path` trim → uid 변경 → patch 반복 해제
2. `/control_path` 갱신이 너무 느려 제어 루프 지연

### 제안 B: `/control_path`에 near index window만 전달, Hz 올리기

**핵심 개선이며 올바른 방향이다.** 다만 아래 사항을 함께 고려해야 한다.

---

## 4. 구체적 구현 방향

### 4-1. `/global_path` 분리: 전체 경로는 한 번만 발행

```
/global_path  → TRANSIENT_LOCAL, 경로 내용이 실제로 바뀔 때만 발행
             → patcher는 이 경로를 base로 사용 (trim 없음)
             → stamp만 갱신하는 2Hz republish 불필요
```

현재 `global_planning.cpp`이 2Hz마다 trim + republish하는 구조를 분리해야 한다:
- **경로 자체**는 바뀔 때 (replanning, parking mode 전환 등)만 발행
- **stamp 갱신**은 별도로 처리하거나 제거

### 4-2. `/control_path`는 near-window만, Hz 올리기

```cpp
// 예시: ego 위치 기준 앞 N미터 구간만 슬라이싱
const size_t window_forward = 100;  // waypoint 개수 or 거리 기준
size_t ego_idx = nearest_path_index(ego_pose, selected_path_);
size_t start_idx = ego_idx;
size_t end_idx = std::min(ego_idx + window_forward, selected_path_.poses.size() - 1);

nav_msgs::msg::Path window_path;
window_path.poses = {selected_path_.poses.begin() + start_idx,
                     selected_path_.poses.begin() + end_idx + 1};
```

이렇게 하면:
- **메시지 크기** 대폭 감소 (전체 경로 → 앞 수~수십m)
- **Hz 올리기 가능** (20Hz+) — Jetson 연산 부하 감소
- patch_path_timeout도 여유 있게 설정 가능 (예: 0.3s로 줄여도 안전)
- global_control_node의 경로 추적 응답성 향상

### 4-3. patcher의 base path uid 안정화

`/global_path`가 trim 없이 발행되면:
- uid가 불필요하게 바뀌지 않음
- `base_path_changed`로 인한 patch 해제 없음
- `patch_min_hold_sec` 의존도 감소

### 4-4. `patch_path_timeout_s_` 조정

| 현재 | 권장 |
|------|------|
| 0.8s | 0.2~0.3s (patcher 20Hz → 50ms 주기이므로 충분) |

patcher가 20Hz로 발행 중일 때 timeout을 0.8s로 두면 오히려 "stale한 patch를 너무 오래 유지"할 위험이 있다.

---

## 5. 변경 필요 포인트 요약

| 파일 | 변경 내용 |
|------|-----------|
| `global_planning.cpp` | `/global_path` republish 로직 분리 — 경로 내용 변경 시에만 발행 |
| `global_planning.cpp` | `/control_path`를 near-window 슬라이싱으로 변경, Hz 상향 (10~20Hz) |
| `global_planning.cpp` | `PUBLISH_RATE_HZ` → 경로 발행용과 control 발행용 분리 |
| `global_follow.launch.py` | `planning_patch_path_timeout_s` 0.8 → 0.25 |
| `obstacle_path_patcher.py` | `patch_clear_confirm_sec` 유지 (현재 0.8s가 적절) |

---

## 6. 검증 방법 (실차 기준)

1. **uid 안정성 확인**: `ros2 topic echo /global_path --field header.stamp` — 경로 내용이 안 바뀌면 발행 빈도가 낮아야 함
2. **patch 활성 지속 확인**: patcher 로그에서 `Patch activated` 이후 `Patch cleared: reason=base_path_changed`가 8초 이전에 뜨지 않아야 함
3. **control_path Hz 확인**: `ros2 topic hz /control_path` — 목표 10~20Hz
4. **장애물 회피 실차 테스트**: locked_obstacle 수신 후 2~3초 이내에 차량이 실제로 측방 이동하는지 확인

---

## 7. 결론

유저의 방향성은 **정확하다**. 정리하면:

- **2Hz `/global_path` trim-republish**가 patcher의 uid 불일치를 유발하고, 장기적으로 patch를 무효화한다.
- `/control_path`에 전체 경로를 2Hz로 전달하는 구조는 **Jetson 환경에서 지연과 patch timeout 위반을 일으킬 수 있다**.
- 해결 방향은 `/global_path`는 내용 변경 시에만 발행, `/control_path`는 near-window만 고주파로 발행하는 것이며, 이는 연산 부하·지연·안정성 모두를 개선한다.
