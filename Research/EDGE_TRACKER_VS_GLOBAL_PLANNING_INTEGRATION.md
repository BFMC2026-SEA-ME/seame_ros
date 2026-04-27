# edge_tracker.py 분리 vs global_planning.cpp 통합 — 의견 정리

> 대상 1: [src/planning_2/scripts/edge_tracker.py](../src/planning_2/scripts/edge_tracker.py) (309줄, Python)
> 대상 2: [src/planning/src/global_planning.cpp](../src/planning/src/global_planning.cpp) (3528줄, C++)
> 작성일: 2026-04-27
> 질문: edge_tracker를 더 분리해야 하나, 아니면 global_planning에 합치는 게 맞나?

---

## 1. 결론 한 줄

**합치지 말고, 지금처럼 분리된 상태를 유지하되 "역할 경계"를 더 분명히 하는 쪽을 권장.** global_planning.cpp는 이미 3528줄이고 이전에 작성한 [GLOBAL_PLANNING_MODULARIZATION_PLAN.md](GLOBAL_PLANNING_MODULARIZATION_PLAN.md)에서 **쪼개야 하는 대상**으로 보고 있는 파일이다. 거기에 실시간 pose tracker를 더 넣는 것은 흐름과 정반대다.

다만 edge_tracker가 만드는 **circular topic dependency**(아래 §3.3)는 실제 리스크이므로, "통합" 이 아니라 **"소비 방향 정리"** 로 풀어야 한다.

---

## 2. 두 노드의 책임을 한 장으로 비교

| 항목 | `edge_tracker.py` | `global_planning.cpp` |
|---|---|---|
| 역할 | **현재 pose → path index / node_id / lane_change_zone 추적** | graph 로드 → A* → smoothing → path publish + in-process patch + TF |
| 입력 | `/global_path`, `/track_path_node_ids`, `/global_pose` (or odom) | graphml, csv, `/initialpose`, `/odom`, `/local_path`, `/locked_obstacle_state`, `/in_lane_change_zone` |
| 출력 | `/path_tracking_state`, `/in_lane_change_zone` | `/global_path`, `/control_path`, `/track_path_edge_ids`, `/track_path_node_ids`, map→odom TF |
| 호출 빈도 | pose rate (~20 Hz) | path 생성 시 + 2 Hz publish + odom rate(map TF) |
| 코어 알고리즘 | **windowed nearest-index search** + jump_max hysteresis + CHANGING-mode forward-only window + node_id range 매칭 | A*, Chaikin/Catmull-Rom/B-spline smoothing, dense id remap, patch lifecycle, A*과 entry connector |
| 상태 | `prev_index`, `s_on_path`, mode | 80+ 멤버 (path cache, patch state, TF, mode 등) |
| 언어/패키지 | Python / `planning_2` | C++ / `planning` |

→ **두 노드의 관심사는 거의 직교한다.** 한쪽은 "경로를 만든다", 다른 쪽은 "경로 위에서 내가 어디 있는지 본다". 이 구분 자체는 자연스럽다.

---

## 3. "global_planning에 통합" 안의 장단점

### 3.1 통합의 장점 (사용자 의견 측면)

1. **state 일부 중복 제거.** global_planning에 이미 [`nearest_path_index_from_pose`](../src/planning/src/global_planning.cpp#L2326)가 있고, `latest_start_pose_`도 들고 있다. edge_tracker가 하는 nearest-search와 70% 겹친다.
2. **IPC 비용 제거.** edge_tracker는 pose rate로 `/path_tracking_state`, `/in_lane_change_zone`을 ROS topic으로 내보낸다. 같은 노드 안이면 그냥 함수 호출이다.
3. **Circular topic dependency 해소** (§3.3 참고).

### 3.2 통합의 단점 — 실제로 큰 비용

1. **global_planning.cpp가 이미 3528줄, 멤버 80+개.** 이미 [GLOBAL_PLANNING_MODULARIZATION_PLAN.md](GLOBAL_PLANNING_MODULARIZATION_PLAN.md)에서 **분리 대상**으로 정의된 파일이다. 거기에 새 책임을 더 얹는 것은 명시된 모듈화 방향과 충돌한다.
2. **언어 변경 비용.** Python → C++ 포팅 필요. 309줄짜리 동작 검증된 코드를 굳이 옮길 만큼 가치가 큰가? 실차에서 이미 안정적으로 도는 코드를 건드리는 게 가장 큰 리스크다.
3. **CHANGING-mode forward-only / jump_max / reacquire_dist_threshold 같은 휴리스틱**이 lane_change 시나리오에 강하게 묶여 있다. 이건 graph generator가 가져야 할 책임이 아니라 "주행 추적기" 의 책임이다. 합치면 global_planning의 관심사 경계가 더 흐려진다.
4. **CLAUDE.md 원칙 위배.** "큰 리팩토링보다 작은 patch", "기존 topic/launch 구조를 함부로 깨지 않는다", "복잡한 알고리즘보다 복구 가능하고 디버깅 쉬운 구조 선호" — 통합은 셋 다 정면으로 거스른다.
5. **테스트 분리 어려워짐.** 지금은 Python 노드이므로 path를 mock으로 publish하고 pose를 흘려서 단독 검증이 쉽다. 합치면 graph 로드부터 다 돌려야 path index를 검증할 수 있다.

### 3.3 진짜 문제: circular topic dependency

현재 데이터 흐름:

```
global_planning.cpp
   └─ publish /track_path_node_ids ─┐
                                    ▼
                            edge_tracker.py
                                    │
                                    └─ publish /in_lane_change_zone
                                                    │
                                                    ▼
                                            global_planning.cpp
                                            (in_lane_change_zone_sub_, L405)
                                            → patch 동작 분기에 사용 (L2679)
```

global_planning이 자기가 publish한 데이터의 **파생물을 다시 자기가 구독**한다. 토폴로지상 "두 단계 떨어진 자기 참조" 다.

이게 합치고 싶어지는 진짜 이유라면, **합치는 게 정답이 아니라 소비 방향을 정리하는 게 정답**이다. 옵션:

- **Option A** — global_planning에서 `/in_lane_change_zone` 구독을 끊는다. 어차피 global_planning은 자기가 publish한 path와 node_ids를 들고 있으니, "현재 odom이 어떤 node_id 범위에 있나" 는 내부에서 직접 계산할 수 있다. 이러면 edge_tracker는 **다른 소비자(obstacle_path_patcher 등)** 만 위해 publish한다.
- **Option B** — edge_tracker가 만드는 zone 신호를 global_planning이 **소비만** 하고, global_planning은 zone 자체는 publish하지 않는다(이미 그렇다). 단, 이 경우에도 "이 신호의 source of truth는 edge_tracker" 라는 사실을 명시적으로 두고, global_planning에서는 fallback 계산을 하지 않는다.

둘 중 하나로 정리해도 "통합" 없이 의존성 고리를 끊을 수 있다.

---

## 4. "edge_tracker를 더 분리" 안의 장단점

사용자 표현 그대로 "따로 빼야 하나" — 즉, 지금보다 **더 명확하게 독립 모듈로 두는 방향**.

### 4.1 더 분리해서 좋아질 것
- 이름이 `edge_tracker` 인데 실제로는 **path progress tracker**(path index, s_on_path, node_id, zone) 다. 이름과 패키지(`planning_2`) 위치가 의도를 잘 안 드러낸다 → 이름/위치 정리만으로도 가독성↑.
- **단일 소비자 → 다중 소비자 구조로 명시**. 현재 `/path_tracking_state` 와 `/in_lane_change_zone` 은 각각 다른 노드(향후 control, obstacle_path_patcher 등)가 쓸 수 있는 공용 신호다. 이걸 "global_planning의 부속" 이 아니라 "공용 progress provider" 로 두는 게 깔끔하다.
- Jetson 비용 측면에서도 Python 1개 노드 추가의 비용은 작다 (path size O(수백~수천), pose rate ~20 Hz, 윈도우 search). callback 안에서만 동작하고 별도 timer 없음.

### 4.2 추가로 더 뺄 필요는 없는 부분
- 굳이 별도 패키지로 옮길 필요는 없다. `planning_2/scripts/` 위치 그대로도 충분하다.
- 굳이 C++ 포팅도 지금은 불필요. windowed search는 Python에서도 cheap하다.

---

## 5. 권장안

**유지 + 경계 정리.** 통합하지 않는다. 대신 다음 3가지를 정리한다.

### 5.1 의존성 고리 끊기 (Option A 우선 권장)
- [global_planning.cpp:405](../src/planning/src/global_planning.cpp#L405) 의 `/in_lane_change_zone` 구독을 끊거나, 역할을 명확히 한다.
- 만약 global_planning 안에서 `in_lane_change_zone_` 가 정말 필요하면(L2679 patch stop 분기), 다음 둘 중 하나:
  - (선호) global_planning이 직접 odom + cached_node_ids_ 로 zone 판정 → edge_tracker 결과를 받지 않음.
  - (현행 유지) edge_tracker → global_planning 단방향만 남기고, global_planning은 zone을 publish하지 않음(이미 OK).
- 핵심: **두 노드 사이 "양방향" 으로 보이는 흐름을 단방향으로 정리**.

### 5.2 edge_tracker의 책임을 이름과 README에 명시
- 노드 이름은 그대로 둬도 되지만, [edge_tracker.py](../src/planning_2/scripts/edge_tracker.py) 상단에 한 줄 헤더로 "역할: path progress (index/s/node_id/zone) provider" 라고 적어두면 다른 사람이 봤을 때 헷갈리지 않는다.
- `lane_change_node_ranges` 같은 lane-change-specific 파라미터는 zone 판정의 입력이지 tracker 본체의 책임이 아니라는 점을 분명히 한다.

### 5.3 nearest-search 중복은 신경 쓰지 않는다
- global_planning의 [`nearest_path_index_from_pose`](../src/planning/src/global_planning.cpp#L2326) 와 edge_tracker의 windowed search는 **표면만 비슷하지 사용 맥락이 다르다**.
  - global_planning: replan/trim 기준점, 한 번만 호출.
  - edge_tracker: pose rate에서 prev_index hysteresis + CHANGING-mode forward-only.
- 동일 코드를 굳이 공유하면 hysteresis나 CHANGING-mode 처럼 한쪽에만 필요한 분기가 다른 쪽으로 새어나와 오히려 복잡해진다. **로컬 단순함 우선** (CLAUDE.md 원칙).

---

## 6. 만약 그래도 합치고 싶다면

다음 조건이 모두 성립할 때만 정당화된다:

1. global_planning.cpp가 먼저 [GLOBAL_PLANNING_MODULARIZATION_PLAN.md](GLOBAL_PLANNING_MODULARIZATION_PLAN.md)대로 **모듈화가 끝났을 때.** 즉 graph loader / A* / patch / TF 가 별도 라이브러리/클래스로 분리되어, "Node 본체" 가 얇은 조립자(thin orchestrator) 가 된 뒤.
2. 그 뒤에 `PathProgressTracker` 라는 **별도 C++ 클래스**(파일 분리)로 추가되고, `GlobalPlanningNode` 가 그것을 멤버로 들고 있다 — 즉 같은 프로세스에 있을 뿐 코드 단위로는 여전히 분리.
3. 그 시점에 Python edge_tracker는 deprecate.

이 순서를 지키지 않고 지금 바로 cpp에 합치는 것은 **현재 가장 큰 파일에 책임을 더 얹는 행위** 가 되어 모듈화 방향과 정반대다.

---

## 7. "edge_tracker를 아예 없앨 수는 없나?" — 추가 검토

> 사용자 질문: global_planning이 어차피 `/track_path_node_ids` 를 publish하고, `/in_lane_change_zone` 도 자기가 쓸 거면, edge_tracker 자체를 없애는 게 낫지 않나?

### 7.1 결론: **그대로 없애는 건 안 된다.** edge_tracker의 진짜 consumer는 global_planning이 아니다.

처음 분석 때 "global_planning이 자기가 publish한 데이터의 파생물을 다시 구독한다" 고만 봤는데, **edge_tracker의 출력 중 `/in_lane_change_zone`(Bool) 은 부산물**이고, **메인 출력은 `/path_tracking_state`(PathTrackingState)** 다. 이 메시지를 perception이 소비한다.

### 7.2 실제 소비자 다이어그램

```
                ┌─────────────────────────────────────────────┐
                │             edge_tracker.py                 │
                │  (path progress provider, Python, ~20Hz)    │
                └───────────────┬─────────────────────────────┘
                                │
        ┌───────────────────────┼────────────────────────────┐
        ▼                       ▼                            ▼
  /path_tracking_state    /in_lane_change_zone     (자기 자신)
   (PathTrackingState)         (Bool)
        │                       │
        ├─ obstacle_roi_filter.py (perception_2)
        │     • path_index      ← ROI 윈도우 시작점
        │     • distance_to_path ← off-path 장애물 필터링
        │     • s_on_path       ← arc-length clamp
        │     • in_lane_change_zone ← fallback
        │
        ├─ obstacle_path_patcher.py
        │     • in_lane_change_zone (zone 밖 정지 분기)
        │
        └─ global_planning.cpp (in_lane_change_zone_, patch stop 분기)
```

**진짜 메인 consumer는 [perception_2/obstacle_roi_filter.py](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py)** 다. 이 노드가 path_index / distance_to_path / s_on_path 를 다 쓰고 있다 ([L885](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L885), [L894](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L894), [L927](../src/perception_2/scripts/obstacle_roi_filter/obstacle_roi_filter.py#L927)).

### 7.3 결정적 사실 — global_planning은 이미 `/global_pose` 를 받고 있다

이전 분석에서 놓친 점. global_planning은 이미:

- [`start_pose_sub_`](../src/planning/src/global_planning.cpp#L367) 가 `start_pose_topic_` 을 구독, **default = `/global_pose`** ([L3464](../src/planning/src/global_planning.cpp#L3464)) — edge_tracker가 구독하는 토픽과 동일.
- [`on_start_pose`](../src/planning/src/global_planning.cpp#L3054) 콜백이 이미 pose rate로 호출되고 `latest_start_pose_` 를 갱신.
- [`nearest_path_index_from_pose`](../src/planning/src/global_planning.cpp#L2326) 가 이미 존재 (`min_index` 인자로 prefix 검색까지 지원).
- `cached_path_`, `cached_node_ids_` 가 이미 멤버로 들어있음.

즉 **edge_tracker가 사용하는 모든 입력 데이터가 이미 global_planning 안에 있다.**

### 7.4 그래서 "edge_tracker를 없앤다" 의 진짜 비용 — 재산정

| 필드 | 누가 만들 수 있나 | 추가 비용 |
|---|---|---|
| `path_index` | `nearest_path_index_from_pose` 를 windowed + prev_index 휴리스틱으로 확장 | C++ 30~50줄 |
| `distance_to_path` | nearest-search 결과로 부산물 | 거의 무료 |
| `s_on_path` | path_cb 1회시 누적 거리 테이블 build, lookup만 | 한 번만 build, 무료 lookup |
| `in_lane_change_zone` | `cached_node_ids_[idx]` + zone range 비교 | ~10줄 |
| `jump_max` / `CHANGING-mode forward-only` / `reacquire_dist_threshold` 휴리스틱 | Python 309줄 → C++ 포팅 | ~50~80줄 |
| `PathTrackingState` publisher | publisher + 메시지 채우기 | ~10줄 |
| **합계** | | **~100~150줄** |

이전 분석에서 제가 "callback이 무거워진다, 단독 디버깅 어려워진다" 라고 한 건 **on_start_pose가 이미 pose rate에 있다는 사실**을 빠뜨린 평가다. 실제로는 추가 비용이 그렇게 크지 않다.

### 7.5 통합의 실제 이득 — 정확히 따져보기

| 항목 | 변화 |
|---|---|
| Topic 수 | **거의 변화 없음.** `/path_tracking_state`(perception_2/obstacle_roi_filter), `/in_lane_change_zone`(obstacle_path_patcher) 둘 다 외부 consumer가 있어서 publisher만 이전될 뿐 토픽은 유지. |
| 노드 수 | **-1** (edge_tracker.py 제거) |
| IPC hop | **global_planning 자기 자신의 zone 소비에서만 -1단.** ROS2 DDS 1 hop ≈ 1~5ms. 20Hz pose rate에서 patch 결정에 의미 있는 latency 감소. perception consumer 측은 변화 없음. |
| Source of truth | **단일화.** 현재는 global_planning이 publish한 cached_node_ids_/cached_path를 edge_tracker가 받아 zone 계산해 돌려보낸다. update 시점 race로 두 노드의 path index 인식이 어긋날 수 있음. 흡수하면 race 원천 제거. |
| Lane_change 응답성 | **실측 가능한 개선.** patch 결정에 zone 신호가 즉시 반영. |

남는 비용:
- regression risk (lane_change 휴리스틱 C++ 포팅).
- publish 책임 이전 — perception_2/obstacle_roi_filter 가 의존하는 신호의 source가 바뀐다. 검증 범위 확대.
- 3528줄 + ~150줄 → 모듈화 전 일시적 비대화.

### 7.6 모듈화 순서 — 사용자 논리가 더 설득력 있다

처음에는 "모듈화 후 흡수" 를 권장했지만, 다시 따져보면 **"흡수 먼저 → 모듈화"** 가 더 합리적이다.

**"흡수 먼저" 의 장점:**
1. **모듈화 시 boundary가 명확해진다.** "tracker는 어디로 가나?" 가 미리 정해진 상태(`PathProgressTracker` 클래스)에서 모듈화 시작 → 끊는 지점 결정이 쉬움.
2. **두 작업이 독립.** 흡수는 ~150줄 자기완결적 patch. 모듈화는 별개 PR. 둘이 섞이지 않음.
3. **모듈화 PR이 더 작아진다.** "기존 책임을 추출" 만 하면 됨. "신규 추가 + 추출" 이 동시에 일어나지 않음.
4. **중간 churn 제거.** 시나리오 A(구독만 끊기) → 나중에 C(흡수) 로 가면 A에서 만든 내부 zone 계산 코드가 C에서 더 일반화됨. 한 번에 C로 가면 중간 코드 없음.

**"흡수 후 모듈화" 의 단점 (감수해야 할 것):**
- 모듈화 직전 일시적으로 파일이 더 커짐. 단, +150줄/3528줄 = 4% 증가. 모듈화의 의미를 훼손할 정도는 아님.
- 흡수 단독 PR에서 lane_change 회귀 검증이 필수.

### 7.7 권장 — 흡수 먼저, 모듈화 나중

가능한 경로 3가지 중 **시나리오 (C) 흡수를 모듈화 이전에 먼저 하는 것**을 권장.

**시나리오 (C) — global_planning 흡수, 모듈화 이전에 수행:**
- on_start_pose 안에서 windowed nearest + prev_index 휴리스틱 → path_index/s_on_path/distance_to_path 계산.
- 새로운 헬퍼 클래스 `PathProgressTracker`(같은 cpp 안 또는 별도 헤더)로 캡슐화 → 모듈화 시 추출 단위가 됨.
- `/path_tracking_state` 와 `/in_lane_change_zone` publisher가 global_planning으로 이전.
- edge_tracker.py, planning_2의 sim/lab_lane_change.yaml 를 cpp parameter로 이전 후 폐기.
- **장점**: 단일 source of truth. global_planning 자기 zone 소비의 IPC 제거. 모듈화 시 boundary 미리 결정.
- **단점**: lane_change 휴리스틱 회귀 검증 필요. 일시적 파일 비대화(+150줄/3528줄, 4%).

**시나리오 (A) — `/in_lane_change_zone` 구독만 끊기:**
- 단독으로는 더 작지만, 결국 (C) 로 갈 거면 **중간 단계로서 의미가 약함.** A에서 만든 내부 zone helper가 C에서 더 일반화되어 결국 다시 작성됨.
- (C) 를 안 한다고 결정한 경우에만 가치 있음.

**시나리오 (B) — Python → C++ 포팅 후에도 별도 노드 유지:**
- Jetson에서 Python 309줄 노드는 이미 충분히 가벼움. C++ 이득이 작고, 노드 분리도 그대로라 IPC도 그대로. **버린다.**

### 7.8 "필요 없게 만들 수 있나" 에 대한 직답

**있다, 그리고 모듈화 이전에 하는 게 맞다.**

이유 정리:
1. global_planning은 이미 `/global_pose`, `cached_path_`, `cached_node_ids_`, `nearest_path_index_from_pose` 다 갖고 있음 → 추가 비용 ~150줄.
2. 흡수가 모듈화 이전에 끝나면, 모듈화 PR은 "신규 + 추출" 이 아니라 "추출만" 하면 됨 → 더 작고 안전.
3. 흡수는 자기완결적 patch로 단독 검증 가능 (lane_change 시나리오 A/B 비교).
4. end state가 (C) 로 가는 게 결정이라면 (A) 는 우회로일 뿐 → 한 번에 (C) 로 가는 게 적은 churn.

**다만 회귀 검증을 반드시 동반해야 한다.** 흡수 직후의 검증 항목:
- lane_change 시나리오에서 zone 진입/이탈 timing이 기존 edge_tracker와 동일한가.
- prev_index hysteresis (jump_max) 동작 동일 — pose가 jump했을 때 path index가 동일하게 clamp되는가.
- CHANGING-mode forward-only 동작 동일.
- obstacle_roi_filter의 ROI 시작 index가 기존과 동일.
- s_on_path 값이 기존과 동일 (numerical equivalence).

---

## 9. 재구성 — "path-dependent 정보는 path 소유자가 제공한다"

이 섹션은 사용자의 framing을 정식 분석으로 전환한 것이다. 결론은 §7 의 시나리오 (C) 와 같지만, **이유가 다르고 그 이유가 더 강하다.**

### 9.1 원칙: Separation of Concerns

obstacle_roi_filter가 실제로 필요로 하는 것은 무엇인가?

| 필드 | 용도 | 본질 |
|---|---|---|
| `path_index` | path 위 ROI 윈도우 시작점 | "내 위치가 path 어디인가" |
| `distance_to_path` | off-path 장애물 필터 | "내가 path에서 얼마나 떨어졌는가" |
| `s_on_path` | arc-length clamp | "path에서 얼마나 진행했나" |
| `in_lane_change_zone` | zone-dependent ROI 동작 | "지금 이 path 구간이 어떤 종류인가" |

이 4개 필드의 공통점: **모두 "path"라는 공유 자산 위에서 정의되는 정보**다. 즉 path를 소유한 노드가 가장 자연스러운 source다.

현재 구조는 이걸 **두 단계로 분리**하고 있다:
1. global_planning: raw path 데이터(`/global_path`, `/track_path_node_ids`) publish
2. edge_tracker: raw 데이터를 받아 derived query(`path_index` 등) 계산해 publish

이 분리에는 정당한 이유가 있어야 한다 — 예를 들어 "여러 path 후보 중 다른 source의 path에서도 progress를 계산해야 한다" 같은. 그런데 실제로는 edge_tracker가 받는 path는 **항상 global_planning이 publish하는 그 path 하나뿐**이다. 그렇다면 분리할 이유가 없다.

**Demeter's law 관점**: consumer가 "path 위 어디인가?" 라고 물으면, 답은 **path를 만든 곳에서 직접** 와야 한다. 중간에 raw 데이터를 받아 답을 만드는 노드가 끼면, 그 노드는 SoC 원칙상 "잉여 중계자" 다.

### 9.2 토픽 흐름 — 현재 vs 흡수 후

**현재 (5개 publish + 1개 self-loop):**

```
global_planning.cpp
  ├─► /global_path ──────────────► control, perception, parking, lane_localizer, obstacle_path_patcher, obstacle_roi_filter (fallback)
  ├─► /control_path ─────────────► (control 등)
  ├─► /track_path_node_ids ──────► edge_tracker [유일한 consumer]
  ├─► /track_path_edge_ids ──────► (NO CONSUMER — dead publish)
  │                          ◄──── /in_lane_change_zone ◄── edge_tracker  (자기 self-loop!)
  └─◄ /in_lane_change_zone ◄───── edge_tracker

edge_tracker.py
  ├─◄ /global_path
  ├─◄ /track_path_node_ids
  ├─◄ /global_pose
  ├─► /path_tracking_state ──────► obstacle_roi_filter
  └─► /in_lane_change_zone ──────► obstacle_path_patcher, obstacle_roi_filter, global_planning
```

**흡수 후 (4개 publish, self-loop 제거, dead topic 제거):**

```
global_planning.cpp
  ├─► /global_path ──────────────► control, perception, parking, lane_localizer, obstacle_path_patcher, obstacle_roi_filter (fallback)
  ├─► /control_path ─────────────► (control 등)
  ├─► /path_tracking_state ──────► obstacle_roi_filter
  └─► /in_lane_change_zone ──────► obstacle_path_patcher, obstacle_roi_filter
```

| 비교 항목 | 현재 | 흡수 후 | 변화 |
|---|---|---|---|
| global_planning publish topic 수 | 5 | 4 | −1 (`/track_path_node_ids` 내부화) |
| Dead-letter topic | 1 (`/track_path_edge_ids`) | 0 | −1 (정리) |
| Self-loop (자기가 만든 데이터의 파생물을 자기가 구독) | 1 | 0 | 해소 |
| 노드 수 | edge_tracker 1개 추가 | 제거 | −1 |
| `/path_tracking_state` 의 source | edge_tracker (Python, derived) | global_planning (C++, source-of-truth) | 단일화 |
| obstacle_roi_filter의 path 정보 의존 깊이 | 2단 (global_planning → edge_tracker → consumer) | 1단 (global_planning → consumer) | −1 hop |

### 9.3 사용자 framing이 §7 framing보다 강한 이유

§7 에서는 "edge_tracker 흡수" 라는 frame으로 접근해 다음을 비용으로 봤다:
- regression risk (휴리스틱 포팅)
- publish 책임 이전 부담
- 일시적 파일 비대화

이게 모두 **edge_tracker 코드를 옮긴다** 는 가정에서 나온 비용이다. 하지만 사용자 framing(**"path 소유자가 path 정보를 제공한다"**)으로 보면:

- path_index/distance/s_on_path는 single nearest-search + cumulative arc-length 테이블이면 자연스럽게 나온다. 이건 이미 global_planning에 [`nearest_path_index_from_pose`](../src/planning/src/global_planning.cpp#L2326)로 존재. **edge_tracker의 휴리스틱 일부는 처음부터 over-engineered였을 가능성**이 있다.
- 예를 들어 `prev_index` window + `jump_max` clamp는 "edge_tracker가 path를 받자마자 prev_index가 reset되는데 pose는 계속 들어와서 wrong-direction match를 막기 위해" 같은 **edge_tracker 자체 구조에서 비롯된 보호 로직**일 수 있다. global_planning은 path 갱신 시점을 자기가 알기 때문에 같은 보호가 필요 없을 수 있음.
- CHANGING-mode forward-only 같은 lane_change-specific 보호만 필수로 옮기고, 나머지는 단순 nearest-search로 시작해도 동작할 가능성이 있다.

→ **흡수의 실제 코드량은 §7 에서 추정한 ~150줄보다 작을 수 있다.** 휴리스틱 중 일부는 redundant.

### 9.4 잠재적 위험 — 정직하게

이 framing의 약점:

1. **휴리스틱이 "잉여" 인지 "필요" 인지 검증 필요.**
   - `jump_max`, `reacquire_dist_threshold` 가 실제 lab/실차 주행에서 어떤 상황에 trigger됐는지 ROS bag 분석해야 한다. 만약 GPS pose가 가끔 튄 적이 있어서 만든 보호라면, global_planning에 흡수해도 같은 보호가 필요하다.
   - 검증 없이 "필요 없는 보호" 라고 단정하면 회귀 발생.
2. **CHANGING-mode는 어디서 알게 되나?**
   - 현재 edge_tracker는 `mode` 파라미터로 받지만, lane_change 시작/종료를 누가 알려주는가? global_planning은 `lane_change_started_sub_`/`lane_return_completed_sub_` 를 이미 구독 → **이 정보 자체는 이미 가지고 있다.** 흡수 시 자연스러움.
3. **`s_on_path` 의 numerical equivalence.**
   - Python `math.hypot` 누적 vs C++ `std::hypot` 누적은 일반적으로 동등하지만, 부동소수점 누적 순서/단위 차이로 미세하게 다를 수 있다. obstacle_roi_filter의 clamp 경계에 영향을 주는지는 확인 필요.

### 9.5 단계별 실행 — 권장 sequence

1. **선행: ROS bag 분석.** 현재 edge_tracker 동작 로그를 보고 `prev_index window`, `jump_max`, `reacquire_dist_threshold`, `CHANGING-mode forward-only` 가 실제로 trigger되는 빈도/시나리오 파악. 어느 휴리스틱이 진짜 필요한지 판정.
2. **흡수 구현.** global_planning 내부에 `PathProgressTracker` 헬퍼 (멤버 클래스 또는 별도 헤더) 추가:
   - on_start_pose에서 호출.
   - 입력: `cached_path_`, `cached_node_ids_`, 현재 pose, lane_change_active_ 상태(이미 멤버), zone range(parameter).
   - 출력: PathTrackingState 메시지 + zone Bool.
   - 1단계에서 진짜 필요한 휴리스틱만 포함.
3. **publisher 추가.** `/path_tracking_state`, `/in_lane_change_zone` 을 global_planning에서 publish.
4. **shadow mode 검증.** edge_tracker는 살려둔 상태로 global_planning이 다른 토픽 이름(예: `/path_tracking_state_v2`)으로 동시 publish → bag으로 두 신호 비교. 동등하면 다음 단계.
5. **cutover.** edge_tracker.py 의 launch 등록 제거, 토픽 이름을 정식 이름으로 전환, `/track_path_node_ids` publisher 제거(외부 consumer 없음 확인됨), `/track_path_edge_ids` publisher 제거 (dead).
6. **cleanup.** edge_tracker.py 파일 삭제, planning_2/config/sim_lane_change.yaml, lab_lane_change.yaml 정리(또는 global_planning parameter로 이전), planning_2 패키지에서 edge_tracker entry 제거.
7. **그 다음**: [GLOBAL_PLANNING_MODULARIZATION_PLAN](GLOBAL_PLANNING_MODULARIZATION_PLAN.md) — `PathProgressTracker` 도 추출 단위 중 하나로 포함.

---

## 10. 결론 (최종)

네 라운드 토론 후 정리:

1. **올바른 framing은 "edge_tracker 흡수" 가 아니라 "path 소유자가 path-dependent 정보를 직접 제공" 이다.** SoC 원칙상 path를 만든 노드가 "path 위 어디인가" 라는 query에 답하는 게 자연스럽다. edge_tracker는 이 구조에서 잉여 중계자.
2. **토픽 흐름이 실제로 정리된다:**
   - `/track_path_node_ids` → 외부 consumer가 edge_tracker 단 하나뿐. 흡수 시 내부화 → −1 topic.
   - `/track_path_edge_ids` → 이미 dead-letter publish, 정리 가능 → −1 topic.
   - global_planning self-loop (`/in_lane_change_zone` 자기 구독) 해소.
   - obstacle_roi_filter의 path 정보 의존 깊이: 2단 → 1단.
3. **가능한가 — Yes.** global_planning은 이미 `/global_pose`, `cached_path_`, `cached_node_ids_`, `nearest_path_index_from_pose`, lane_change 상태(`lane_change_active_`) 를 다 갖고 있다. 추가 코드는 §7 추정 ~150줄에서 더 줄어들 가능성이 있다(휴리스틱 중 일부는 edge_tracker 구조 자체에서 나온 잉여일 수 있음).
4. **순서: 흡수 → 모듈화.**
   - 흡수 PR은 자기완결적, 단독 검증 가능.
   - 모듈화 PR은 "추출만" 으로 단순화. `PathProgressTracker` 가 추출 단위 중 하나가 됨.
   - 시나리오 A(`/in_lane_change_zone` 구독만 끊기) 는 end state가 흡수라면 중간 churn, 권장하지 않음.
5. **검증 절차 필수 (§9.5)**:
   - **선행**: ROS bag 분석으로 휴리스틱(`jump_max`, `reacquire_dist_threshold` 등) 이 실제로 trigger되는지 확인 → 진짜 필요한 보호만 포팅.
   - **shadow mode**: edge_tracker 살려둔 상태로 global_planning이 별도 토픽으로 동시 publish, bag 비교.
   - **cutover**: 동등성 확인 후 edge_tracker 폐기, dead 토픽도 정리.

**최종 권고**: 사용자 framing대로 진행하되, shadow mode 비교 검증을 반드시 거치는 단계적 cutover를 채택할 것.
