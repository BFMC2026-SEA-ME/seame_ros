# global_planning.cpp 모듈화 가능성 분석

> 대상: [src/planning/src/global_planning.cpp](../src/planning/src/global_planning.cpp) (총 3528줄)
> 작성일: 2026-04-24
> 목표: 현재 "single-file ROS 노드" 구조를 기능 단위로 분리해 유지보수성과 테스트 용이성을 높이는 방법 조사.

---

## 1. 결론 요약

- 지금 `global_planning.cpp`는 **graph loader / csv loader / A\* / smoothing / path id remap / default entry connector / path switching / in-process patch / TF publisher / ROS node orchestration** 이 전부 한 파일, 하나의 `GlobalPlanningNode` 클래스 안에 들어가 있다.
- 사용자가 지목한 **"CSV 로드 부분"** 과 **"patch 붙이는 부분"** 은 실제로 서로 독립적이며, ROS topic/callback 에 의존하지 않는 순수 로직이 대부분이라 **모듈화가 매우 쉽고 이득이 크다**.
- 나머지 영역도 대부분 state 의존성이 단순하다. 단, `GlobalPlanningNode` 가 내부에 들고 있는 멤버 변수가 80개가 넘기 때문에 **"클래스 쪼개기"** 보다 **"관심사 별 파일/클래스로 컴포지션"** 하는 방향이 안전하다.
- 권장 전환 전략: **Node 는 그대로 두고, 비-ROS 로직을 별도 라이브러리(namespace) 로 뽑아내 Node 가 "얇은 조립자"** 로 남게 만든다. 한 번에 뒤엎지 않고 **patch 모듈 → csv loader → graphml loader 순서로 단계적** 으로 분리하는 것이 안전.

---

## 2. 현재 상태 스냅샷

### 2.1 파일 크기/복잡도
- `global_planning.cpp`: **3528 줄**, 단일 translation unit.
- `GlobalPlanningNode` 클래스의 private 멤버 변수: **80개 이상** (line 3356–3519 참고).
- 헤더 [`include/planning/global_planning.hpp`](../src/planning/include/planning/global_planning.hpp) 는 사용되지 않음 — 실제 선언은 전부 `.cpp` 안 익명에 가까운 형태.

### 2.2 파일 안에 함께 들어있는 "관심사"
실제 코드 위치를 기준으로 책임을 나눠보면 최소 **10개 이상**의 관심사가 섞여 있다.

| # | 관심사 | 위치(대략) | 의존성 |
|---|---|---|---|
| 1 | 기하/수학 util (`dist2d`, `angle_rad`, `normalize_angle`, `yaw_from_quat`, `point_seg_dist2`) | L78–97, L1197–1219, L1522–1544 | 순수함수 |
| 2 | Path smoothing (`chaikin_smooth`, `catmull_rom_spline`, `bspline_smooth`, `resample`) | L99–241, L1146–1180 | 순수함수 |
| 3 | XML helper (`local_name`, `first_child_by_local`, `children_by_local`) + path 경로 해석 | L243–310 | tinyxml2, filesystem |
| 4 | **GraphML loader / graph index loader** (`load_graphml_safe`, `load_graph_index_only_safe`) | L651–980 | tinyxml2, Node logger |
| 5 | **A\*** (`astar_safe`) + dense id remap (`build_dense_ids_from_path`, `infer_raw_ids_from_graph`) | L982–1141, L1554–1619 | nodes\_/adj\_/edge\_id\_map\_ |
| 6 | **CSV default path loader** (`load_default_path_safe`, `parse_double`, `split_tokens`, `lower_copy`) | L1212–1484 | 파일 IO, smoothing 모듈 |
| 7 | nav\_msgs::Path 빌드/ID remap (`build_path_message_from_nodes`, `build_path_cached_safe`) | L1706–2132 | 4,5 사용 |
| 8 | Default-mode entry connector (current pose → default path 시작까지 연결) | L1680–2087, L2197–2282 | 5, 7, ROS pose 상태 |
| 9 | Path selection / trimming / global↔local 전환 (`set_active_path_*`) | L2315–2442 | ROS state |
| 10 | **In-process patch 생성 + lifecycle** (`build_local_patch_from_locked`, `update_active_patch_state`, `project_obstacle_to_path`, `maybe_clear_with_confirm`, `clear_active_patch`) | L2536–2955 | 1, 2, selected\_path\_ |
| 11 | map→odom static TF broadcaster (`init_map_tf_if_needed`) | L1621–1661 | ROS TF |
| 12 | ROS 콜백/타이머 오케스트레이션 (`on_*`, `on_timer`, `on_replan_timer`, `on_retry_timer`) + publish 로직 | L3054–3320 | 나머지 전부 |
| 13 | 모드 관리 (`PlanningMode`, `parse_planning_mode`, `set_runtime_planning_mode`, `path_file_for_mode`) | L528–551, L1486–1511 | ROS parameter |
| 14 | Config YAML 로딩 (`load_config`) | L553–646 | yaml-cpp |

### 2.3 관찰
- **1–6, 7의 일부** 는 ROS 객체(노드 로거 제외)에 전혀 의존하지 않는 **순수 로직**이다. 이 부분만 뽑아도 거의 1500줄 이상이 노드에서 빠져나간다.
- **10번 patch** 는 외부에선 "locked obstacle 1개 + 현재 selected\_path\_" 만 있으면 돌아가는 self-contained 상태기계. 입출력이 명확하다.
- **12번(ROS callback)** 은 이미 다른 관심사에 대한 "얇은 위임" 에 가깝다 — 콜백 안에서 실제 로직은 멤버함수 한두 개로 위임된다. 모듈화 이후 이 부분을 얇게 유지하기 좋다.
- **8번 entry connector** 는 로직이 복잡하지만 사용하는 데이터가 `cached_path_` + current pose + graph 로 비교적 한정적 → 단독 클래스로 뺄 수 있다.

---

## 3. 사용자가 지목한 두 영역 상세 분석

### 3.1 CSV 불러오는 부분 (`load_default_path_safe` + 관련)

현재 `load_default_path_safe` (L1243–1484) 는 다음 **이질적인 책임 6가지**를 한 함수에서 수행한다:

1. 파일 열기/존재 확인
2. 헤더 유무 감지 + 토큰 분리 (`split_tokens`, `parse_double`)
3. x/y/yaw/node\_id/edge\_id 컬럼 매핑
4. Smoothing (`chaikin/catmull/bspline`) 선택 적용 + `resample`
5. `node_ids/edge_ids` 를 dense path 길이에 맞춰 remap (`remap_dense_ids` lambda)
6. CSV에 id 가 없으면 GraphML 인덱스 로더를 호출해 (`load_graph_index_only_safe` → `infer_raw_ids_from_graph`) id 추론
7. 결과를 `cached_path_`, `cached_edge_ids_`, `cached_node_ids_`, `path_start_`, `path_start_yaw_`, `map_tf_initialized_` 등 **Node 멤버** 에 직접 대입

이 7가지를 전부 한 함수에 합쳐두니 **테스트 불가능**하고 **실패 지점이 섞여서 로그만으로 원인 추적이 어렵다**.

#### 쉽게 뽑을 수 있는 구조

```
path_io/
├── path_csv_loader.hpp/.cpp        # 파일 → vector<NodeXY> + raw ids
│     struct CsvPath { vector<NodeXY> pts; vector<double> yaws;
│                       vector<int> node_ids; vector<int> edge_ids; };
│     std::optional<CsvPath> load_csv_path(const std::string& path,
│                                          std::string* err = nullptr);
│
├── path_smoothing.hpp/.cpp         # chaikin / catmull / bspline / resample
│     vector<NodeXY> apply_smoothing(const vector<NodeXY>& pts,
│                                    const SmoothingParams& cfg);
│     vector<NodeXY> resample(const vector<NodeXY>& pts, double ds);
│
└── path_id_remap.hpp/.cpp          # raw ids → dense ids (arc length 기반)
      bool remap_dense_ids(const vector<NodeXY>& raw_pts,
                           const vector<int>& raw_ids,
                           const vector<NodeXY>& dense_pts,
                           vector<int>& out_ids);
```

- 이렇게 나누면 CSV 로더는 **파일 파싱만** 담당.
- Smoothing 은 **노드 멤버(`smoothing_method_`, `spline_alpha_` 등)를 읽지 않고** `SmoothingParams` 하나만 받는 자유 함수.
- id remap 은 A\*/graphml 출력도 같은 함수로 재사용 가능 (현재도 lambda + `build_dense_ids_from_path` 가 개념상 동일한 일을 한다).

#### 부가효과
- `split_tokens/parse_double/lower_copy/trim_copy` 같은 util 은 CSV loader 내부에 묶여 나가므로 Node 파일이 자연스럽게 정리된다.
- 파일 로드 실패와 smoothing 실패가 **다른 에러**로 분리돼 런칭시 진단 로그가 명확해진다.

### 3.2 Patch 붙이는 부분 (in-process patch)

L2536–2955 에 걸쳐 `GlobalPlanningNode` 안에 포함된 "patch" 관련 코드는 **이미 별도 클래스 후보 1순위**다. 구성은 다음과 같다.

- **입력**:
  - `selected_path_` (nav\_msgs::Path)
  - 한 개의 `seame_msgs::msg::ObstacleState` (locked obstacle)
  - `in_lane_change_zone_` (Bool)
  - 현재 ego pose (`latest_start_pose_`)
  - 파라미터 20개 (`patch_target_offset_m_`, `patch_entry_ramp_m_`, `patch_min_hold_sec_` 등)
- **내부 상태**:
  - `patch_path_cache_`, `patch_path_active_`, `patch_track_id_`, `patch_applied_stamp_`, `patch_end_s_`, `patch_base_path_uid_`, `patch_clear_pending_`, `prev_patched_range_` 등
- **출력**:
  - 최종 `control_path`(patch 반영/미반영) nav\_msgs::Path
  - 상태 전이 로그

즉 **"하나의 obstacle 에 대해 path 를 국소적으로 shift 하는 ramp-in/ramp-out state machine"** 인데, 이 모든 상태가 GlobalPlanningNode 의 멤버로 평평하게 노출돼 있다.

#### 쉽게 뽑을 수 있는 구조

```
patch/
└── path_patcher.hpp/.cpp
      struct PatchConfig {
        double target_offset_m;
        double entry_ramp_m, return_ramp_m;
        double front_clear_m, rear_clear_m;
        double ego_length_m, default_obs_len_m;
        double min_obs_ahead_m, max_obs_ahead_m;
        double min_window_m, backtrack_allow_m, extra_leadin_m;
        double obstacle_timeout_sec, min_hold_sec, max_lifetime_sec;
        double lock_loss_hold_sec, clear_confirm_sec, completion_margin_m;
        bool force_left_for_blocking;
        bool stop_outside_zone_enabled;
      };

      class PathPatcher {
      public:
        PathPatcher(PatchConfig cfg, rclcpp::Clock& clock, rclcpp::Logger log);

        // 새 lock msg 유입 시
        bool try_start(const nav_msgs::msg::Path& base,
                       const geometry_msgs::msg::PoseStamped& ego,
                       const seame_msgs::msg::ObstacleState& obs,
                       bool in_zone);

        // 매 tick
        void tick(const nav_msgs::msg::Path& current_selected,
                  const geometry_msgs::msg::PoseStamped& ego,
                  rclcpp::Time now);

        // 외부에서 base path 교체된 경우 표식
        void notify_base_path_uid(uint64_t uid);

        bool active() const;
        const nav_msgs::msg::Path& output() const;   // patch 적용된 path
      };
```

- `build_local_patch_from_locked`, `is_locked_obstacle_patchable`, `project_obstacle_to_path`, `update_active_patch_state`, `maybe_clear_with_confirm`, `clear_active_patch` 가 전부 이 클래스 내부로 들어간다.
- Node 입장에서는:
  ```cpp
  if (patcher_.try_start(selected_path_, ego, *msg, in_lane_change_zone_))
      publish_control_path_now();
  // on_timer 안:
  patcher_.tick(selected_path_, ego, now());
  const auto& ctrl = patcher_.active() ? patcher_.output() : selected_path_;
  control_path_pub_->publish(ctrl);
  ```
  이 정도로 콜백이 줄어든다.
- **Patch 관련 멤버 20+ 개가 Node 에서 사라진다** → 남는 멤버를 읽기 훨씬 쉬워진다.
- 테스트 전략: PathPatcher 는 ROS publisher/subscriber 없이 생성 가능 → gtest 로 "8s min-hold 유지되는지", "base path 교체 시 즉시 clear", "ramp weight 곡선" 등을 단위 검증 가능.

---

## 4. 그 외 모듈화 후보

### 4.1 GraphMLLoader (우선순위 중)

`load_graphml_safe` + `load_graph_index_only_safe` 는 거의 동일한 파싱을 두 번 중복 구현하고 있다. 하나의 loader 로 통합하고, "A\* 준비까지" / "index 만" 은 바깥에서 선택.

```
graph/
└── graphml_loader.hpp/.cpp
      struct GraphData {
        std::unordered_map<std::string, NodeXY> nodes;
        std::unordered_map<std::string, std::vector<Edge>> adj;
        std::unordered_map<EdgeKey, int, EdgeKeyHash> edge_id_map;
      };
      std::optional<GraphData> load_graphml(const std::string& path,
                                            std::string* err = nullptr);
```

이점:
- tinyxml2 의존을 한 파일에 격리 (현재는 Node 가 tinyxml2 include).
- graph parsing 버그 수정 시 한 곳만 바꾸면 된다 (지금은 두 함수 동기화 필요).

### 4.2 AStarPlanner (우선순위 중)

`astar_safe` 는 `nodes_/adj_` 을 읽고 `vector<string>` 을 반환하는 순수 함수에 가깝다.

```
graph/
└── astar.hpp/.cpp
      struct AStarConfig { double max_turn_deg; bool forbid_backtrack; double turn_penalty; };
      bool astar(const GraphData& g,
                 const std::string& start, const std::string& goal,
                 const AStarConfig& cfg,
                 std::vector<std::string>& out);
```

Node 에서 멤버 `max_turn_deg_`, `forbid_backtrack_`, `turn_penalty_` 를 `AStarConfig` 에 묶어 넘기면 된다.

### 4.3 DefaultEntryConnector (우선순위 낮음 — 선택적)

L1680–2087 의 default mode entry 연결 로직(`try_build_default_entry_connector`, `combine_entry_path_with_default`, `maybe_finish_default_entry_connector`, `resolve_default_connector_start`)은 **CSV default path** 와 **현재 GPS/manual 시작 pose** 를 이어주는 별도 책임이다. 단, 이 부분은 `cached_path_`, `selected_path_`, `latest_gps_start_pose_`, `latest_start_pose_`, `default_connector_*` 8개 상태에 물려 있어서 빼낼 때 인터페이스 설계가 patch/csv 보단 까다롭다. 먼저 patch/csv 분리가 끝난 뒤 고려.

### 4.4 MapOdomTfPublisher (우선순위 낮음)

`init_map_tf_if_needed` 는 독립적이지만 코드량이 40줄 정도라 지금 당장은 이득이 작다. Node 안 private 메소드로 두되, 파라미터 구조체만 하나 뽑으면 읽기 충분.

### 4.5 PlanningConfig (우선순위 높음, 효과 큼)

현재 `load_config()` 는 40개에 가까운 `load_string/bool/int/double` 호출과 Node 멤버 대입을 섞어놓았다. 실수하면 이름이 어긋나도 빌드가 성공한다. 이 부분을 `struct PlanningConfig` + 로더 함수로 빼면:

```
config/
└── planning_config.hpp/.cpp
      struct PlanningConfig {
        std::string graphml_path, default_path_file, parking_path_file;
        std::string start_node_id, goal_node_id;
        SmoothingParams smoothing;
        AStarConfig astar;
        PatchConfig patch;
        // ... frame/topic 이름들
      };
      bool load_from_yaml(const std::string& file, PlanningConfig& out);
```

이렇게 하면 위의 모든 모듈이 **단 하나의 config struct** 만 생성자에서 받으면 되어 테스트와 launch 파라미터 정리가 깔끔해진다.

---

## 5. 권장 목표 디렉토리 구조

```
src/planning/
├── include/planning/
│   ├── geometry.hpp            # NodeXY, Edge, dist2d, angle 등
│   ├── path_smoothing.hpp
│   ├── path_csv_loader.hpp
│   ├── graphml_loader.hpp
│   ├── astar.hpp
│   ├── path_id_remap.hpp
│   ├── path_patcher.hpp
│   ├── planning_config.hpp
│   └── global_planning_node.hpp   # 얇은 Node 선언
└── src/
    ├── geometry.cpp
    ├── path_smoothing.cpp
    ├── path_csv_loader.cpp
    ├── graphml_loader.cpp
    ├── astar.cpp
    ├── path_id_remap.cpp
    ├── path_patcher.cpp
    ├── planning_config.cpp
    └── global_planning_node.cpp   # ROS 콜백/배선만 남김
```

- `global_planning_node.cpp` 는 최종적으로 **500줄 이하**로 줄어드는 것이 목표.
- 각 순수 모듈은 gtest 로 단위 테스트 가능 (`colcon test`).
- CMake 는 `add_library(planning_core ...)` + `add_executable(global_planning ...)` 로 분리.

---

## 6. 단계적 마이그레이션 플랜 (SpecKit 원칙에 맞춘 작은 patch)

> CLAUDE.md: "큰 리팩토링보다 작은 patch를 우선합니다" — 아래 순서로 각 단계가 **독립 commit** 이 되도록 진행.

### Step 1. 순수 util + smoothing 분리 (위험도 매우 낮음)
- `geometry.hpp/.cpp`: `NodeXY`, `Edge`, `EdgeKey`, `dist2d`, `angle_rad`, `normalize_angle`, `yaw_from_quat`, `point_seg_dist2` 이동.
- `path_smoothing.hpp/.cpp`: `chaikin_smooth`, `catmull_rom_spline`, `bspline_smooth`, `resample` 이동.
- Node 측은 `#include` 만 바뀌고 **호출 형태 그대로**.
- 검증: lab.launch.py 로 global\_path topic 발행량/hash 가 이전과 동일한지 `ros2 topic hz` + `ros2 topic echo` 로 확인.

### Step 2. CSV loader 분리 (사용자 지정 대상)
- `path_csv_loader.hpp/.cpp` 생성 → `load_default_path_safe` 의 "파일 파싱 + 컬럼 매핑" 부분만 이동.
- `path_id_remap.hpp/.cpp` 에 `remap_dense_ids` 공통화.
- Node 에서는 `auto csv = load_csv_path(path);` 한 줄 뒤에 smoothing + remap + cached\_path\_ 세팅만 수행.
- 검증: default 모드로 lab.launch.py 구동 → `/global_path` 의 poses 수, `/track_path_node_ids` / `/track_path_edge_ids` 가 이전과 동일한지 rosbag diff.

### Step 3. Patch 모듈 분리 (사용자 지정 대상)
- `path_patcher.hpp/.cpp` 생성. `PatchConfig` 로 20개 파라미터 묶음.
- Node 에서 patch 관련 멤버 20+개 삭제, `PathPatcher` 인스턴스 하나로 교체.
- 콜백은 `on_locked_obstacle`, `on_in_lane_change_zone`, `on_timer` 3 곳에서 위임만.
- 검증: lab 에서 대각 obstacle 놓고 기존 patch 회피 궤적 과 **동일 범위(±2cm)** 로 재현되는지 rosbag 비교. `patch held/cleared` 로그 시점도 동일해야 함.

### Step 4. GraphML loader + A\* 분리
- 중복 파싱 제거 (`load_graphml_safe` vs `load_graph_index_only_safe`).
- `astar.hpp/.cpp` 로 A\* 이동.
- 검증: click\_node 모드로 goal topic 몇 번 바꿔보며 planned path node sequence 가 기존과 일치하는지 확인.

### Step 5. PlanningConfig 통합
- `struct PlanningConfig` 도입, `load_config()` 재작성.
- 각 모듈 생성자에 `const PlanningConfig&` 만 주입.

### Step 6. (선택) DefaultEntryConnector 추출
- patch/csv 가 안정된 뒤 진행. 인터페이스 설계 주의.

각 Step 마지막에는 **실차 주행 1바퀴** 로 회귀 없는지 확인한 뒤 다음 단계로.

---

## 7. 기대 효과

| 항목 | 현재 | 모듈화 후 |
|---|---|---|
| 가장 큰 파일 줄 수 | 3528 | ~500 (Node) + 평균 150/모듈 |
| `GlobalPlanningNode` private 멤버 | 80+ | 30 이하 (참조/std::unique_ptr 위주) |
| 단위 테스트 가능 영역 | 거의 0 | smoothing / csv / graphml / astar / patch / id remap 전부 |
| Patch 파라미터 튜닝 시 수정 범위 | Node .cpp 전체 재컴파일 (~3500줄) | patcher.cpp 만 재컴파일 |
| CSV 포맷 확장 시 영향 | Node 로더/smoothing/remap 섞인 함수 수정 | csv\_loader 만 수정 |
| tinyxml2 include 노출 | Node 전역 | graphml\_loader.cpp 안으로 격리 |

---

## 8. 주의/리스크

1. **기능 동등성 회귀 위험**
   - 특히 `load_default_path_safe` 안의 "smoothing 후 id remap → 없으면 graph 기반 추론" 순서는 실차 결과에 직접 영향. 동일 입력에 대해 같은 `cached_edge_ids_/cached_node_ids_` 를 뽑는지 **bit-exact** 는 아니어도 sequence 비교로 검증 필수.
2. **Patch 상태기계 타이밍 회귀**
   - `patch_min_hold_sec_`, `clear_confirm_sec` 같은 시간 기반 로직은 unit test 만으론 부족. 반드시 실차 1회는 돌린다.
3. **`GlobalPlanningNode` 생성자 순서 의존성**
   - 현재 생성자에서 publisher/subscriber/타이머 생성 → 즉시 `load_graphml_safe` / `load_default_path_safe` 호출 → 그 결과가 `prepare_default_mode_entry_resolution()` 에 영향. 모듈로 뽑을 때도 "로드 실패 시 재시도 타이머가 여전히 동작" 하는 flow 를 깨지 말 것.
4. **헤더 [`include/planning/global_planning.hpp`](../src/planning/include/planning/global_planning.hpp) 는 현재 사용되지 않음**
   - 실제 Node 선언은 .cpp 안에 있다. 모듈화 과정에서 이 헤더를 "진짜 Node 선언" 으로 되살리는 것이 자연스러움. 단, 기존 헤더 내용은 초기 프로토타입 remnant 이므로 거의 재작성된다.
5. **CMake 변경**
   - `add_library(planning_core STATIC ...)` 로 빼고 `target_link_libraries(global_planning planning_core)` 구조가 필요. Jetson 환경에서 빌드 증분 속도 개선 부수 효과.

---

## 9. 다음 액션 제안

- `/speckit.specify` 로 **"global\_planning.cpp 모듈화"** 요구사항 확정 (이 문서가 초안 역할).
- `/speckit.plan` 에서 Step 1–6 을 구체 CMake diff, 파일 diff 수준으로 분해.
- `/speckit.tasks` 로 Step 별로 **"수정 파일 + 회귀 검증 로그"** 체크리스트 생성.
- 구현 자체는 **Step 1(util/smoothing) → Step 3(patch) → Step 2(csv) → Step 4(graphml+astar) → Step 5(config) → Step 6(connector)** 순서가 위험-효과 비 측면에서 유리.
  - Step 3 를 Step 2 보다 먼저 넣는 이유: patch 는 입출력이 가장 명확하고, 분리 성공 시 Node 멤버가 극적으로 줄어 이후 단계 가독성이 좋아진다.

---

## 10. 참고

- 관련 기존 분석: [GLOBAL_PLANNING_ANALYSIS.md](GLOBAL_PLANNING_ANALYSIS.md), [patch_path_analysis.md](patch_path_analysis.md), [GLOBAL_PLANNING_PATCH_PATH_PUBLISH_REVIEW.md](GLOBAL_PLANNING_PATCH_PATH_PUBLISH_REVIEW.md)
- In-process patch 도입 근거: `lab_ws/Research & paln/0421_research/global_planning_inline_patch_plan.md`
