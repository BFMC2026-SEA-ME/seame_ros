# global_planning.cpp 구조 분석 및 개선 계획

---

## 1. 설계 의도 vs 현재 상태

### 원래 의도했던 설계 (주차 추가 이전)

```cpp
// 토픽이 강제로 분리됨 (같으면 throw)
path_pub_         → global_path_topic_   (= /global_path,  source)
control_path_pub_ → control_path_topic_  (= /control_path, 제어단용 최종 경로)

// patch path 통합 구독
enable_external_patch_path_ = true
external_patch_path_topic_  = "/planning/patch_path"
```

### 현재 코드의 상태

```cpp
TOPIC_NAME = "/global_path"  // source와 최종 경로가 같은 토픽
path_pub_  → /global_path    // control_path_pub_ 없음
// 2Hz 타이머로 stamp만 바꿔서 계속 재발행
// external_patch_path subscriber 없음
```

주차 모드 지원을 추가하면서 의도한 설계에서 벗어나 현재 상태가 됨.

---

## 2. 현재 코드의 문제점

### 문제 1: 190m 고정 경로를 2Hz로 계속 재발행

`global_planning.cpp:41`, `global_planning.cpp:2754`

```cpp
static const double PUBLISH_RATE_HZ = 2.0;
// on_timer() - 매 500ms: 내용이 바뀌지 않아도 stamp만 바꿔서 재발행
selected_path_.header.stamp = t;
for (auto& ps : selected_path_.poses) { ps.header.stamp = t; }
path_pub_->publish(selected_path_);
```

- RESAMPLE_DS = 0.03m, 190m → 약 6,333개 PoseStamped ≈ 500KB
- TRANSIENT_LOCAL QoS → 새 구독자는 join 시 자동 수신, 주기 재발행 불필요
- Jetson에서 불필요한 1MB/s DDS 직렬화

### 문제 2: obstacle_path_patcher 출력이 제어단에 미연결

`obstacle_path_patcher` → `/planning/patch_path`를 발행하지만  
`global_control_node`는 `/global_path`만 구독 → patch path는 어디에도 연결되지 않음.

### 문제 3: 레거시 lane change 코드 잔재

| 항목 | 이유 |
|------|------|
| `local_path_cache_`, `local_active_`, `local_path_valid_` | obstacle_patcher로 통합됨 |
| `lane_change_active_`, `pre_lane_change_mode_` | 더 이상 사용 안 함 |
| `on_local_path()` + `local_path_sub_` | 불필요 |
| `on_lane_change_started()`, `on_lane_return_completed()` | 불필요 |
| `set_active_path_from_local()` | 불필요 |
| `enable_lane_change_switch_` | config.yaml에서도 제거 |

---

## 3. 아키텍처 선택: Option A vs Option B vs Option C

### Option A: global_planning이 patch 통합 (원래 의도했던 설계)

```
CSV → global_planning → /global_path → obstacle_path_patcher → /planning/patch_path
                              ↑_____________________________________________↓
                        (global_planning이 다시 구독)
                              ↓
                        /control_path → global_control_node
```

**문제**: global_planning이 자신의 출력 `/global_path`에서 파생된 데이터를  
다시 구독하는 **순환 토폴로지**가 발생함.

데이터 피드백 루프는 아니지만(stability 문제는 없음), 노드 그래프에서  
`global_planning → patcher → global_planning`이라는 cycle이 존재함.

---

### Option B: global_control_node가 patch 선택

```
CSV → global_planning → /global_path ──────────────────────────► global_control_node
                              ↓                                         ↑
                   obstacle_path_patcher → /planning/patch_path ────────┘
                                          (fresh면 override, 아니면 /global_path)
```

global_planning은 단순히 `/global_path`만 발행.  
controller가 두 토픽을 구독하고 "fresh한 patch_path가 있으면 그걸 따른다"는 선택 로직을 가짐.

---

### Option C: 별도 path_selector 노드

```
global_planning → /global_path ──────► path_selector → /control_path → controller
obstacle_patcher → /planning/patch_path ────────┘
```

path_selector가 선택 전담. 가장 깔끔한 DAG.

**문제**: BFMC 환경에서 노드 하나를 추가하는 것은 Jetson 리소스, launch 복잡도, 디버깅 부담 모두 증가. 오버엔지니어링.

---

## 4. Option B에 대한 핵심 질문: "old local_path approach와 뭐가 달라?"

### 사용자의 정확한 지적

Option B에서 controller가 `/global_path`와 `/planning/patch_path` 두 토픽을 구독하고 스위칭한다면, **구조적으로 과거 `/local_path` 방식과 같은 패턴 아닌가?**

```
// 과거 방식
lane_change_node → /local_path → global_planning (선택) → /global_path → controller
                                  (local_active_ 상태 관리)

// Option B
obstacle_patcher → /planning/patch_path → global_control_node (선택) → 조향
global_planning → /global_path ──────────────────────────────────────┘
```

**패턴은 동일하다. 선택 로직이 global_planning에서 controller로 이동했을 뿐.**

---

### 그럼에도 불구하고 Option B가 다른 이유

#### 복잡도가 근본적으로 다름

**과거 /local_path 방식 (global_planning 내부):**

```cpp
// global_planning.cpp 에 필요했던 상태 관리
bool lane_change_active_{false};
bool local_active_{false};
bool local_path_valid_{false};
std::optional<PlanningMode> pre_lane_change_mode_;
bool enable_lane_change_switch_{false};
nav_msgs::msg::Path local_path_cache_;

// 이벤트 기반 상태 전이
void on_lane_change_started()  // 외부 트리거로 모드 전환
void on_lane_return_completed()  // 외부 트리거로 복귀
void set_active_path_from_local()  // 경로 교체 + 상태 갱신
```

3개의 subscriber, 복잡한 상태 머신, 외부 트리거 2개에 의존하는 구조.

**Option B (controller 내부):**

```cpp
// global_control_node.cpp 에 추가될 것
std::optional<nav_msgs::msg::Path> latest_patch_path_;
std::optional<rclcpp::Time>        latest_patch_path_stamp_;
double patch_path_timeout_s_{0.5};

// on_timer()에서
const nav_msgs::msg::Path* active_path = &latest_path_.value();
if (latest_patch_path_.has_value() && latest_patch_path_stamp_.has_value()) {
  const double age = (now - latest_patch_path_stamp_.value()).seconds();
  if (age >= 0.0 && age <= patch_path_timeout_s_) {
    active_path = &latest_patch_path_.value();
  }
}
```

**상태 머신 없음. 트리거 없음. 타임스탬프 비교만.**

#### 이 패턴은 이미 controller에 있다

`global_control_node.cpp`는 이미 같은 패턴으로 `longitudinal_cmd`를 처리:

```cpp
// global_control_node.cpp:1231~1240
if (latest_longitudinal_cmd_.has_value() && latest_longitudinal_cmd_stamp_.has_value()) {
  const double age = (now - latest_longitudinal_cmd_stamp_.value()).seconds();
  if (longitudinal_cmd_timeout_s_ <= 0.0 || (age >= 0.0 && age <= longitudinal_cmd_timeout_s_)) {
    // fresh하면 사용, 아니면 base_speed 사용
  }
}
```

**`latest_longitudinal_cmd_`가 fresh하면 사용, 아니면 기본값.**  
`latest_patch_path_`도 동일: fresh하면 사용, 아니면 `latest_path_` 사용.  
controller 입장에서는 기존 패턴의 자연스러운 확장.

#### 경로 재초기화 문제 비교

| | 과거 /local_path | Option B |
|---|---|---|
| 경로 교체 시 index 리셋 | global_planning 내부에서 직접 리셋 | controller의 `on_path()` / `on_patch_path()`에서 FNV-1a 체크 후 리셋 |
| 복귀 시 index 리셋 | `on_lane_return_completed()` + `set_active_path_global_trimmed_from_pose()` | patch timeout → `active_path`가 자동으로 `latest_path_`로 전환, 리셋 필요 |
| 복잡도 | 이벤트 기반 명시적 전환 | 타임스탬프 기반 자동 전환 |

**주의**: Option B에서 patch → global_path 복귀 시 인덱스 연속성을 어떻게 처리할지는 추가 설계 필요.  
(patch_path가 global_path와 같은 인덱스 기준을 공유하지 않으므로 전환 시 `last_nearest_idx_` 리셋이 발생할 수 있음)

---

### Option B와 과거 방식의 핵심 차이 요약

| 비교 항목 | 과거 /local_path (global_planning) | Option B (controller) |
|---|---|---|
| **선택 로직 위치** | global_planning (경로 관리자) | global_control_node (경로 추종자) |
| **선택 트리거** | 외부 이벤트 2개 (`lane_change_started`, `lane_return_completed`) | 타임스탬프 (자동 만료) |
| **상태 머신** | 있음 (5개 변수) | 없음 |
| **경로 성격** | 완전히 다른 루트 (다른 topology) | 같은 루트의 lateral shift (동일 topology) |
| **추가 subscriber** | 3개 (local_path, lane_start, lane_return) | 1개 (patch_path) |
| **기존 패턴 재사용** | 새 패턴 도입 | `longitudinal_cmd_timeout` 패턴 그대로 재사용 |

---

## 5. 선택: Option B 채택 근거

1. **Option A의 순환 토폴로지는 구조적 결함**: global_planning이 자신의 출력에서 파생된 데이터를 구독하는 것은 역할 경계가 모호한 설계
2. **Option B의 유사성은 패턴 재사용**: 상태 머신 없이 타임스탬프만으로 동작, controller에 이미 있는 `longitudinal_cmd_timeout` 패턴과 동일
3. **global_planning의 역할이 명확해짐**: CSV → 고정 루트 발행, 그 이상 하지 않음
4. **Option C(path_selector node)는 Jetson 환경에서 오버엔지니어링**

---

## 6. 최종 아키텍처

```
CSV
 └─► global_planning
       └─ /global_path  (TRANSIENT_LOCAL, 변경 시만 publish)
              ├─► obstacle_path_patcher
              │         └─► /planning/patch_path
              │               (활성: lateral shift)
              │               (비활성: 빈 path 또는 발행 안 함)
              │                     ↓
              └────────────► global_control_node
                              - latest_path_       ← /global_path
                              - latest_patch_path_ ← /planning/patch_path
                              │
                              on_timer():
                                if patch fresh → follow patch_path
                                else           → follow global_path
                                     ↓
                              ackermann_cmd
```

### 노드별 역할

| 노드 | 역할 |
|------|------|
| `global_planning` | CSV 로딩 → 고정 루트 `/global_path` 발행 (변경 시만) |
| `obstacle_path_patcher` | `/global_path` 기반 lateral shift → `/planning/patch_path` |
| `global_control_node` | `/global_path` 추종, fresh patch 있으면 patch_path 우선 추종 |

---

## 7. 구현 계획 (파일별)

### Step 1: global_planning.cpp — 레거시 제거

**제거 위치:**

| 라인 | 내용 |
|------|------|
| L41 | `PUBLISH_RATE_HZ` → 타이머 역할 주석만 변경 (retry 전용) |
| L42 | `TOPIC_NAME` 상수 → `DEFAULT_GLOBAL_PATH_TOPIC`으로 rename |
| L374~382 | `local_path_sub_`, `lane_change_started_sub_`, `lane_return_completed_sub_` 생성 제거 |
| L427~430 | `planning_mode == Local` 로그 제거 |
| L473~480 | `local mode topics`, `lane-change path switch` 로그 제거 |
| L560~575 | `load_config()` 내 local_path_topic, lane_change_*_topic, enable_lane_change_switch 로드 제거 |
| L1428~1430, L2066~2068 | `if (!local_active_) { set_active_path_from_global(); }` → 조건 제거 |
| L1733, L1870, L2279 | `local_active_ = false;` 3곳 제거 |
| L2389~2401 | `set_active_path_from_local()` 함수 전체 제거 |
| L2403~2430 | `on_local_path()` 함수 전체 제거 |
| L2432~2444 | `on_lane_change_started()` 함수 전체 제거 |
| L2446~2460 | `on_lane_return_completed()` 함수 전체 제거 |
| L2469, L2492 | `on_parking_mode_*` 내 `lane_change_active_ = false;` 제거 |
| L2824~2833 | 멤버 변수 8개 제거 (`local_path_cache_`, `local_edge_ids_`, `local_node_ids_`, `local_path_valid_`, `lane_change_active_`, `local_active_`, `pre_lane_change_mode_`, `enable_lane_change_switch_`) |
| L2872~2874 | 토픽 문자열 3개 제거 |
| L2911~2913 | subscriber 멤버 3개 제거 |

### Step 2: global_planning.cpp — 이벤트 기반 publish

**추가:**
```cpp
bool path_dirty_{true};  // 멤버 변수
```

**`set_active_path_from_global()` 끝에:**
```cpp
path_dirty_ = true;
```

**`combine_entry_path_with_default()` 끝에 (entry connector merge 완료 시):**
```cpp
path_dirty_ = true;
```

**`on_timer()` 변경:**
```diff
- // stamp refresh & publish (매 500ms)
- const rclcpp::Time t = now();
- selected_path_.header.stamp = t;
- for (auto& ps : selected_path_.poses) { ps.header.stamp = t; }
- path_pub_->publish(selected_path_);
- if (!selected_edge_ids_.empty() ...) edge_ids_pub_->publish(...);
- if (!selected_node_ids_.empty() ...) node_ids_pub_->publish(...);

+ if (path_dirty_) publish_if_dirty();
```

**`publish_if_dirty()` 함수 추가:**
```cpp
void publish_if_dirty()
{
  if (!path_dirty_ || selected_path_.poses.empty()) return;
  const rclcpp::Time t = now();
  selected_path_.header.stamp = t;
  for (auto& ps : selected_path_.poses) ps.header.stamp = t;
  path_pub_->publish(selected_path_);
  if (!selected_edge_ids_.empty() &&
      selected_edge_ids_.size() == selected_path_.poses.size()) {
    std_msgs::msg::Int32MultiArray msg;
    msg.data = selected_edge_ids_;
    edge_ids_pub_->publish(msg);
  }
  if (!selected_node_ids_.empty() &&
      selected_node_ids_.size() == selected_path_.poses.size()) {
    std_msgs::msg::Int32MultiArray msg;
    msg.data = selected_node_ids_;
    node_ids_pub_->publish(msg);
  }
  path_dirty_ = false;
}
```

### Step 3: global_control_node.cpp — patch_path 구독 추가

**추가할 멤버 변수** (`global_control_node.hpp`):
```cpp
std::string patch_path_topic_      = "/planning/patch_path";
double      patch_path_timeout_s_  = 0.5;
bool        patch_path_enable_     = true;

std::optional<nav_msgs::msg::Path> latest_patch_path_;
std::optional<rclcpp::Time>        latest_patch_path_stamp_;
int last_patch_nearest_idx_{0};
int last_patch_target_idx_{0};

rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr patch_path_sub_;
```

**생성자에 subscriber 추가** (`global_control_node.cpp`):
```cpp
if (patch_path_enable_) {
  patch_path_sub_ = create_subscription<nav_msgs::msg::Path>(
      patch_path_topic_,
      rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
      std::bind(&GlobalControlNode::on_patch_path, this, std::placeholders::_1));
}
```

**`on_patch_path()` 콜백 추가:**
```cpp
void on_patch_path(const nav_msgs::msg::Path::SharedPtr msg)
{
  if (!msg) return;
  if (msg->poses.size() < 2) {
    // 빈 path = patch 비활성화 신호
    latest_patch_path_.reset();
    latest_patch_path_stamp_.reset();
    return;
  }
  // 새 patch path인지 FNV-1a 체크 후 인덱스 리셋
  // (기존 on_path()와 동일한 패턴)
  latest_patch_path_ = *msg;
  latest_patch_path_stamp_ = this->now();
  last_patch_nearest_idx_ = 0;
  last_patch_target_idx_  = 0;
}
```

**`on_timer()` 내 path 선택 로직:**

현재 `on_timer()`에서 `latest_path_`를 사용하는 부분 (`global_control_node.cpp:828`):
```cpp
const auto & path = latest_path_.value();
```

이 부분을 아래로 교체:
```cpp
const nav_msgs::msg::Path* active_path_ptr = &latest_path_.value();
bool using_patch = false;

if (patch_path_enable_ &&
    latest_patch_path_.has_value() &&
    latest_patch_path_stamp_.has_value()) {
  const double age = (now - latest_patch_path_stamp_.value()).seconds();
  if (age >= 0.0 && age <= patch_path_timeout_s_) {
    active_path_ptr = &latest_patch_path_.value();
    using_patch = true;
  }
}

const auto & path = *active_path_ptr;
// last_nearest_idx_, last_target_idx_ 는 using_patch에 따라 분기
// (별도 인덱스 사용으로 전환 시 index jump 방지)
int & nearest_idx = using_patch ? last_patch_nearest_idx_ : last_nearest_idx_;
int & target_idx  = using_patch ? last_patch_target_idx_  : last_target_idx_;
```

**`LoadParam()`에 새 파라미터 추가:**
```cpp
if (node["patch_path_topic"])
  patch_path_topic_ = node["patch_path_topic"].as<std::string>();
if (node["patch_path_timeout_s"])
  patch_path_timeout_s_ = node["patch_path_timeout_s"].as<double>();
if (node["patch_path_enable"])
  patch_path_enable_ = node["patch_path_enable"].as<bool>();
```

### Step 4: config.yaml 변경

**제거:**
```yaml
planning_local_path_topic: "/local_path"
planning_lane_change_started_topic: "/lane_change_started"
planning_lane_return_completed_topic: "/lane_return_completed"
planning_enable_lane_change_switch: true
```

**추가 (planning 섹션 끝에):**
```yaml
# obstacle_path_patcher 출력 구독 설정 (global_control_node)
patch_path_topic: "/planning/patch_path"
patch_path_timeout_s: 0.5
patch_path_enable: true
```

**`path_topic` 변경 없음**: controller는 계속 `/global_path` 구독

---

## 8. 전환 시 인덱스 연속성 문제 (주의 사항)

`global_path` ↔ `patch_path` 전환 시 `last_nearest_idx_`가 다른 경로 기준으로 되어 있어 index jump가 발생할 수 있음.

**해결 방안**: 별도 인덱스 관리 (`last_patch_nearest_idx_`, `last_patch_target_idx_`)

- global_path 추종 중: `last_nearest_idx_` 사용
- patch_path 추종 중: `last_patch_nearest_idx_` 사용
- 전환 시 해당 인덱스를 0으로 리셋 (on_patch_path에서 처리)
- patch → global_path 복귀 시: `last_nearest_idx_`는 마지막 global_path 위치를 기억하고 있으므로 index jump 없음

---

## 9. 검증 방법 (실차 기준)

1. **정상 주행**:
   - `ros2 topic hz /global_path` → 최초 1회 발행 후 재발행 없음
   - `/planning/patch_path` 미수신 → controller가 `/global_path`를 추종

2. **장애물 감지 / patch 활성**:
   - `ros2 topic echo /planning/patch_path` → lateral shift 경로 수신
   - `patch_path_timeout_s` 이내에 controller가 patch_path 추종 시작

3. **patch timeout 테스트**:
   - patch 활성 상태에서 patcher kill
   - `patch_path_timeout_s_` (0.5s) 후 controller가 `/global_path`로 자동 복귀
   - 복귀 시 index continuity 확인 (튐 없음)

4. **빈 path 비활성화 신호**:
   - patcher가 빈 path 발행 → controller `latest_patch_path_` 해제 → global_path 복귀

5. **레거시 제거 확인**:
   - `/lane_change_started`, `/local_path` 토픽 미사용
   - `enable_lane_change_switch_` config 제거 후 경고 없음

---

## 10. 작업 순서

| 순서 | 작업 | 파일 | 난이도 |
|------|------|------|--------|
| 1 | 레거시 lane change 코드 제거 | `global_planning.cpp` | 낮음 |
| 2 | 2Hz 재발행 → 이벤트 기반 전환 | `global_planning.cpp` | 낮음 |
| 3 | patch_path subscriber + 선택 로직 | `global_control_node.cpp`, `.hpp` | 중간 |
| 4 | 별도 인덱스 관리 (전환 시 jump 방지) | `global_control_node.cpp` | 중간 |
| 5 | config.yaml 정리 | `config.yaml` | 낮음 |
| 6 | 주차 모드 검증 (patch 비활성 확인) | 실차 테스트 | - |
