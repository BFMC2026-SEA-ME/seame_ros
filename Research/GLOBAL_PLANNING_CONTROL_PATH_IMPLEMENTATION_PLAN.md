# Global Planning Control-Path 구현 방안

## 목적

이 문서는 [GLOBAL_PLANNING_DIRECTION_REVIEW.md](/home/dongmin/seame/seame_ros/Research/GLOBAL_PLANNING_DIRECTION_REVIEW.md:1)의 결론을, 현재 코드베이스와 [AGENTS.md](/home/dongmin/seame/seame_ros/AGENTS.md:1) 기준으로 실제 구현 가능한 보수적 방안으로 다시 정리한 것이다.

이번 문서에서 고정하는 목표는 아래 세 가지다.

1. `global_planning`이 `/planning/patch_path`를 구독한다.
2. `global_planning`이 `/control_path`를 publish한다.
3. `global_control_node`는 `/control_path`를 입력으로 받는다.

하지만 구현 방식은 "한 번에 구조를 갈아엎는 리팩토링"이 아니라, AGENTS 원칙에 맞춰 작은 patch를 단계적으로 쌓는 방식으로 제한한다.

---

## AGENTS 기준

[AGENTS.md](/home/dongmin/seame/seame_ros/AGENTS.md:1) 기준에서 이번 작업에 직접 영향을 주는 원칙은 아래다.

- Jetson 환경이라 연산량, 지연시간, 메모리를 항상 고려한다.
- 기존 topic, TF, launch 구조를 함부로 깨지 않는다.
- 큰 리팩토링보다 작은 patch를 우선한다.
- 기능 추가나 큰 수정 전에는 SpecKit 방식으로 요구사항, 계획, 작업 분해를 먼저 명확히 한다.
- path 진행 순서와 연속성을 중요하게 다룬다.
- 복잡한 알고리즘보다 복구 가능하고 디버깅 쉬운 구조를 선호한다.

이 원칙을 그대로 적용하면, 이번 구현의 핵심은 "`최종 구조는 control_path 기반으로 가되, 중간 단계에서는 기존 동작을 최대한 유지한 채 diff를 작게 가져간다`"가 된다.

---

## 최종 목표 구조

최종적으로 원하는 구조는 아래다.

```text
global_planning
  ├─ publish   /global_path        (reference/base path)
  ├─ subscribe /planning/patch_path
  └─ publish   /control_path       (selected path)

obstacle_path_patcher   [sim.launch.py]
  ├─ subscribe /global_path
  └─ publish   /planning/patch_path

global_control_node
  └─ subscribe /control_path
```

핵심 의미는 아래다.

- `/global_path`는 patcher 기준 path로 유지한다.
- `/control_path`는 controller가 실제로 따라가는 최종 path다.
- patch arbitration은 planner 쪽에서 끝낸다.
- controller는 patch semantics를 몰라도 된다.

이 자체는 이전 문서와 동일하지만, 구현 접근은 더 보수적으로 가져간다.

---

## 현재 사실 확인

### 1. 현재 planner/control launch는 `/global_path` 직접 연결이다

[launch/global_follow.launch.py](/home/dongmin/seame/seame_ros/launch/global_follow.launch.py:114) 와 [launch/bfmc_global_follow.launch.py](/home/dongmin/seame/seame_ros/launch/bfmc_global_follow.launch.py:115) 모두 현재는 controller 입력을 `/global_path`로 고정한다.

근거:

- [global_follow.launch.py](/home/dongmin/seame/seame_ros/launch/global_follow.launch.py:142)
- [bfmc_global_follow.launch.py](/home/dongmin/seame/seame_ros/launch/bfmc_global_follow.launch.py:142)

### 2. 외부 patcher는 `sim.launch.py`에서 올라온다

외부 `obstacle_path_patcher`는 `seame_ros` 내부가 아니라 [sim.launch.py](/home/dongmin/seame/lab_ws/src/perception_2/launch/sim.launch.py:37) 에서 실행된다.

근거:

- [sim.launch.py](/home/dongmin/seame/lab_ws/src/perception_2/launch/sim.launch.py:98)
- [sim.launch.py](/home/dongmin/seame/lab_ws/src/perception_2/launch/sim.launch.py:150)

### 3. 외부 patcher 토픽 계약은 이미 적절하다

외부 patcher는 이미 아래 계약을 쓴다.

- `base_path_topic: /global_path`
- `patch_path_topic: /planning/patch_path`

근거:

- [obstacle_path_patcher.yaml](/home/dongmin/seame/lab_ws/src/planning_2/config/obstacle_path_patcher.yaml:1)
- [obstacle_path_patcher.py](/home/dongmin/seame/lab_ws/src/planning_2/scripts/obstacle_path_patcher.py:61)

즉 외부 patcher 코드를 먼저 건드릴 이유는 없다. `seame_ros` 내부 planner/control 배선만 정리하면 된다.

### 4. 현재 planner는 `/global_path`만 publish한다

현재 planner는 `path_pub_` 하나만 만들고 `/global_path`만 publish한다.

근거:

- [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:42)
- [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:352)
- [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:2762)

### 5. 현재 controller는 path follower 하나로 유지되어 있다

현재 `global_control_node`는 path subscriber 하나만 두고 그 path를 pure pursuit 기준으로 추종한다.

근거:

- [global_control_node.hpp](/home/dongmin/seame/seame_ros/src/control/include/control/global_control_node.hpp:154)
- [global_control_node.cpp](/home/dongmin/seame/seame_ros/src/control/src/global_control_node.cpp:70)
- [global_control_node.cpp](/home/dongmin/seame/seame_ros/src/control/src/global_control_node.cpp:117)

이 구조는 유지하는 것이 맞다. 바꿀 것은 input topic뿐이다.

---

## 이번 구현에서 하지 말아야 할 것

AGENTS 기준으로 보면 아래는 첫 단계에서 하지 않는 것이 맞다.

- 별도 `path_selector` 노드 추가
- `sim.launch.py` 구조 변경
- `obstacle_path_patcher.py` 로직 변경
- controller 안에 `/planning/patch_path` subscriber 추가
- planner 안의 local/lane-change 레거시를 이번 patch에서 즉시 제거
- planner timer/주기 publish 최적화를 이번 patch에서 먼저 건드리기
- config 전체 키 이름을 한 번에 갈아엎기
- `path_pub_` 같은 기존 멤버 이름을 대거 rename해서 diff 키우기

이유는 단순하다.

- 지금 필요한 건 최종 토픽 계약을 만드는 것
- 성능 최적화나 레거시 청소는 그 다음 단계
- 주행이 바뀌는 축과 cleanup 축을 한 번에 묶으면 root cause가 흐려진다

---

## 권장 접근: 보수적 4단계

이번 구현은 아래 4단계로 가는 것이 AGENTS 기준에 가장 맞다.

## 1단계. planner가 `/control_path`를 "현재 `/global_path`와 동일하게" 추가 publish

이 단계의 목표는 동작 변화 없이 새 토픽만 만드는 것이다.

- `global_planning`에 `control_path_pub_` 추가
- 아직 `/planning/patch_path`는 붙이지 않음
- 현재 planner가 `/global_path`에 내보내는 path와 동일한 내용을 `/control_path`에도 같이 publish
- controller는 아직 `/global_path` 사용

이 단계가 중요한 이유:

- `/control_path` 토픽과 RViz/debug 환경을 먼저 안정화할 수 있다
- 문제 발생 시 patch arbitration이 아니라 단순 publisher 추가 문제로 범위를 좁힐 수 있다

## 2단계. 두 `global_follow` launch에서 controller 입력을 `/control_path`로 전환

이 단계의 목표는 controller 입력만 바꾸되, 실제 geometry는 그대로 유지하는 것이다.

- [global_follow.launch.py](/home/dongmin/seame/seame_ros/launch/global_follow.launch.py:142) 의 `path_topic`을 `/control_path`로 변경
- [bfmc_global_follow.launch.py](/home/dongmin/seame/seame_ros/launch/bfmc_global_follow.launch.py:142) 도 동일 변경
- controller 코드 로직은 그대로 유지

이 단계가 중요한 이유:

- behavior는 그대로인데 topic contract만 바뀐다
- launch wiring과 late join 이슈를 이 시점에 먼저 검증할 수 있다

## 3단계. planner에 `/planning/patch_path` subscriber와 arbitration 추가

이 단계에서 처음으로 실제 기능 변화가 들어간다.

- `global_planning`이 `/planning/patch_path` 구독
- `/global_path`는 계속 base/reference로 유지
- `/control_path`만 patch_path 또는 base_path 중 하나를 선택해서 publish

이 단계의 핵심은 아래다.

- patcher는 그대로 `/global_path` 기준으로 동작
- controller는 그대로 `/control_path`만 추종
- selection 책임만 planner 안에 추가

## 4단계. 안정화 후에만 cleanup

이 단계는 첫 구현 범위에서 제외한다.

- planner 주기 publish 최적화
- QoS 재정비
- local/lane-change 레거시 제거
- config 키 정리

즉 첫 목표는 "최종 구조의 토픽 계약을 만든다"이지 "코드를 예쁘게 정리한다"가 아니다.

---

## SpecKit 기준으로 먼저 정리해야 할 것

AGENTS에 맞추면 코드를 바로 고치기 전에 최소한 아래 수준의 `spec / plan / tasks`가 먼저 있어야 한다.

### Specify

요구사항은 아래 4줄이면 충분하다.

1. planner는 `/global_path`를 base/reference path로 계속 publish한다.
2. planner는 `/planning/patch_path`를 받아 `/control_path`를 publish할 수 있어야 한다.
3. controller는 `/control_path`만 받아야 한다.
4. `sim.launch.py` 쪽 external patcher는 수정 없이 계속 `/global_path -> /planning/patch_path` 계약을 유지해야 한다.

### Plan

계획은 아래 4단계로 고정한다.

1. `control_path` mirror publish
2. controller launch 입력 전환
3. planner arbitration 추가
4. 안정화 후 cleanup

### Tasks

작업 분해는 아래처럼 작게 나누는 것이 좋다.

1. planner에 `control_path` publisher 추가
2. launch 2개에서 controller input topic만 변경
3. planner patch subscriber 추가
4. planner에서 `control_path` 선택 로직 추가
5. RViz/ros2 topic 기준 검증
6. 이후 cleanup 분리

---

## 파일별 구현안

## 1. `planning/src/global_planning.cpp`

이 파일이 핵심이다. 다만 첫 patch에서 diff를 작게 가져가야 한다.

### 1-1. 첫 patch에서 권장하는 최소 변경

현재:

- `TOPIC_NAME = "/global_path"` [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:42)
- `path_pub_` 하나만 존재 [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:2903)

보수안:

- 기존 `path_pub_`는 그대로 유지한다
- `control_path_pub_`만 새로 추가한다
- 첫 patch에서는 이름 변경이나 멤버 대량 rename을 하지 않는다

권장 추가 멤버:

```cpp
std::string control_path_topic_{"/control_path"};
rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr control_path_pub_;
```

이렇게 하면 기존 `/global_path` publish 경로를 거의 건드리지 않고 새 output만 추가할 수 있다.

### 1-2. 첫 patch에서 publish 동작

첫 patch에서는 아래처럼 동작시키는 것이 가장 안전하다.

- `/global_path`에는 현재와 동일한 `selected_path_`를 publish
- `/control_path`에도 동일한 `selected_path_`를 publish

즉 첫 patch에서는 arbitration을 아직 넣지 않는다.

이 방식이 좋은 이유:

- planner 동작은 그대로다
- controller 전환 전에 `/control_path`를 바로 관찰할 수 있다
- RViz에서 `/global_path`와 `/control_path`가 완전히 같은지 확인할 수 있다

### 1-3. planner parameter 추가는 launch override 중심으로

공용 config 파일을 바로 크게 바꾸지 말고, 우선 planner constructor에서 아래 ROS param만 추가하는 것이 좋다.

```cpp
control_path_topic_ =
  declare_parameter("planning_control_path_topic", control_path_topic_);
```

이유:

- `config.yaml` / `config_bfmc.yaml`는 planner/control이 같이 읽는 파일이다
- shared yaml 변경은 ripple effect가 크다
- launch param override로 먼저 검증하는 편이 안전하다

### 1-4. 3단계에서 patch subscriber 추가

`/control_path` mirror가 안정화된 다음에만 아래를 추가한다.

권장 추가 멤버:

```cpp
std::string patch_path_topic_{"/planning/patch_path"};
bool enable_external_patch_path_{true};
double patch_path_timeout_s_{0.8};
rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr patch_path_sub_;
std::optional<nav_msgs::msg::Path> latest_patch_path_;
rclcpp::Time latest_patch_received_stamp_{0, 0, RCL_ROS_TIME};
bool latest_patch_received_valid_{false};
bool patch_empty_{true};
```

권장 callback:

```cpp
void on_patch_path(const nav_msgs::msg::Path::SharedPtr msg)
```

권장 해석:

- `poses.size() >= 2` 이면 active patch
- `poses.size() == 0` 이면 inactive signal
- timeout 초과면 stale

여기서 stop path는 별도 타입 구분 없이 non-empty patch로 취급한다.

### 1-5. arbitration은 `/control_path`에만 적용

이 구현에서 가장 중요한 규칙이다.

- `/global_path`는 절대 patch 결과로 덮어쓰지 않는다
- `/control_path`만 selected output이 된다

권장 선택 함수:

```cpp
const nav_msgs::msg::Path& choose_control_path(const rclcpp::Time& now) const;
```

권장 로직:

```cpp
if (!enable_external_patch_path_) return selected_path_;
if (!latest_patch_received_valid_) return selected_path_;
if (patch_empty_) return selected_path_;
if ((now - latest_patch_received_stamp_).seconds() > patch_path_timeout_s_) {
  return selected_path_;
}
return latest_patch_path_.value();
```

여기서 `selected_path_`는 기존 planner가 계산하던 path 그대로 유지한다.

즉 첫 구현에서 굳이 `cached_path_`와 `selected_path_`의 의미를 재정의하지 않는다. 그건 cleanup 단계에서 따로 정리하는 편이 안전하다.

### 1-6. planner timer는 당장 최적화하지 않는다

현재 planner는 timer에서 stamp refresh 후 publish한다. [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:2754)

AGENTS 기준으로는 이걸 첫 patch에서 손대지 않는 것이 맞다.

이유:

- 이번 작업의 핵심 리스크는 토픽 계약 변경
- publish cadence 최적화는 별도 리스크
- 둘을 같이 바꾸면 launch/QoS/path-selection 중 어디서 문제가 났는지 분리하기 어렵다

따라서 1차 구현에서는 `/control_path`도 기존과 같은 cadence로 publish해도 된다.

### 1-7. local/lane-change 레거시는 첫 patch에서 제거하지 않는다

현재 planner에는 아래 레거시가 남아 있다.

- `local_path_sub_`
- `lane_change_started_sub_`
- `lane_return_completed_sub_`
- `lane_change_active_`
- `local_active_`
- `pre_lane_change_mode_`

근거:

- [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:374)
- [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:2432)
- [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:2824)

이건 별도 cleanup patch로 분리하는 게 맞다.

이유:

- 지금 필요한 기능은 `patch_path -> control_path`
- legacy 삭제는 기능 변경이 아니라 정리 작업
- 두 작업을 섞으면 rollback이 어려워진다

---

## 2. `control/include/control/global_control_node.hpp`

보수안 기준으로 첫 patch에서는 이 파일을 안 건드리는 것이 가능하다.

현재 기본값은 `/global_path`다. [global_control_node.hpp](/home/dongmin/seame/seame_ros/src/control/include/control/global_control_node.hpp:154)

하지만 현재 launch가 이미 `path_topic`을 override하고 있으므로, 첫 단계에서는 default를 바꾸지 않고 launch만 바꿔도 된다.

이 접근이 좋은 이유:

- 다른 launch나 단독 실행 시 fallback 동작을 유지할 수 있다
- controller 코드 diff를 줄일 수 있다

권장:

- 1차 구현: header untouched
- 2차 cleanup: default를 `/control_path`로 변경 검토

---

## 3. `control/src/global_control_node.cpp`

### 3-1. 첫 구현에서는 path logic를 건드리지 않는다

현재 controller는 `path_topic_` subscriber 하나만 쓴다. [global_control_node.cpp](/home/dongmin/seame/seame_ros/src/control/src/global_control_node.cpp:70)

AGENTS 기준으로는 이 구조를 그대로 유지하는 것이 맞다.

즉 첫 구현에서 하지 않는 것:

- `/planning/patch_path` subscriber 추가
- patch timeout 로직 추가
- source path / control path 상태 추가
- path arbitration 상태 기계 추가

controller는 launch에서 `/control_path`를 받기만 하면 된다.

### 3-2. QoS 변경도 첫 patch에서는 보류 가능

현재 path subscriber QoS는 `KeepLast(1).best_effort()`다. [global_control_node.cpp](/home/dongmin/seame/seame_ros/src/control/src/global_control_node.cpp:65)

이건 장기적으로는 `transient_local().reliable()` 정리가 필요할 수 있다. 하지만 첫 patch에서 바로 바꾸는 것은 권장하지 않는다.

이유:

- launch input topic 전환과 QoS 변경을 동시에 하면 원인 분리가 어려워진다
- 현재 planner가 주기 publish를 계속 하기 때문에 우선 기능 검증은 가능하다

권장 순서:

1. 먼저 `/control_path`로 주행 검증
2. 이후 late join/startup 이슈가 보이면 QoS 정리

즉 QoS는 2차 안정화 패치로 분리한다.

---

## 4. `launch/global_follow.launch.py`

이 파일은 첫 번째 실제 전환 포인트다.

현재:

```python
"path_topic": "/global_path",
```

근거:

- [global_follow.launch.py](/home/dongmin/seame/seame_ros/launch/global_follow.launch.py:149)

권장 1차 변경:

```python
"path_topic": "/control_path",
```

planner 쪽에는 새 param을 launch override로 넣는다.

```python
"planning_control_path_topic": "/control_path",
```

3단계에서 patch subscriber를 붙일 때는 아래도 launch에 넣는다.

```python
"planning_patch_path_topic": "/planning/patch_path",
"planning_enable_external_patch_path": True,
"planning_patch_path_timeout_s": 0.8,
```

중요:

- 첫 patch에서는 `config.yaml`을 크게 바꾸기보다 launch override로 먼저 붙인다
- launch에서만 바꾸면 rollback이 쉽다

---

## 5. `launch/bfmc_global_follow.launch.py`

원칙은 `global_follow.launch.py`와 동일하다.

현재:

```python
"path_topic": "/global_path",
```

근거:

- [bfmc_global_follow.launch.py](/home/dongmin/seame/seame_ros/launch/bfmc_global_follow.launch.py:149)

권장 변경:

```python
"path_topic": "/control_path",
```

planner param override도 같이 넣는다.

이 파일이 BFMC 주행 핵심 launch라면, 실제 검증은 이 launch 기준으로 먼저 하는 것이 맞다.

---

## 6. `src/Params/config.yaml` / `src/Params/config_bfmc.yaml`

AGENTS 기준 보수안에서는 첫 patch에서 이 shared config를 크게 바꾸지 않는 것이 좋다.

현재 둘 다 `path_topic: "/global_path"`를 가진다.

근거:

- [config.yaml](/home/dongmin/seame/seame_ros/src/Params/config.yaml:179)
- [config_bfmc.yaml](/home/dongmin/seame/seame_ros/src/Params/config_bfmc.yaml:177)

권장:

- 1차 구현에서는 config untouched
- launch override로만 `/control_path` 적용
- 안정화 후 shared config 기본값을 `/control_path`로 바꿀지 판단

이 방식이 안전한 이유:

- shared yaml은 planner/control이 같이 읽는다
- 지금은 주행 launch 두 개만 확실히 바꾸면 된다

즉 이번 작업의 first-class source of truth는 config가 아니라 launch다.

---

## 7. `perception_2/launch/sim.launch.py`

이 파일은 external patch producer launch라는 점만 정확히 알고 있으면 된다.

현재:

- `planning_2/obstacle_path_patcher.py` 실행 [sim.launch.py](/home/dongmin/seame/lab_ws/src/perception_2/launch/sim.launch.py:98)
- patcher param file 주입 [sim.launch.py](/home/dongmin/seame/lab_ws/src/perception_2/launch/sim.launch.py:67)

보수안 기준 결론:

- 이 파일은 첫 patch에서 수정하지 않는다
- 단, 운영 문서에는 "이 launch가 `/planning/patch_path` producer"라는 사실을 명시한다

필요한 조건:

- `global_follow` 또는 `bfmc_global_follow`와 같은 ROS graph 위에서 같이 실행
- 같은 `use_sim_time` 정책 유지
- planner가 `/global_path`를 계속 내보내야 patcher가 정상 동작

즉 이 launch는 dependency 문서화 대상이지, 첫 patch 수정 대상이 아니다.

---

## 권장 작업 순서

## Patch A. `control_path` mirror publish만 추가

범위:

- `global_planning.cpp`

작업:

1. `control_path_pub_` 추가
2. `/control_path` topic param 추가
3. 현재 `/global_path`와 동일 내용을 `/control_path`에도 publish

검증:

- RViz 또는 `ros2 topic echo`로 `/global_path` == `/control_path` 확인
- 기존 controller는 `/global_path`로 주행하므로 주행 behavior 변화 없음

## Patch B. launch 2개에서 controller input만 `/control_path`로 변경

범위:

- `launch/global_follow.launch.py`
- `launch/bfmc_global_follow.launch.py`

작업:

1. control node `path_topic`을 `/control_path`로 변경
2. planner node에 `planning_control_path_topic` override 추가

검증:

- 주행 behavior가 이전과 동일해야 함
- `/control_path` 구독으로도 control index continuity가 깨지지 않아야 함

## Patch C. planner에 patch subscriber와 arbitration 추가

범위:

- `global_planning.cpp`

작업:

1. `/planning/patch_path` subscriber 추가
2. patch cache + timeout state 추가
3. `/control_path`만 patch 또는 base 중 선택해서 publish
4. `/global_path` publish는 그대로 유지

검증:

- patch active 시 `/control_path`만 바뀌고 `/global_path`는 유지
- patch empty 시 `/control_path`가 원래 path로 복귀
- stop path도 `/control_path`로 그대로 반영

## Patch D. 안정화 후 정리

범위:

- QoS
- periodic republish 최적화
- legacy lane-change 제거
- shared config 정리

이 patch는 first implementation 범위 밖이다.

---

## 테스트 시나리오

### 1. patcher 없이 기본 주행

- `global_follow` 또는 `bfmc_global_follow`만 실행
- `/global_path`와 `/control_path`가 동일해야 함
- controller가 `/control_path`로 정상 주행해야 함

### 2. `sim.launch.py` 늦게 시작

- 먼저 `global_follow` 실행
- 이후 `sim.launch.py` 실행
- patcher가 `/global_path`를 받아 `/planning/patch_path` 생성
- planner가 `/control_path`만 바꿔야 함

### 3. active patch

- obstacle 생성
- `/planning/patch_path` non-empty
- `/global_path` 유지
- `/control_path`만 patch geometry로 변경

### 4. stop path

- zone 밖 장애물 상황
- patcher가 short stop path publish
- planner가 이를 `/control_path`로 전달
- controller가 path 끝점 기준으로 정지

관련 정지 로직:

- [global_control_node.cpp](/home/dongmin/seame/seame_ros/src/control/src/global_control_node.cpp:1381)

### 5. inactive 복귀

- patcher가 empty path publish
- planner가 `/control_path`를 base path로 복귀
- controller가 다시 정상 추종

### 6. rollback 가능성 확인

이 구조의 장점은 launch override만 되돌리면 controller를 다시 `/global_path`로 쉽게 되돌릴 수 있다는 점이다.

AGENTS 기준으로 이 rollback 경로가 확보돼 있어야 한다.

---

## 최종 권고

AGENTS 기준으로 이번 요구사항을 구현하려면, "최종 구조는 맞지만 구현은 보수적으로" 가 정답이다.

정확히는 아래처럼 가는 것이 가장 안전하다.

1. `global_planning`에 `/control_path` mirror publish를 먼저 추가한다.
2. controller는 launch에서만 `/control_path`로 전환한다.
3. 그 다음에만 planner 안에 `/planning/patch_path` arbitration을 넣는다.
4. `sim.launch.py`와 외부 patcher는 첫 patch에서 수정하지 않는다.
5. QoS 최적화, timer 최적화, legacy 제거는 후속 patch로 분리한다.

즉 사용자 요구사항 자체는 그대로 유지한다.

- planner가 patch_path를 받는다
- planner가 control_path를 publish한다
- controller가 control_path를 받는다

다만 구현 순서는 반드시 "작은 patch -> 주행 검증 -> 다음 patch"로 가는 것이 맞다.

