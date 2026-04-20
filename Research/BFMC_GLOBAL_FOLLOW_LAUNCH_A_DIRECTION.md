# BFMC Global Follow Launch 변경 분석

## 목적

이 문서는 빠른 안정화를 목표로 `A` 방향을 채택할 때, 현재 [`bfmc_global_follow.launch.py`](/home/dongmin/seame/seame_ros/launch/bfmc_global_follow.launch.py) 를 어떻게 바꾸는 것이 맞는지 정리한 문서다.

여기서 말하는 `A` 방향은 다음을 뜻한다.

- planner가 source path와 selected path를 둘 다 책임진다
- `/global_path`는 reference/source path
- `/control_path`는 최종 추종 path
- controller는 `/control_path` 하나만 구독한다
- `patch_path` freshness 선택은 planner에서 한다
- lane-change 레거시 상태 머신은 제거 대상으로 본다

이 문서는 실제 launch 계약, 현재 config 주입 방식, 하위 호환성, 단계별 rollout까지 포함해서 정리한다.

---

## 현재 launch 구조 요약

현재 `bfmc_global_follow.launch.py`는 다음 노드를 띄운다.

- `bfmc_map_making.py`
- `ipm_lane_detection_cpp`
- `lane_pf_localizer`
- `global_planning`
- `global_control_node`
- `rviz2`

핵심은 planner와 controller가 같은 `config_bfmc.yaml`을 읽지만, launch가 일부 ROS param을 직접 override하고 있다는 점이다.

특히 중요한 부분은 아래다.

- planner는 `config_file`, `planning_mode`, `publish_map_odom_tf` 등을 launch에서 받음
- controller는 `pose_topic`과 `path_topic`을 launch에서 직접 덮어씀
- 현재 controller `path_topic`은 launch에서 강제로 `/global_path`

즉, config를 고쳐도 launch override가 있으면 launch 값이 우선한다.

이 점 때문에 `A` 방향으로 갈 때는 config만 바꾸면 안 되고, launch도 같이 바꿔야 한다.

---

## 현재 launch에서 문제되는 지점

### 1. controller가 `/global_path`를 직접 구독하도록 고정되어 있다

현재 launch의 핵심 문제는 이 한 줄이다.

```python
"path_topic": "/global_path",
```

이 값 때문에 planner가 `/control_path`를 추가로 발행하더라도 controller는 절대 그 토픽을 보지 않는다.

즉, `A` 방향으로 가려면 가장 먼저 이 연결을 바꿔야 한다.

### 2. planner 쪽 dual-topic 계약이 launch에 드러나 있지 않다

현재 launch는 planner에 다음을 넘기지 않는다.

- `planning_global_path_topic`
- `planning_control_path_topic`
- `planning_enable_external_patch_path`
- `planning_external_patch_path_topic`

즉, planner의 topic 계약이 launch에서 보이지 않는다.

빠른 안정화 관점에서는 이 계약을 launch에 명시하는 것이 좋다. 이유는 다음과 같다.

- 어떤 토픽이 source이고 어떤 토픽이 selected인지 launch에서 바로 보인다
- 실험 중 config 파일이 바뀌어도 launch 기본 계약은 유지된다
- 디버깅 시 launch만 봐도 wiring이 파악된다

### 3. 현재 launch에는 patcher 노드가 없다

현재 `bfmc_global_follow.launch.py`는 `/planning/patch_path`를 발행하는 노드를 띄우지 않는다.

이 말은 곧 다음 두 가지를 뜻한다.

- `A` 방향의 최소 안정화는 patcher 없이도 먼저 할 수 있다
- patch integration은 별도 단계로 넣는 것이 안전하다

따라서 launch 변경도 2단계로 보는 것이 맞다.

1. `/global_path` + `/control_path` 분리 복원
2. external patch path wiring 추가

### 4. `/global_path`는 다른 소비자도 볼 수 있다

현재 repo 기준으로 `/global_path`는 controller 전용 토픽이 아니다.

- `lane_pf_localizer` 설정이 `/global_path`를 참조 가능함
- parking orchestrator 계열도 `/global_path`를 참조함

즉, `A` 방향으로 갈 때 `/global_path`를 없애면 안 된다.

올바른 방향은 다음이다.

- `/global_path`는 유지
- controller만 `/control_path`로 이동
- 기존 `/global_path` 소비자는 그대로 둔다

---

## 빠른 안정화 기준의 권장 launch 방향

### 핵심 결론

빠른 안정화를 위해서는 launch를 다음 계약으로 바꾸는 것이 가장 안전하다.

```text
global_planning
  publish /global_path
  publish /control_path
  subscribe /planning/patch_path   (선택적)

global_control_node
  subscribe /control_path

기타 노드
  기존대로 /global_path 사용 가능
```

이 구조의 장점은 다음과 같다.

- controller 변경 폭이 작다
- launch wiring이 명확하다
- `/global_path` 사용자와의 호환성이 유지된다
- patcher가 아직 없어도 먼저 안정화 가능하다

---

## 변경안을 2단계로 나눠야 하는 이유

### 단계 1: 즉시 안정화

목표:

- planner와 controller의 역할을 분리
- `/global_path`와 `/control_path`를 복원
- patcher가 없어도 시스템이 정상 동작

이 단계에서는 external patch 기능을 꺼도 된다.

즉,

- planner는 `/global_path`와 `/control_path`를 둘 다 발행
- controller는 `/control_path`만 구독
- planner는 patch input이 없어도 `/control_path == /global_path` 상태로 정상 운용

### 단계 2: patch integration

목표:

- `/planning/patch_path`를 planner에 연결
- patch가 fresh할 때만 `/control_path`를 patch 기반으로 바꿔 발행

이 단계는 patcher node 또는 외부 patch publisher가 확보된 뒤 넣는 것이 맞다.

---

## launch에서 실제로 바뀌어야 하는 항목

## 1. planner topic 계약을 launch에 명시

현재 launch는 planner에 topic 계약을 거의 넘기지 않는다.

`A` 방향에서는 아래 네 개를 명시하는 것이 좋다.

```python
"planning_global_path_topic": "/global_path",
"planning_control_path_topic": "/control_path",
"planning_enable_external_patch_path": false,
"planning_external_patch_path_topic": "/planning/patch_path",
```

의미는 다음과 같다.

- `/global_path`는 reference path
- `/control_path`는 selected path
- 빠른 안정화 1단계에서는 external patch를 끄고 시작
- patch topic 이름은 미리 계약만 잡아 둠

왜 launch에 명시하나:

- `config_bfmc.yaml`에 아직 해당 key가 없어도 launch만으로 wiring을 고정 가능
- BFMC launch만 별도 실험해도 계약이 흔들리지 않음

## 2. controller `path_topic`을 `/control_path`로 변경

현재는 아래처럼 되어 있다.

```python
"path_topic": "/global_path",
```

이걸 아래로 바꿔야 한다.

```python
"path_topic": "/control_path",
```

이 한 줄이 `A` 방향 launch 변경의 핵심이다.

이유:

- controller는 더 이상 arbitration을 몰라야 한다
- planner가 이미 선택한 결과만 추종해야 한다
- 나중에 patcher가 붙어도 controller launch는 다시 바뀌지 않는다

## 3. planning_mode 인자 설명을 정리

현재 launch argument 설명은 다음이다.

```python
description="Planning mode: default | click_node | local"
```

빠른 안정화 방향에서 lane-change 레거시를 제거할 계획이라면, 이 설명은 eventually 틀리게 된다.

그래서 launch 문서상으로는 다음 둘 중 하나를 택해야 한다.

### 보수적 방식

코드 제거 전까지는 설명 유지

장점:

- 현재 실행 가능한 모드와 문구가 일치

단점:

- 향후 방향성과는 안 맞음

### 정리 방식

설명을 다음처럼 바꾼다.

```python
description="Planning mode: default | click_node (local is legacy and will be removed)"
```

빠른 안정화 문맥에서는 이쪽이 더 낫다.

## 4. optional patch args를 launch에 미리 추가

현재 launch에는 external patch enable/topic을 조절하는 launch arg가 없다.

빠른 안정화를 위해서는 기본은 꺼 두되, 나중에 patch integration할 수 있게 arg를 미리 두는 것이 좋다.

추천 인자:

```python
DeclareLaunchArgument(
    "planning_enable_external_patch_path",
    default_value="false",
    description="Enable planner-side external patch path selection",
)

DeclareLaunchArgument(
    "planning_external_patch_path_topic",
    default_value="/planning/patch_path",
    description="External patch path topic for planner-side selection",
)
```

이렇게 해두면 단계 1과 단계 2 사이를 launch argument만으로 넘길 수 있다.

---

## launch 코드 기준 추천 수정안

### 현재 planner node

현재 planner node는 topic contract를 거의 모르고 뜬다.

### 추천 planner node 형태

```python
planning_node = Node(
    package="planning",
    executable="global_planning",
    name="global_planning_node",
    output="screen",
    parameters=[{
        "use_sim_time": use_sim_time,
        "config_file": config_path,
        "use_gps": LaunchConfiguration("use_gps"),
        "planning_manual_start_enabled": manual_start_enabled,
        "planning_manual_start_x": manual_start_x,
        "planning_manual_start_y": manual_start_y,
        "publish_map_odom_tf": LaunchConfiguration("use_map_odom"),
        "map_odom_x_offset": LaunchConfiguration("map_odom_x"),
        "map_odom_y_offset": LaunchConfiguration("map_odom_y"),
        "map_odom_yaw_offset": LaunchConfiguration("map_odom_yaw"),
        "map_odom_use_path_yaw": LaunchConfiguration("map_odom_use_path_yaw"),
        "planning_mode": LaunchConfiguration("planning_mode"),
        "publish_start_goal_markers": use_rviz,
        "planning_global_path_topic": "/global_path",
        "planning_control_path_topic": "/control_path",
        "planning_enable_external_patch_path":
            LaunchConfiguration("planning_enable_external_patch_path"),
        "planning_external_patch_path_topic":
            LaunchConfiguration("planning_external_patch_path_topic"),
    }],
)
```

### 현재 control node

현재는 아래와 같다.

```python
"pose_topic": "/global_pose",
"path_topic": "/global_path",
```

### 추천 control node 형태

```python
control_node = Node(
    package="control",
    executable="global_control_node",
    name="global_control_node",
    output="screen",
    parameters=[{
        "use_sim_time": use_sim_time,
        "config_file": config_path,
        "pose_topic": "/global_pose",
        "path_topic": "/control_path",
        "planning_mode": LaunchConfiguration("planning_mode"),
        "publish_markers": use_rviz,
        "control_debug_logs": LaunchConfiguration("control_debug_logs"),
    }],
)
```

이렇게 하면 controller는 항상 selected path만 보게 된다.

---

## config_bfmc.yaml 관점에서 같이 바뀌어야 하는 것

launch만 바꿔도 돌아가게 만들 수는 있지만, 장기적으로는 `config_bfmc.yaml`도 정리하는 것이 맞다.

### 추가 권장 항목

```yaml
planning_global_path_topic: "/global_path"
planning_control_path_topic: "/control_path"
planning_enable_external_patch_path: false
planning_external_patch_path_topic: "/planning/patch_path"
path_topic: "/control_path"
```

단, 여기서 주의할 점:

- 현재 launch가 `path_topic`을 직접 override하므로, launch를 먼저 고쳐야 config 값이 의미를 가진다

### 제거 또는 축소 대상

빠른 안정화 이후에는 아래를 제거 검토한다.

```yaml
planning_local_path_topic: "/local_path"
planning_lane_change_started_topic: "/lane_change_started"
planning_lane_return_completed_topic: "/lane_return_completed"
planning_enable_lane_change_switch: true
```

하지만 이건 launch 파일 변경과 같은 턴에 반드시 해야 하는 것은 아니다. launch 안정화와 코드 정리는 분리하는 편이 안전하다.

---

## patcher가 없는 현재 launch에서의 최적 실전 순서

현재 repo에는 `bfmc_global_follow.launch.py` 안에 patcher node가 없다.

그래서 실전적으로는 다음 순서가 가장 안전하다.

### 1단계: dual-topic만 먼저 복원

바꿀 것:

- planner가 `/global_path`, `/control_path` 발행
- controller는 `/control_path` 구독
- `planning_enable_external_patch_path=false`

효과:

- 실제 동작은 기존과 거의 같음
- 다만 controller는 final path만 보게 됨
- 추후 patch integration 준비 완료

### 2단계: patch topic 계약만 열기

바꿀 것:

- launch arg로 `planning_enable_external_patch_path`, `planning_external_patch_path_topic` 추가

효과:

- patch publisher가 생기면 launch param만 바꿔 활성화 가능

### 3단계: patcher node 또는 외부 publisher 연결

바꿀 것:

- patcher node를 같은 launch에 추가하거나
- 외부 launch에서 `/planning/patch_path` publisher를 띄움

효과:

- planner가 `/control_path`를 dynamic selected path로 내보냄
- controller는 변경 없이 그대로 동작

---

## 왜 patcher node를 지금 launch에 바로 넣지 않는가

이 질문이 나올 수 있다.

- `A` 방향이면 planner가 patch를 먹을 거니까 patcher도 launch에 같이 넣는 게 맞지 않나?

원칙적으로는 맞다. 하지만 지금 repo 기준으로는 다음 이유로 보류가 낫다.

- patcher 구현이 현재 workspace/launch wiring 안에서 확인되지 않음
- launch 안정화 목적과 새 노드 도입 목적을 한 번에 섞으면 디버깅 경로가 길어짐
- 먼저 `/global_path` vs `/control_path` 계약을 안정화시키는 것이 우선

즉, 빠른 안정화 기준에서는 "launch에 patcher를 지금 당장 넣는 것"보다 "launch가 dual-topic 구조를 정확히 반영하도록 만드는 것"이 먼저다.

---

## 하위 호환성 분석

### `/global_path` 소비자

현재 확인된 `/global_path` 관련 소비자는 다음이 있다.

- `lane_pf_localizer` 계열 설정
- parking orchestrator 계열
- visualization/overlay 계열

그래서 `/global_path`는 유지해야 한다.

### `/control_path` 추가의 영향

`/control_path`는 새 최종 경로 토픽이므로 기존 소비자에는 영향이 없다.

영향이 있는 것은 controller 하나뿐이다.

즉, `A` 방향 launch 변경은 "기존 토픽을 갈아엎는 변경"이 아니라 "최종 path 토픽을 하나 더 만들고 controller만 옮기는 변경"이 된다.

이게 빠른 안정화에 유리한 이유다.

---

## 검증 계획

### 단계 1 검증

다음을 확인하면 된다.

1. planner가 `/global_path`를 publish한다
2. planner가 `/control_path`도 publish한다
3. patch 비활성 상태에서 `/control_path`와 `/global_path` geometry가 동일하다
4. controller가 `/control_path`만 구독해도 정상 주행한다
5. `/global_path`를 보는 기존 노드가 깨지지 않는다

### 단계 2 검증

patch publisher가 붙으면 다음을 본다.

1. `/planning/patch_path` 수신 시 `/control_path`만 바뀐다
2. `/global_path`는 reference로 유지된다
3. patch timeout 또는 clear 시 `/control_path`가 원복된다
4. controller는 launch 변경 없이 그대로 동작한다

---

## 최종 추천

빠른 안정화만 기준으로 보면, `bfmc_global_follow.launch.py`는 다음 원칙으로 바꾸는 것이 가장 좋다.

1. planner의 dual-topic 계약을 launch에 명시한다
2. controller `path_topic`을 `/control_path`로 바꾼다
3. `/global_path`는 유지해서 기존 소비자 호환성을 보장한다
4. patch integration은 launch arg만 먼저 준비하고 실제 활성화는 다음 단계로 미룬다

한 줄로 정리하면 이렇다.

> 이 launch에서 `A` 방향의 핵심 변경은 planner를 `/global_path + /control_path` 구조로 복원하고, controller를 `/global_path`에서 `/control_path`로 옮기는 것이다. patcher 추가는 그 다음 단계다.

---

## 바로 적용할 launch diff의 의미 요약

필수 변경:

- planner에 `planning_global_path_topic="/global_path"` 추가
- planner에 `planning_control_path_topic="/control_path"` 추가
- controller `path_topic="/control_path"` 로 변경

권장 변경:

- `planning_enable_external_patch_path` launch arg 추가
- `planning_external_patch_path_topic` launch arg 추가
- `planning_mode` 설명에 `local`이 legacy임을 명시

보류 가능:

- patcher node launch 추가
- lane-change legacy key 제거
- config_bfmc.yaml 전체 정리

