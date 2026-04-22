# Global Planning 방향 검토 결과

## 검토 대상

- 비교 문서: [GLOBAL_PLANNING_DIRECTION_COMPARISON.md](/home/dongmin/seame/seame_ros/src/planning/GLOBAL_PLANNING_DIRECTION_COMPARISON.md:1)
- 분석 문서: [GLOBAL_PLANNING_ANALYSIS.md](/home/dongmin/seame/seame_ros/src/planning/GLOBAL_PLANNING_ANALYSIS.md:1)
- 현재 구현:
  - [planning/src/global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:36)
  - [control/src/global_control_node.cpp](/home/dongmin/seame/seame_ros/src/control/src/global_control_node.cpp:31)
  - [control/include/control/global_control_node.hpp](/home/dongmin/seame/seame_ros/src/control/include/control/global_control_node.hpp:1)
  - [src/Params/config.yaml](/home/dongmin/seame/seame_ros/src/Params/config.yaml:1)
  - [src/Params/config_bfmc.yaml](/home/dongmin/seame/seame_ros/src/Params/config_bfmc.yaml:1)
  - [launch/global_follow.launch.py](/home/dongmin/seame/seame_ros/launch/global_follow.launch.py:114)
  - [launch/bfmc_global_follow.launch.py](/home/dongmin/seame/seame_ros/launch/bfmc_global_follow.launch.py:115)
  - 외부 producer: [obstacle_path_patcher.py](/home/dongmin/seame/lab_ws/src/planning_2/scripts/obstacle_path_patcher.py:57)

검토 목적은 "`GLOBAL_PLANNING_DIRECTION_COMPARISON.md`가 추천하는 방향대로 갔을 때 현재 코드베이스에서 안전하고 유지보수 가능한가"를 판단하는 것이다.

---

## 최종 결론

비교 문서의 결론인 "`이전 구조를 단순화한 A'`가 최종 방향으로 더 적절하다"는 판단은 현재 워크스페이스 기준으로 타당하다.

다만 그대로 구현에 들어가기 전에 아래 두 가지를 분리해서 봐야 한다.

1. 최종 아키텍처 판단
2. 현재 코드베이스에서의 이행 비용

최종 아키텍처만 보면 아래가 가장 현실적이다.

- `/global_path`는 source/reference path
- `/control_path`는 controller가 실제로 따라야 하는 selected path
- planner 또는 planner에 매우 가까운 path-manager 계층이 patch freshness를 보고 최종 경로를 결정
- controller는 가능하면 path follower 역할에 집중
- 기존 `local_path` / `lane_change_started` / `lane_return_completed` 상태 머신은 제거
- publish는 geometry 변경 시점 중심으로 dedupe

반면 [GLOBAL_PLANNING_ANALYSIS.md](/home/dongmin/seame/seame_ros/src/planning/GLOBAL_PLANNING_ANALYSIS.md:88)의 Option B는 "단기 우회안"으로는 가능하지만, 비교 문서가 적었듯이 "최종 정리 방향"으로 채택하기에는 controller 책임 증가와 토픽 계약 불명확화가 더 크다.

즉, 결론은 다음 한 줄로 정리된다.

> 최종 방향은 A'가 맞고, Option B는 필요하면 짧게 거쳐 가는 이행 단계로만 쓰는 편이 안전하다.

---

## 핵심 판단 근거

### 1. 비교 문서의 문제의식은 현재 코드와 실제로 맞아 있다

비교 문서가 지적한 현재 상태는 대체로 사실과 일치한다.

- planner는 `/global_path` 하나만 발행한다. [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:352)
- planner에는 여전히 `local_path`, `lane_change_started`, `lane_return_completed` 구독과 상태가 남아 있다. [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:374) [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:377) [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:380) [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:2824)
- planner는 2 Hz 타이머에서 stamp를 다시 써서 계속 publish한다. [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:41) [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:2733)
- control은 launch/config 모두 `/global_path` 하나만 입력으로 받는다. [config.yaml](/home/dongmin/seame/seame_ros/src/Params/config.yaml:179) [config_bfmc.yaml](/home/dongmin/seame/seame_ros/src/Params/config_bfmc.yaml:179) [global_follow.launch.py](/home/dongmin/seame/seame_ros/launch/global_follow.launch.py:142) [bfmc_global_follow.launch.py](/home/dongmin/seame/seame_ros/launch/bfmc_global_follow.launch.py:137)

즉, 비교 문서는 허공의 문제를 논한 것이 아니라 현재 워크스페이스와 직접 맞닿아 있는 문제를 짚고 있다.

### 2. Option B를 단순한 "fresh override"로 보는 분석 문서 쪽 평가는 낙관적이다

분석 문서는 controller의 path 선택을 `longitudinal_cmd_timeout` 패턴의 자연스러운 확장처럼 설명한다. [GLOBAL_PLANNING_ANALYSIS.md](/home/dongmin/seame/seame_ros/src/planning/GLOBAL_PLANNING_ANALYSIS.md:178)

하지만 현재 controller는 단순히 "현재 path 한 개를 본다" 수준이 아니다.

- path geometry가 바뀌면 `last_nearest_idx_`, `last_target_idx_`, sign-flip guard 상태를 초기화한다. [global_control_node.cpp](/home/dongmin/seame/seame_ros/src/control/src/global_control_node.cpp:117)
- `strict_path_order_`, goal-stop index window, target reuse, branch-hop suppression이 모두 현재 active path에 종속된다. [global_control_node.hpp](/home/dongmin/seame/seame_ros/src/control/include/control/global_control_node.hpp:268) [global_control_node.cpp](/home/dongmin/seame/seame_ros/src/control/src/global_control_node.cpp:1381) [global_control_node.cpp](/home/dongmin/seame/seame_ros/src/control/src/global_control_node.cpp:1422) [global_control_node.cpp](/home/dongmin/seame/seame_ros/src/control/src/global_control_node.cpp:1458)
- speed preview도 현재 path를 기준으로 계산된다. [global_control_node.cpp](/home/dongmin/seame/seame_ros/src/control/src/global_control_node.cpp:1780)

속도 명령 override는 스칼라 값 하나를 덮는 것이지만, path arbitration은 아래를 같이 바꾼다.

- 최근접 인덱스의 기준
- 타깃 인덱스의 진행 방향
- goal proximity 해석
- speed preview의 기저 path
- sign-flip guard의 이전 target lateral 상태

따라서 "longitudinal_cmd와 같은 패턴이니 controller에 두면 단순하다"는 주장은 현재 구현 세부를 충분히 반영하지 못한다.

### 3. 비교 문서가 말한 `/control_path` 계약은 실제 디버깅과 운영 측면에서 가치가 크다

현재 launch와 config는 planner와 controller를 같은 설정 파일로 묶고 있고, control 입력은 `/global_path` 하나로 하드코딩되어 있다. [config.yaml](/home/dongmin/seame/seame_ros/src/Params/config.yaml:2) [config.yaml](/home/dongmin/seame/seame_ros/src/Params/config.yaml:181) [global_follow.launch.py](/home/dongmin/seame/seame_ros/launch/global_follow.launch.py:149)

이 구조에서 controller가 `/global_path`와 `/planning/patch_path`를 내부적으로 선택하게 되면 외부에서 보기 좋은 "최종 추종 경로" 토픽이 사라진다.

그 결과 생기는 문제는 명확하다.

- RViz에서 "원본 경로"와 "실제 추종 경로"를 분리 관찰하기 어렵다
- 제어 이상 시 source path 문제인지 selection 문제인지 바로 분리되지 않는다
- 추후 다른 controller 또는 monitoring node가 붙을 때 동일 selection 로직을 재현해야 한다

즉 `/control_path`는 토픽 하나 더 늘어나는 문제가 아니라 "최종 경로 계약"을 외부화하는 장치다. 이 점에서 비교 문서의 판단이 더 설계적으로 강하다.

### 4. QoS 관점에서도 A'가 더 폐쇄적이고 안전하다

현재 planner publisher는 `transient_local().reliable()`이다. [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:352)

반면 controller path subscriber는 `KeepLast(1).best_effort()`이며 durability도 기본값이라 history를 latch처럼 받지 못한다. [global_control_node.cpp](/home/dongmin/seame/seame_ros/src/control/src/global_control_node.cpp:65)

이 상태에서 planner를 완전 event-driven publish로 바꾸면 다음 조건에서 문제가 생길 수 있다.

- planner가 먼저 떠서 마지막 경로를 한 번만 publish
- controller가 나중에 시작
- subscriber가 transient_local history를 요청하지 않음

이 경우 지금처럼 주기 재발행이 없으면 controller는 startup 순서에 따라 path를 놓칠 수 있다.

비교 문서가 지적한 대로, Option B를 쓰든 A'를 쓰든 event-driven publish로 갈 거면 QoS 계약부터 함께 고쳐야 한다. 이 점을 무시하면 "주기 재발행 제거"가 성능 최적화가 아니라 초기화 불안정성으로 바뀐다.

### 5. `patch_path` producer는 존재하지만, 현재 repo 내부 계약보다 더 풍부한 외부 계약이다

사용자가 공유한 외부 파일 [obstacle_path_patcher.py](/home/dongmin/seame/lab_ws/src/planning_2/scripts/obstacle_path_patcher.py:57)를 보면 `/planning/patch_path` producer는 실제로 존재한다.

- base 입력은 `/global_path`, 출력은 `/planning/patch_path`다. [obstacle_path_patcher.py](/home/dongmin/seame/lab_ws/src/planning_2/scripts/obstacle_path_patcher.py:61)
- publisher/subscriber QoS는 `RELIABLE + TRANSIENT_LOCAL`이다. [obstacle_path_patcher.py](/home/dongmin/seame/lab_ws/src/planning_2/scripts/obstacle_path_patcher.py:155)
- 내부 timer는 기본 `20 Hz`다. [obstacle_path_patcher.py](/home/dongmin/seame/lab_ws/src/planning_2/scripts/obstacle_path_patcher.py:65) [obstacle_path_patcher.py](/home/dongmin/seame/lab_ws/src/planning_2/scripts/obstacle_path_patcher.py:185)
- active일 때는 patched path를 stamp refresh해서 publish한다. [obstacle_path_patcher.py](/home/dongmin/seame/lab_ws/src/planning_2/scripts/obstacle_path_patcher.py:579)
- lane-change zone 밖 장애물 상황에서는 stop path도 같은 `/planning/patch_path`로 publish한다. [obstacle_path_patcher.py](/home/dongmin/seame/lab_ws/src/planning_2/scripts/obstacle_path_patcher.py:231) [obstacle_path_patcher.py](/home/dongmin/seame/lab_ws/src/planning_2/scripts/obstacle_path_patcher.py:650)
- 비활성일 때는 빈 `Path`를 한 번 publish해서 inactive state를 명시한다. [obstacle_path_patcher.py](/home/dongmin/seame/lab_ws/src/planning_2/scripts/obstacle_path_patcher.py:253) [obstacle_path_patcher.py](/home/dongmin/seame/lab_ws/src/planning_2/scripts/obstacle_path_patcher.py:657)

이 사실이 의미하는 바는 단순하다.

- 분석 문서가 전제한 "patcher가 있다"는 가정 자체는 맞다
- 하지만 consumer는 단순히 "fresh patch면 사용"만 하면 되는 것이 아니다
- `active patch`, `stop path`, `empty patch` 세 상태를 모두 해석해야 한다
- 그리고 이 producer는 현재 `seame_ros` repo 밖에 있으므로, 실제 런타임 의존성과 launch/package 배선은 별도로 관리해야 한다

즉 현재 기준에서 진짜 선택지는 "patch arbitration 책임을 어느 노드가 가질 것인가"와 "외부 patch producer 계약을 어떤 토픽/상태 모델로 흡수할 것인가"다.

이 점 때문에도 최종 책임 위치를 더 신중하게 고를 필요가 있다.

---

## 주요 Findings

### Finding 1. High: Option B는 patch producer가 있어도 여전히 "작은 수정"이 아니다

근거:

- launch는 controller 입력을 `/global_path` 하나로 고정한다. [global_follow.launch.py](/home/dongmin/seame/seame_ros/launch/global_follow.launch.py:142) [bfmc_global_follow.launch.py](/home/dongmin/seame/seame_ros/launch/bfmc_global_follow.launch.py:137)
- config도 path topic을 `/global_path` 하나로만 관리한다. [config.yaml](/home/dongmin/seame/seame_ros/src/Params/config.yaml:179)
- planner 쪽 레거시 local/lane-change 전환이 아직 살아 있다. [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:374) [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:2432)
- 외부 `obstacle_path_patcher.py`는 `/planning/patch_path`에 active patch, stop path, empty patch를 모두 실어 보낸다. [obstacle_path_patcher.py](/home/dongmin/seame/lab_ws/src/planning_2/scripts/obstacle_path_patcher.py:579) [obstacle_path_patcher.py](/home/dongmin/seame/lab_ws/src/planning_2/scripts/obstacle_path_patcher.py:650) [obstacle_path_patcher.py](/home/dongmin/seame/lab_ws/src/planning_2/scripts/obstacle_path_patcher.py:657)

의미:

- Option B를 넣으려면 controller 코드만 바꾸는 것이 아니라 launch, config, observability, empty-path semantics, stop-path semantics, 테스트 시나리오까지 같이 바뀐다
- 비교 문서가 말한 "최종 구조" 판단은 맞지만, 분석 문서가 주는 "빠르게 옮겨도 된다"는 인상은 실제보다 가볍다

판단:

- Option B는 단기 임시안으로는 가능
- 최종안으로 문서화하기에는 현재 기반 코드와의 차이가 생각보다 크다

### Finding 2. High: path arbitration을 controller로 넣으면 내부 상태 복잡도가 의미 있게 증가한다

근거:

- path 변경 시 controller는 여러 진행 상태를 초기화한다. [global_control_node.cpp](/home/dongmin/seame/seame_ros/src/control/src/global_control_node.cpp:121)
- 현재 controller는 path 순서 보존과 목표점 재사용, sign-flip suppression에 크게 의존한다. [global_control_node.hpp](/home/dongmin/seame/seame_ros/src/control/include/control/global_control_node.hpp:268) [global_control_node.cpp](/home/dongmin/seame/seame_ros/src/control/src/global_control_node.cpp:1422) [global_control_node.cpp](/home/dongmin/seame/seame_ros/src/control/src/global_control_node.cpp:1458)

의미:

- patch path와 global path를 번갈아 활성화하면 `last_nearest_idx_`와 `last_target_idx_`를 path별로 따로 가질지
- path 전환 시 항상 reset할지
- patch 종료 후 global path로 복귀할 때 previous progress를 어디서 이어받을지

이 세 가지를 반드시 설계해야 한다.

비교 문서가 controller 복잡도 증가를 우려한 것은 과장이 아니라 현재 구현에 대한 자연스러운 해석이다.

### Finding 3. High: event-driven publish와 QoS는 planner뿐 아니라 external patcher 계약까지 함께 봐야 한다

근거:

- planner publisher는 `transient_local().reliable()`이다. [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:352)
- controller subscriber는 `best_effort` + volatile이다. [global_control_node.cpp](/home/dongmin/seame/seame_ros/src/control/src/global_control_node.cpp:65)
- 현재 planner는 그래서 사실상 stamp churn으로 path 가용성을 보장하고 있다. [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:2754)
- 외부 patcher 역시 `transient_local().reliable()` publisher를 쓴다. [obstacle_path_patcher.py](/home/dongmin/seame/lab_ws/src/planning_2/scripts/obstacle_path_patcher.py:155) [obstacle_path_patcher.py](/home/dongmin/seame/lab_ws/src/planning_2/scripts/obstacle_path_patcher.py:183)

의미:

- dedupe publish 자체는 맞는 방향이지만
- 그것만 먼저 적용하면 startup ordering이 path availability로 새어 들어온다
- 특히 patcher는 inactive일 때 empty path를 explicit signal로 publish하므로 consumer는 durability와 empty-path handling을 같이 가져가야 한다

권고:

- `/control_path`를 도입하든 `/global_path`만 유지하든, 제어단 subscriber QoS와 startup sequence 검증을 먼저 같이 설계해야 한다

### Finding 4. Medium: planner 단순화의 핵심은 "selection 제거"가 아니라 "상태 머신 제거"다

근거:

- 현재 planner는 route planning, precomputed path load, map->odom/global_pose 지원, parking mode, local path switching을 한 파일에서 모두 처리한다. [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:352) [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:383) [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:2776) [global_planning.cpp](/home/dongmin/seame/seame_ros/src/planning/src/global_planning.cpp:2824)

의미:

- 비교 문서가 지적한 대로 버려야 할 것은 `planner 내부 selection` 그 자체보다
- `lane_change_started` / `lane_return_completed` / `Local` 모드 중심의 explicit state machine이다

판단:

- patch freshness 기반 선택은 planner 쪽에 남겨도 된다
- 단, 그 경우 이름과 책임을 문서에서 `global planner`가 아니라 `path manager`에 가깝게 설명해야 한다

### Finding 5. Medium: 현재 배선에서는 `/control_path` 도입 비용도 분명히 존재한다

근거:

- launch는 control 입력을 `/global_path`로 넘긴다. [global_follow.launch.py](/home/dongmin/seame/seame_ros/launch/global_follow.launch.py:151) [bfmc_global_follow.launch.py](/home/dongmin/seame/seame_ros/launch/bfmc_global_follow.launch.py:146)
- config는 planner/control 공용 파일이다. [config.yaml](/home/dongmin/seame/seame_ros/src/Params/config.yaml:2)

의미:

- `/control_path`를 넣으면 planner 코드만 바꾸는 일이 아니다
- launch, config, RViz, possibly monitoring tooling까지 같이 만져야 한다

하지만 이 비용은 일회성이다. 반대로 Option B로 controller 내부 selection을 숨기면 이후 디버깅 비용이 반복해서 누적될 가능성이 더 높다.

---

## 문서별 평가

### `GLOBAL_PLANNING_DIRECTION_COMPARISON.md` 평가

좋았던 점:

- 현재 코드와 실제로 맞는 문제를 짚었다
- `/global_path`와 `/control_path`의 의미 분리를 "계약" 관점으로 본 점이 좋다
- controller의 실제 복잡도를 과소평가하지 않았다
- `lane-change state machine 제거`와 `selection 책임 위치`를 분리해서 본 점이 맞다

보완하면 좋은 점:

- "cycle은 문제를 과장한 것"이라는 표현은 약간 완화하는 편이 좋다
- cycle이 수학적 feedback instability를 의미하지 않는다는 점은 맞지만
- ownership boundary와 launch coupling을 흐린다는 설계 리스크는 여전히 존재한다

종합 평가:

- 현재 두 문서 중 최종 방향 판단은 이 문서가 더 설득력 있다

### `GLOBAL_PLANNING_ANALYSIS.md` 평가

좋았던 점:

- 현재 planner의 stamp-churn publish 문제를 정확히 짚었다
- lane-change 레거시 제거 필요성을 명확히 적었다
- Option C를 과하지 않게 경계한 점은 현실적이다

한계:

- Option B의 controller 부담을 과소평가했다
- `patch_path` lifecycle/QoS/전환 정책을 충분히 다루지 않았다
- 현재 워크스페이스에 patch flow가 이미 있다는 전제가 강하게 깔려 있다

종합 평가:

- 이 문서는 "단기 정리 작업의 출발점"으로는 유용하지만
- "최종 구조 선택 근거" 문서로는 보완이 더 필요하다

---

## 추천 방향

### 권고안: A'를 최종 목표로 채택

권고 구조:

- `global_planning` 또는 이름을 조정한 path-manager 계층이 `/global_path`와 patch input을 받아 `/control_path`를 만든다
- controller는 `/control_path`만 본다
- `/global_path`는 source/debug/reference 계약으로 남긴다
- `local_path`, `lane_change_started`, `lane_return_completed`는 제거한다
- publish는 geometry UID 또는 signature 기반 dedupe로 바꾼다

이 방향이 좋은 이유:

- controller를 다시 추종기 역할로 좁힐 수 있다
- 최종 선택 결과가 외부 토픽으로 드러난다
- QoS와 late join 정책을 `/control_path` 기준으로 명확히 설계할 수 있다
- 추후 controller가 바뀌어도 selection 로직을 재구현하지 않아도 된다

### 단기 이행안: 필요하면 Option B를 임시로 허용

단, 아래 조건을 모두 붙여야 한다.

- 문서에 "최종 구조"가 아니라 "임시 이행안"이라고 명시
- patch/global 전환 시 index reset 정책을 명시
- controller에 `active_path_source` 또는 equivalent debug export를 추가
- event-driven publish와 동시에 QoS를 검증
- `/control_path` 또는 동등한 debug topic을 후속 단계에서 반드시 복원

즉 Option B를 쓰더라도 끝점은 다시 A'여야 한다.

---

## 권장 이행 순서

### 1단계. 현재 planner의 불필요한 stamp-churn publish를 바로 걷어내지는 말고, 먼저 QoS 계약을 정리

- controller path subscriber durability 검토
- startup sequence에서 late join path availability 확인
- 그 다음 dedupe publish 적용

이 순서를 거꾸로 하면 초기화 불안정성을 만들 수 있다.

### 2단계. lane-change 레거시 제거

제거 대상:

- `local_path_sub_`
- `lane_change_started_sub_`
- `lane_return_completed_sub_`
- `lane_change_active_`
- `local_active_`
- `pre_lane_change_mode_`
- 관련 config key

이는 A'와 Option B가 공통으로 동의하는 정리 작업이다.

### 3단계. 최종 path 계약 정립

권고:

- `/global_path`: source/reference
- `/control_path`: selected/actuated

이 시점에 launch/config/RViz를 같이 바꿔야 한다.

### 4단계. patch arbitration 책임 위치 결정

최종 권고:

- planner 또는 planner에 인접한 path-manager 계층에 둔다

예외:

- 일정상 급하면 controller에 임시로 둘 수 있음
- 단, 그 경우에도 후속으로 `/control_path`를 외부화해야 함

---

## 리스크 매트릭스

| 항목 | Option B를 최종안으로 채택 | A'를 최종안으로 채택 |
|---|---|---|
| controller 복잡도 | 높음 | 낮음 |
| 토픽 계약 명확성 | 낮음 | 높음 |
| RViz/디버깅 가시성 | 낮음 | 높음 |
| 초기 이행 난이도 | 중간 | 중간~높음 |
| 장기 유지보수성 | 중간 이하 | 높음 |
| QoS 설계 단순성 | 낮음 | 높음 |
| 멀티-controller 확장성 | 낮음 | 높음 |

---

## 최종 판단

현재 워크스페이스 기준으로 보면 비교 문서의 방향은 대체로 옳다.

정확히는 다음처럼 정리하는 것이 가장 적절하다.

- 비교 문서의 최종 선택 A'는 채택 가능
- 분석 문서의 Option B는 "지금 당장 급히 붙이는 임시 단계"로만 한정
- 실제 구현 전에 QoS, launch wiring, debug contract까지 같이 설계
- lane-change 레거시는 path selection 책임 위치와 별개로 우선 제거

따라서 "이 방향대로 했을 때 괜찮은가?"에 대한 답은 다음과 같다.

> 네, 다만 `GLOBAL_PLANNING_DIRECTION_COMPARISON.md`의 방향을 최종안으로 두는 것은 괜찮다.  
> 대신 `GLOBAL_PLANNING_ANALYSIS.md`의 Option B를 최종 구조로 받아들이는 것은 현재 코드 기준으로는 권장하지 않는다.
