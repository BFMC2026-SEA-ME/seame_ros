# global_planning path publish 구조 리뷰

## 대상
- 파일: `src/planning/src/global_planning.cpp`
- 관련 런치:
  - `launch/global_follow.launch.py`
  - `launch/bfmc_global_follow.launch.py`
- 관련 소비자:
  - `src/control/src/global_control_node.cpp`
  - `src/perception/src/laneLocalizerNode.cpp`
  - `src/lab_parking_system/scripts/parking_orchestrator.py`

## 질문 요약
사용자 의견은 아래 두 가지로 정리된다.

1. `global_path` source는 어차피 csv/graph source에서 한 번 읽어오는 것인데, 왜 굳이 `2Hz`로 계속 publish해야 하는가?
2. `control_path`도 마찬가지로 매번 전체 경로를 다시 publish하지 말고, 차량 근처 `near` 구간만 더 빠르게 publish하는 편이 낫지 않은가?

그리고 이 구조 때문에 `patch_path`가 기대대로 publish되지 않는 원인일 수 있다는 가설을 제시했다.

## 결론 먼저
내 의견은 다음과 같다.

- **맞는 지적**
  - 현재 구조는 `patch_path` 반영을 `on_patch_path()`에서 즉시 forward 하지 않고, `2Hz timer`에서만 `/control_path`로 내보내기 때문에 반응이 느리고 취약하다.
  - `patch_path_timeout_s = 0.8`과 `2Hz`가 결합되어 있어서, 외부 patch publisher가 1회만 보내거나 느리게 보내면 patch가 금방 base path로 되돌아간다.
  - Jetson 환경 기준으로도, 의미 없이 전체 `Path`를 copy/publish하는 구조는 최소화하는 편이 맞다.

- **틀리거나 과하게 단순화된 부분**
  - 현재 `2Hz`가 csv를 다시 읽는 것은 아니다. 실제로는 대부분 이미 캐시된 `selected_path_`의 `stamp`만 갱신해서 publish한다.
  - `near path`만 잘라서 계속 publish하는 것은 현재 control 구조와 바로 호환되지 않는다. control은 전체 경로의 순서성과 마지막 goal까지의 index 의미를 사용한다.

- **실제 root cause에 더 가까운 부분**
  - `patch_path`가 잘 안 먹는 가장 직접적인 원인은 "`전체 path를 2Hz로 publish한다`" 자체보다는,
    - `patch_path` 반영이 타이머 주기에 묶여 있고,
    - `0.8s freshness timeout`이 짧고,
    - patch를 latched state처럼 유지하지 않기 때문이라고 보는 것이 더 정확하다.

## 코드 기준 사실 확인

### 1. csv/default path를 2Hz로 다시 읽는 구조는 아니다
`load_default_path_safe()`는 path file을 읽는 함수다.

- 위치: `src/planning/src/global_planning.cpp:1237-1388`
- 이 함수는 파일을 열고, line을 읽고, `nav_msgs::msg::Path`를 구성한 뒤 `cached_path_` 계열 상태로 연결된다.

실제 path cache 구성은 `build_path_cached_safe()`에서 끝난다.

- 위치: `src/planning/src/global_planning.cpp:2086-2125`
- 여기서 `cached_path_`, `cached_edge_ids_`, `cached_node_ids_`를 갱신한다.
- 그 뒤 `set_active_path_from_global()`로 `selected_path_`를 캐시 기반으로 맞춘다.

즉 현재 구조는:

1. 초기 로딩 또는 mode 전환/replan 시 path를 생성해서 `cached_path_`에 저장
2. 평소에는 `selected_path_`를 재사용
3. timer에서 `stamp`만 갱신해서 publish

이 순서다.

실제 timer publish는 아래다.

- 위치: `src/planning/src/global_planning.cpp:2783-2844`
- `selected_path_`가 비어 있으면 한 번 `set_active_path_from_global()` 수행
- 그 뒤 `selected_path_.header.stamp = t` 및 pose stamp만 갱신
- `/global_path` publish
- 이어서 `/control_path`용 메시지를 따로 구성해 publish

따라서 "**2Hz 때문에 csv를 계속 읽는다**"는 해석은 코드 기준으로 사실이 아니다.

### 2. 지금은 full path를 계속 publish하는 구조가 맞다
`on_timer()`는 항상 `selected_path_` 전체를 `/global_path`로 publish하고, 그 복사본 또는 `patch_path`를 `/control_path`로 publish한다.

- 위치: `src/planning/src/global_planning.cpp:2812-2844`

즉 현재는:

- `/global_path`: 항상 `selected_path_` 전체
- `/control_path`: 기본은 `selected_path_` 전체, 단 fresh한 `patch_path`가 있으면 그것으로 대체

이다.

## 왜 full path를 유지하는가

### 1. control이 전체 경로의 순서와 끝점 의미를 사용한다
`global_control_node`는 단순히 "현재 근처 점 하나"만 보는 구조가 아니다.

- path 수신 시 geometry가 바뀌면 `last_nearest_idx_`, `last_target_idx_`를 초기화한다.
  - 위치: `src/control/src/global_control_node.cpp:117-154`
- 이후 pure pursuit target 계산과 nearest/target window 탐색이 모두 전체 path index를 기준으로 돈다.
  - 위치:
    - `src/control/src/global_control_node.cpp:550-578`
    - `src/control/src/global_control_node.cpp:580-620`
    - `src/control/src/global_control_node.cpp:622-706`
    - `src/control/src/global_control_node.cpp:709-760`
- goal stop도 path 끝까지 남은 index 수를 기준으로 판정한다.
  - 위치: `src/control/src/global_control_node.cpp:1385-1399`
  - 관련 멤버: `goal_stop_index_window_`
  - 선언: `src/control/include/control/global_control_node.hpp:262-299`

이 의미는 중요하다.

- 매 cycle마다 near 구간만 잘라 새로운 path를 내보내면
  - path geometry signature가 계속 바뀌고
  - control은 매번 path가 바뀐 것으로 판단해 index 상태를 자주 초기화할 가능성이 크다.
- 그러면 branch hop 억제, strict order, goal stop 근처 판정 같은 로직이 흔들릴 수 있다.

즉 "**near path만 publish하면 무조건 더 좋다**"는 건 현재 control 구조에서는 성립하지 않는다.

### 2. `/global_path`는 control만 쓰는 토픽이 아니다
`/global_path`는 control 외에도 다른 노드가 사용한다.

- `laneLocalizerNode`
  - `src/perception/src/laneLocalizerNode.cpp:1736-1739`
- `parking_orchestrator`
  - `src/lab_parking_system/scripts/parking_orchestrator.py:201-239`

즉 `/global_path`는 "지도/전역 경로 reference" 성격도 갖는다.  
이 토픽을 near window 성격으로 바꾸면 다른 소비자 의미까지 같이 흔들릴 수 있다.

## patch_path 문제는 왜 더 직접적으로 의심할 수 있는가

### 1. `on_patch_path()`는 즉시 publish하지 않는다
`patch_path` callback은 patch를 캐시에 저장만 한다.

- 위치: `src/planning/src/global_planning.cpp:2467-2479`

여기서는:

- `latest_patch_path_received_stamp_ = now();`
- `latest_patch_path_ = *msg;`

만 하고 끝난다.  
즉 `/control_path`로 즉시 forward 하지 않는다.

실제 `/control_path` 반영은 다음 timer 주기까지 기다려야 한다.

- 위치: `src/planning/src/global_planning.cpp:2814-2844`

이건 구조적으로 patch 반응을 늦춘다.

### 2. `patch_path_timeout_s = 0.8`이 짧다
launch에서 현재 patch timeout은 `0.8s`로 주어진다.

- `launch/global_follow.launch.py:132-160`
- `launch/bfmc_global_follow.launch.py:133-154`

planning 내부 기본값도 동일하다.

- `src/planning/src/global_planning.cpp:2962`

그리고 freshness 판정은 아래다.

- 위치: `src/planning/src/global_planning.cpp:2821-2827`
- `patch_age <= patch_path_timeout_s_`인 동안만 patch를 control path로 사용

`PUBLISH_RATE_HZ = 2.0`이면 timer period는 `0.5s`다.

- 위치: `src/planning/src/global_planning.cpp:413-416`

이걸 합치면 다음 상황이 나온다.

1. patch publisher가 patch를 1회만 보냄
2. global_planning은 callback에서 캐시에 저장만 함
3. 최대 `0.5s` 뒤 다음 timer에서 `/control_path`에 patch 반영
4. 그 다음 timer 시점은 대략 `1.0s` 뒤인데, 이때는 이미 `0.8s timeout`을 넘겨 base path로 복귀 가능

즉 **1회성 patch는 운 좋으면 한 cycle만 반영되고 금방 사라질 수 있다.**

이건 사용자의 "patch_path 할 때 publish가 안 되는 것 같다"는 체감과 잘 맞는다.  
정확히는 "patch_path subscriber는 받았을 수 있는데, `/control_path` 반영이 timer/timeout 구조 때문에 매우 짧거나 늦다"에 가깝다.

### 3. current launch에서는 control이 `/control_path`를 보고 있다
이 부분은 꼭 분리해서 봐야 한다.

- config 기본값은 `path_topic: "/global_path"`다.
  - `src/Params/config.yaml:179-185`
- 하지만 실제 launch override는 `/control_path`다.
  - `launch/global_follow.launch.py:146-161`
  - `launch/bfmc_global_follow.launch.py:141-154`

또 planning도 `/control_path`를 publish하도록 launch에서 맞춰져 있다.

- `launch/global_follow.launch.py:131-135`
- `launch/bfmc_global_follow.launch.py:132-136`

따라서 **launch를 통해 실행하는 현재 경로에서는 "control이 `/global_path`만 보고 있어서 patch가 안 먹는다"는 문제는 아니다.**

문제는 `/control_path` 자체가 patch를 안정적으로 유지하지 못한다는 쪽이다.

## 사용자 의견에 대한 내 판단

### 1. "왜 2Hz로 계속 publish하냐"에 대한 판단
이 질문은 충분히 타당하다.

다만 코드 기준으로 보면 목적은 대략 아래 둘이다.

- late subscriber를 위한 지속적인 path availability
- stamp refresh

그런데 현재 control 쪽은 이미 `header.stamp` churn만으로는 index를 reset하지 않도록 방어 코드가 들어가 있다.

- `src/control/src/global_control_node.cpp:121-143`

즉 **지금 시점에서는 2Hz stamp refresh의 실익이 예전보다 크지 않을 수 있다.**

내 판단:

- `/global_path`를 `transient_local`로 유지한다면, 변경 시 1회 publish + 필요 시 저주기 refresh 정도로 줄여도 될 가능성이 높다.
- 하지만 이건 "당장 patch 미반영의 1순위 원인"이라기보다는 "구조를 더 명확히 만들 수 있는 개선 포인트"다.

### 2. "near 값만 가져오면 더 빠르게 publish할 수 있지 않나"에 대한 판단
부분적으로만 동의한다.

- 별도의 **controller 전용 window path topic**을 만든다면 좋은 방향일 수 있다.
- 하지만 현재 `/global_path` 또는 `/control_path`를 그대로 near-only semantics로 바꾸는 것은 위험하다.

이유:

- control이 전체 경로 index continuity에 의존
- path geometry가 매주기 달라져 state reset 가능성 증가
- goal stop 및 경로 순서 제약 로직이 약해질 수 있음
- `/global_path`를 쓰는 다른 소비자 의미도 깨질 수 있음

즉 `near path` 최적화는 "**새 토픽/새 semantics**"로 들어가야지, 현재 토픽 의미를 바로 바꾸면 회귀 위험이 크다.

### 3. "이 구조 때문에 patch_path가 안 되는 것 같다"에 대한 판단
이 의견에는 **상당 부분 동의**한다.  
다만 원인을 더 정확히 표현하면 아래다.

- 핵심 문제: `patch_path` 반영이 event-driven이 아니라 timer-driven
- 핵심 문제: patch 유지가 explicit clear 방식이 아니라 short timeout 방식
- 보조 문제: full path copy/publish가 불필요하게 반복됨

즉 `2Hz 전체 publish`는 문제의 한 표면이지만, 더 직접적인 root cause는 **`patch relay 설계`**다.

## 작은 patch 기준 개선 우선순위

실차 안정성 우선 원칙에 맞춰, 나는 아래 순서를 추천한다.

### 1순위: `patch_path` 수신 시 `/control_path` 즉시 publish
가장 작은 수정으로 효과가 크다.

방향:

- `on_patch_path()`에서 `latest_patch_path_` 캐시만 갱신하지 말고
- fresh patch를 받는 즉시 `control_path_pub_->publish(...)`
- 이후 timer은 fallback/base path 관리만 담당

장점:

- patch 반응 지연 제거
- "다음 0.5초 tick까지 기다리는 문제" 제거

### 2순위: timeout 기반 자동 복귀를 완화
현재 `0.8s`는 상당히 공격적이다.

선택지:

- patch를 명시적 clear가 올 때까지 유지
- 또는 timeout을 훨씬 길게
- 또는 patch publisher가 지속 publish하는 것이 전제라면 그 사실을 명확히 문서화

실차 관점에서는 "한 번 들어온 patch가 의도보다 빨리 사라지는 것"이 더 위험하다.

### 3순위: `/global_path`와 `/control_path` 책임 분리 명확화
현재 의도는 꽤 괜찮다.

- `/global_path`: 전역 기준 경로, localizer/parking/reference 용도
- `/control_path`: 실제 추종용 경로, patch 반영 가능

이 방향은 유지하는 것이 맞다.  
다만 지금은 `/control_path`의 patch relay가 약하다.

### 4순위: near path 최적화는 새 토픽으로 분리
정말 연산량/지연 최적화가 필요하면 아래가 더 안전하다.

- `/control_path`는 기존 의미 유지
- `/control_path_window` 같은 새 토픽 추가
- controller가 그 semantics를 명시적으로 소비하도록 설계

이렇게 해야 기존 localizer, parking, path-order logic을 덜 건드린다.

## 실차/로그 기준 검증 방법

### 확인 1. patch가 실제로 들어오는지
- `ros2 topic echo /planning/patch_path`
- patch publisher가 1회만 보내는지, 연속 publish하는지 확인

### 확인 2. planning이 patch를 선택하는지
- planning 로그에서 아래 메시지 확인
  - `control_path source switched to patch_path`
  - `control_path source switched to base_path`
- 위치: `src/planning/src/global_planning.cpp:2832-2837`

만약 patch를 넣을 때마다 잠깐 `patch_path`로 갔다가 곧바로 `base_path`로 돌아오면, timeout 문제일 가능성이 높다.

### 확인 3. `/control_path`가 실제로 patch shape를 갖는지
- `ros2 topic echo /control_path`
- 또는 RViz에서 `/control_path`와 `/global_path`를 색 다르게 표시

관찰 포인트:

- patch가 들어온 직후 `/control_path`만 shape가 바뀌는지
- 1초 이내에 다시 base path로 돌아오는지

### 확인 4. control이 `/control_path`를 보고 있는지
launch 기준으로는 맞지만, 실차에서 다른 launch/override를 쓰면 다시 확인해야 한다.

- `ros2 param get /global_control_node path_topic`
- 기대값: `/control_path`

## 최종 판단
사용자 문제 제기는 방향이 좋다.  
특히 "**patch_path가 잘 안 먹는 원인이 2Hz timer 구조와 관련 있다**"는 부분은 상당히 설득력 있다.

하지만 더 정확한 결론은 아래다.

- 문제의 본질은 "`csv를 2Hz로 다시 읽어서 느리다`"가 아니다.
- 문제의 본질은 "`patch_path` 반영이 event-driven이 아니고, 0.8초 timeout으로 매우 쉽게 사라진다`"다.
- `near path만 publish`는 별도 설계로는 가능하지만, 현재 control/global_path 소비 구조를 보면 바로 교체할 성질은 아니다.

즉 내가 현 시점에서 우선 수정 대상으로 잡을 것은:

1. `patch_path -> control_path` 즉시 반영
2. patch 유지 정책 재설계
3. 그 다음에 필요하면 publish policy 최적화

순서다.

## 한 줄 요약
`2Hz full-path publish`는 구조적으로 다듬을 가치가 있지만, **patch_path 미반영의 더 직접적인 원인은 timer-gated relay + 0.8s timeout**이라고 보는 것이 맞다.
