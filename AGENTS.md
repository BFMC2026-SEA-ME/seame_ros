# AGENTS.md

## 프로젝트
이 저장소는 BFMC 1/10 scale car 대회를 위한 자율주행 프로젝트입니다.

## 환경
- Jetson Orin Nano 8GB
- Intel RealSense D455f
- ROS 2 Humble
- C++, Python

## 목표
이론적으로 복잡한 구조보다 실차에서 안정적으로 동작하는 것을 우선합니다.

## 기본 원칙
- Jetson 환경이므로 연산량, 지연시간, 메모리를 항상 고려합니다.
- 불필요한 subscriber, 복사, 무거운 모델 사용을 피합니다.
- 기존 topic, TF, launch 구조를 함부로 깨지 않습니다.
- 큰 리팩토링보다 작은 patch를 우선합니다.

## SpecKit 원칙
- 기능 추가나 큰 수정 전에는 기본적으로 SpecKit을 먼저 사용합니다.
- 요구사항은 `/speckit.specify``로 정리합니다.
- 구현 계획은 `/speckit.plan`으로 정리합니다.
- 작업 분해는 `/speckit.tasks`로 정리합니다.
- 바로 코드를 고치기보다 spec, plan, tasks를 먼저 명확히 합니다.

## 주행/개발 전제
- D455f depth와 perception 결과에는 노이즈가 있을 수 있습니다.
- global pose는 흔들릴 수 있으므로 절대적으로 신뢰하지 않습니다.
- path 진행 순서와 연속성을 중요하게 다룹니다.
- 복잡한 알고리즘보다 복구 가능하고 디버깅 쉬운 구조를 선호합니다.

## 코드 수정 규칙
- 먼저 실행 흐름과 root cause를 파악합니다.
- 왜 문제가 생겼는지 설명한 뒤 수정합니다.
- 무엇을 왜 바꿨는지 함께 설명합니다.
- 실차 테스트 기준의 검증 방법까지 제시합니다.