# Localization System - BFMC 2026

## 1. 하드웨어 개요

MDEK1001 UWB 모듈을 기반으로 한 실내 측위 시스템.  
경쟁 현장에서 차량 위에 물리적으로 장착되는 박스(280g) 형태로 제공된다.

| 구성 요소 | 역할 |
|---|---|
| **Anchor** | 트랙에 고정 배치, 기준 위치 제공 |
| **Tag** | 차량에 장착, Anchor와 통신하여 위치 계산 |
| **Gateway** | 네트워크 포지셔닝용 (우리는 미사용) |

> 전체 키트(12개 보드) 약 300 USD. Qorvo 모바일 앱으로 BLE를 통해 설정.

---

## 2. 기술 스펙

| 항목 | 공식 문서 값 | Brain 코드 적용값 |
|---|---|---|
| 위치 갱신 주파수 | 10 Hz | 20Hz 루프로 10Hz 패킷 손실 방지 |
| 오차 반경 | 최대 15 cm | quality → sigma = 0.05 + (1 - q/100) × 0.35 m |
| 지연 | ~1 초 | rx_time 기준 타임스탬프로 보정 |
| 브로드캐스트 주파수 범위 | 0.2 - 5 Hz (LiveTraffic 서버) | - |

---

## 3. 데이터 흐름 아키텍처

```
[UWB Tag]
    │ UART / Serial
    ▼
[Small Device (로컬라이제이션 박스)]
    │ 무선 (Wi-Fi 등)
    ▼
[TrafficCommunicationServer]
    │ TCP (port 5000)
    ▼
[차량 - threadUWBSerial / threadTrafficDataCollector]
    │
    ▼
[ROS2 /gps topic] → PF / 경로 계획
```

> 공식 방식: Gateway가 아닌 Tag에서 직접 serial 출력을 읽어 서버로 전송.

---

## 4. 서버로부터 수신하는 데이터 (차량 ← 서버)

### 4-1. GPS 위치 (UWB Tag 직접 serial 수신)

장치: `/dev/ttyUSB0`, baud: `115200`

```json
{"x": 1.23, "y": 4.56, "z": 0.0, "quality": 85}
```

| 필드 | 단위 | 설명 |
|---|---|---|
| `x`, `y` | m | 트랙 좌표계 기준 위치 |
| `z` | m | 높이 (일반적으로 0) |
| `quality` | % (0~100) | 측위 신뢰도 |

**quality 필터링**: `UWB_SERIAL_QUALITY_THRESHOLD` (기본값 30%) 미만은 폐기  
**covariance 변환**: `sigma = 0.05 + (1 - quality/100) × 0.35`  
→ quality 100% → sigma 0.05m, quality 0% → sigma 0.40m

**ROS publish 토픽**: `/gps` (`geometry_msgs/PoseWithCovarianceStamped`, frame: `map`)

### 4-2. 다른 차량 GPS (TCP 수신)

서버에서 다른 차량 위치가 TCP로 수신됨.

```json
{"device": "car", "id": 3, "x": 2.5, "y": 7.1}
```

**ROS publish 토픽**: `/gps` (같은 토픽, car_id 필터 적용 가능)  
환경변수: `TRAFFIC_GPS_CAR_ID` (기본: 0)

### 4-3. 신호등 상태 (TCP/UDP 수신)

```json
{"device": "semaphore", "id": 0, "state": "red", "x": 1.0, "y": 1.0}
```

| color 값 | 상태 |
|---|---|
| 0 | red |
| 1 | yellow |
| 2 | green |
| 3 | off |

**ROS publish 토픽**: `/traffic_color` (`std_msgs/String`)

---

## 5. 서버로 송신하는 데이터 (차량 → 서버, LiveTraffic)

모두 1 Hz로 전송. TCP JSON 포맷 (`\n` 구분).

### devicePos - 차량 위치

```python
shared_memory.insert("devicePos", [x, y])  # meters
```
```json
{"reqORinfo": "info", "type": "devicePos", "value1": 12.3, "value2": 6.9}
```

### deviceSpeed - 차량 속도

```python
shared_memory.insert("deviceSpeed", [speed_cms])  # cm/s
```
```json
{"reqORinfo": "info", "type": "deviceSpeed", "value1": 8.1}
```

소스: `/wheel_encoder` 토픽 (Vector3Stamped.vector.y, m/s → × 100 = cm/s)

### deviceRotation - 차량 회전

```python
shared_memory.insert("deviceRot", [degrees])  # 0~360, 시계방향, 시작점 기준 0도
```
```json
{"reqORinfo": "info", "type": "deviceRot", "value1": 191.0}
```

소스: `/global_pose` 토픽 (PoseStamped quaternion → clockwise yaw)

### historyData - 감지된 장애물/표지판

```python
shared_memory.insert("historyData", [event_id, x, y])
```
```json
{"reqORinfo": "info", "type": "historyData", "value1": 2, "value2": 7.2, "value3": 3.8}
```

obstacle 토픽: `/obstacle_roi/event_xy` (`std_msgs/String`, 포맷: `"CLASS_NAME,x,y"`)

#### event_id 테이블

| ID | 설명 | 코드 내 키 |
|---|---|---|
| 1 | 정지 표지판 | `STOPSIGN` |
| 2 | 우선 표지판 | `PRIORITY` |
| 3 | 주차 표지판 | `PARK` |
| 4 | 횡단보도 표지판 | `CROSSWALK` |
| 5 | 고속도로 입구 | `HIGHWAYENTRANCE` |
| 6 | 고속도로 출구 | `HIGHWAYEXIT` |
| 7 | 로터리 표지판 | `ROUNDABOUT` |
| 8 | 일방통행 표지판 | `ONEWAY` |
| 9 | 진입 금지 표지판 | `NOENTRY` |
| 10 | 주차된 차량 | `CAR` |
| 11 | 횡단보도 위 보행자 | `PEDESTRIAN_ON_CROSSWALK` |
| 12 | 도로 위 보행자 | `PEDESTRIAN_ON_ROAD` |
| 13 | 도로 장애물 | `BLOCK` |
| 14 | 신호등 | `LIGHTS` |
| 15 | 안개 | `FOG` |
| 16 | 터널 | `TUNNEL` |
| 17 | 램프 | `RAMP` |

---

## 6. Brain 코드 구조

```
src/data/TrafficCommunication/
├── processTrafficCommunication.py   # 메인 프로세스 (WorkerProcess)
│   ├── threadTrafficDataCollector   # ROS 구독 + TCP 송신 + GPS 수신
│   └── threadUWBSerial              # USB serial로 UWB Tag 직접 읽기
├── threads/
│   ├── tcpClient.py                 # Legacy: Twisted TCP 클라이언트
│   ├── udpListener.py               # Legacy: UDP 서버 탐색 (port 9000)
│   └── threadTrafficCommunication.py
└── useful/
    ├── sharedMem.py                 # 차량 → 서버 공유 메모리 (ring buffer, size 20)
    ├── periodicTask.py              # 1Hz 주기 서버 전송
    └── keyDealer.py                 # 공개키 검증
```

### 관련 환경변수

| 환경변수 | 기본값 | 설명 |
|---|---|---|
| `UWB_SERIAL_ENABLE` | `0` | UWB serial 스레드 활성화 |
| `UWB_SERIAL_PORT` | `/dev/ttyUSB0` | UWB 장치 포트 |
| `UWB_SERIAL_BAUD` | `115200` | Baud rate |
| `UWB_SERIAL_QUALITY_THRESHOLD` | `30` | 최소 quality (%) |
| `TRAFFIC_TCP_HOST` | `192.168.86.39` | 서버 IP |
| `TRAFFIC_TCP_PORT` | `5000` | 서버 TCP 포트 |
| `TRAFFIC_GPS_CAR_ID` | `0` | 수신할 차량 ID 필터 |
| `TRAFFIC_GPS_TOPIC` | `/gps` | GPS publish 토픽 |
| `TRAFFIC_LEGACY_ENABLE` | `0` | Legacy Twisted 스택 활성화 |

---

## 7. 실행 방법

```bash
# 테스트 (시뮬레이션 서버 사용)
python3 src/data/TrafficCommunication/processTrafficCommunication.py
# → publickey_server_test.pem 사용 (기본값)

# 실제 대회
# processTrafficCommunication.py line 1496:
# self.filename = "src/data/TrafficCommunication/useful/publickey_server.pem" 으로 변경
```

---

## 8. 디지털 맵 (GraphML)

- 노드: 각 노드는 레인 중앙에 위치, 인접 노드 간격 ~30cm
- 연결: `dotted=TRUE` (점선, 차선 변경 가능), `FALSE` (실선)
- 교차로: 3-way → 같은 좌표에 3개 노드(A1/A2/A3), 4-way → 4개 노드

```
노드 속성: id, x(m), y(m)
연결 속성: id_1, id_2, dotted(bool)
```
