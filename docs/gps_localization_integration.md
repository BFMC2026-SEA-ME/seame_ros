# GPS (UWB) 로컬라이제이션 연동

대회에서 제공하는 UWB 로컬라이제이션 장치를 ROS 2 시스템에 연동하기 위한 변경사항 정리.

---

## 배경

BFMC 대회에서 제공하는 로컬라이제이션 장치는 UWB(Ultra-Wideband) 기반으로 차량 위치를 측정한다.
- 측위 주파수: 10Hz
- 최대 오차: 15cm 반경
- 출력 포맷: JSON `{"x": float, "y": float, "z": float, "quality": int}`
- `quality`: 신뢰도 (0~100%)

위치 데이터를 받는 경로는 두 가지다:

| 방식 | 경로 | 지연 | quality 포함 |
|---|---|---|---|
| USB Serial 직접 | UWB 장치 → `/dev/ttyUSB0` → 우리 노드 | 수십 ms | O |
| 서버 경유 | UWB 장치 → 대회 서버 → TCP → seame_brain | ~1초 | X |

USB Serial 직접 방식이 지연이 적고 quality 정보도 있어 채택.

---

## 변경 파일 목록

| 파일 | 변경 내용 |
|---|---|
| `src/perception/scripts/localization_serial_node.py` | **신규** — USB serial 읽기 → `/gps` 토픽 퍼블리시 |
| `src/perception/CMakeLists.txt` | 위 스크립트 install에 추가 |
| `launch/global_follow.launch.py` | serial 관련 launch 인자 추가, serial 노드 조건부 실행 |
| `seame_brain` (origin/main merge) | `PoseStamped` → `PoseWithCovarianceStamped` 버그 수정 포함 |

---

## 신규 노드: `localization_serial_node.py`

**위치:** `src/perception/scripts/localization_serial_node.py`

**역할:** USB serial 포트에서 UWB 위치 데이터를 읽어 ROS 2 토픽으로 퍼블리시.

### 퍼블리시 토픽

| 토픽 | 타입 | QoS |
|---|---|---|
| `/gps` | `geometry_msgs/PoseWithCovarianceStamped` | best_effort |

`frame_id`: `"map"`

### ROS 파라미터

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `serial_port` | `/dev/ttyUSB0` | USB serial 포트 경로 |
| `baud_rate` | `115200` | Baud rate |
| `quality_threshold` | `30` | 이 값 미만 quality는 퍼블리시 무시 |
| `gps_topic` | `/gps` | 퍼블리시할 토픽 이름 |
| `frame_id` | `map` | 메시지 header frame_id |

### quality → covariance 변환

```
sigma = 0.05 + (1.0 - quality / 100.0) * 0.35

quality 100 → sigma = 0.05m → cov = 0.0025
quality  50 → sigma = 0.225m → cov = 0.0506
quality   0 → sigma = 0.40m  → cov = 0.1600
```

covariance[0] (x), covariance[7] (y)에 설정. `laneLocalizerNode`가 이 값을 읽어 particle filter 가중치에 반영한다.

---

## launch 파일 변경 (`global_follow.launch.py`)

### 추가된 launch 인자

| 인자 | 기본값 | 설명 |
|---|---|---|
| `use_gps` | `false` | GPS 활성화 여부 (기존 인자, 이미 존재) |
| `serial_port` | `/dev/ttyUSB0` | USB 포트 경로 |
| `baud_rate` | `115200` | Baud rate |
| `quality_threshold` | `30` | 최소 quality 임계값 |

`use_gps:=true`일 때만 `localization_serial_node`가 실행된다.

### 사용 예시

```bash
# GPS 비활성화 (기존과 동일)
ros2 launch launch/global_follow.launch.py

# GPS 활성화 (기본 포트/설정)
ros2 launch launch/global_follow.launch.py use_gps:=true

# 포트/설정 변경
ros2 launch launch/global_follow.launch.py use_gps:=true serial_port:=/dev/ttyACM0 baud_rate:=9600
```

---

## GPS 데이터 흐름

```
UWB 장치 (USB Serial)
    ↓ JSON: {"x":1.2, "y":3.4, "z":0.0, "quality":87}
localization_serial_node.py
    ↓ geometry_msgs/PoseWithCovarianceStamped  →  /gps
    ├── laneLocalizerNode  (particle filter 위치 보정)
    └── global_planning    (경로 시작점 결정)
```

---

## 기존 연동 코드 (`laneLocalizerNode`)

`src/Params/LanePF.yaml`에 GPS 관련 파라미터가 이미 구현되어 있다.
`use_gps: false`가 기본값이며 launch 인자로 활성화한다.

주요 파라미터:

```yaml
use_gps: false                    # true로 바꾸면 GPS 퓨전 활성화
gps_topic: "/gps"
gps_position_sigma_m: 0.25        # 최소 sigma (serial 노드 covariance보다 작으면 이 값으로 clamp)
gps_relocalize_dist_m: 0.80       # 이 거리 이상 벗어나면 재초기화
gps_drift_guard_dist_m: 0.60      # drift 감지 거리
```

---

## seame_brain 버그 수정 (origin/main merge)

`seame_brain/Brain/src/data/TrafficCommunication/processTrafficCommunication.py`에서
서버로부터 받은 GPS를 `/gps`에 퍼블리시할 때 `PoseStamped`를 사용하고 있었다.
`laneLocalizerNode`가 `PoseWithCovarianceStamped`를 구독하므로 타입 불일치로 연결이 안 되는 버그였다.

`origin/main` (`c67460f edit gps data`)에서 수정 완료. `jk` 브랜치에 merge됨.

---

## 장치 연결 후 확인 절차

UWB 장치를 처음 연결하면 아래 순서로 확인한다.

```bash
# 1. 포트 확인
ls /dev/ttyUSB* /dev/ttyACM*

# 2. raw 데이터 확인 (포맷/baud rate 검증)
python3 -c "
import serial
s = serial.Serial('/dev/ttyUSB0', 115200, timeout=2)
for _ in range(10):
    print(s.readline())
"

# 3. 실행
ros2 launch launch/global_follow.launch.py use_gps:=true

# 4. 토픽 확인
ros2 topic echo /gps
ros2 topic hz /gps
```

### 확인이 필요한 사항

- [ ] 실제 baud rate (장치 스펙 확인 필요)
- [ ] 실제 JSON 키 이름 (`x`, `y`, `quality` 가정)
- [ ] UWB 좌표계와 맵 좌표계 원점/방향 일치 여부
