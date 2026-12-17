# autoTAXI — CARLA + Autoware 자율주행 택시

CARLA 0.9.15의 Town03에서 Autoware 1.9.0(ROS 2 Jazzy)으로 달리는 자율주행 택시 시뮬레이션입니다.
RViz에서 승객과 목적지를 찍으면 승객 옆 갓길에 서서 태우고, 목적지를 돌아 내려 줍니다. 가는 길에 정지 차량을 피하고, 사람 앞에서 멈추고, 비가 오면 정차했다가 그치면 다시 출발합니다.

Autoware를 그대로 실행하는 데 그치지 않고 **택시 서비스 계층을 직접 개발**하고, Town03에서 문제가 된 **Autoware 모듈 6개를 수정**했습니다.

![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)
![Autoware 1.9.0](https://img.shields.io/badge/Autoware-1.9.0-1565C0)
![CARLA 0.9.15](https://img.shields.io/badge/CARLA-0.9.15-E65100)
![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![C++17](https://img.shields.io/badge/C++-17-00599C?logo=cplusplus&logoColor=white)
![TensorRT](https://img.shields.io/badge/CenterPoint-TensorRT-76B900?logo=nvidia&logoColor=white)
![Docker](https://img.shields.io/badge/Docker-2496ED?logo=docker&logoColor=white)

## 실행 화면

왼쪽은 CARLA, 오른쪽은 같은 순간의 RViz입니다. 모두 실제 주행을 녹화한 것이며 실제보다 빠르게 재생됩니다.

**정지 차량 회피** — CenterPoint가 찾은 차량(파란 상자)을 보고 옆 차로로 지나갑니다.

![정지 차량 회피](docs/images/obstacle-avoidance.gif)

**승객 탑승** — 승객 옆에 서서 뒷문을 열고 태운 뒤 목적지 경로를 만듭니다.

![승객 탑승](docs/images/taxi-pickup.gif)

**보행자 앞 정지** — 경로 위 LiDAR 점군을 보고 멈추고, 사람이 사라지면 다시 출발합니다.

![보행자 앞 정지](docs/images/pedestrian-stop.gif)

<details><summary>RViz 전체 화면</summary>

![RViz 전체 화면](docs/images/rviz.png)

</details>

## 핵심 기능

| 기능 | 내용 |
|---|---|
| 택시 호출 | 승객 위치(`P`)와 목적지 1~4곳(`A`~`D`)을 지정하면 탑승, 방문 순서 계산, 주행, 하차까지 진행 |
| 갓길 정차 | 승객과 가까운 갓길 위치를 계산하고, 갓길이 없으면 가장 오른쪽 차로에 정차 |
| 동적 경로 | 거리, 차량 수, 차선 변경 횟수로 비용을 계산하고 통행이 막힌 도로를 우회 |
| 장애물 대응 | 앞차 추종, 정지 차량 회피와 원차선 복귀, 보행자 앞 정지 |
| 강우 대응 | 비가 오면 정차하고, 그치면 같은 목적지로 재출발 |
| 회전교차로 | 도는 차량에 양보하고 진입, 안쪽에서 차선 변경 |
| 경로 소유권 | 여러 기능이 동시에 경로를 바꾸지 못하게 요청을 하나로 제한 |
| 시나리오 | RViz 패널에서 차량 배치 5종을 선택하고 자동으로 판정 |

## 시스템 아키텍처

```mermaid
flowchart TB
  UI["RViz UI<br/>호출, 목적지, 시나리오"]
  subgraph TAXI["택시 서비스 계층 (직접 개발)"]
    PS["Passenger Service"]
    DJ["Dynamic Dijkstra Routing"]
    PO["Pull Over"]
    ODD["ODD Monitor (날씨)"]
    RO["Route Ownership"]
  end
  subgraph AW["Autoware 1.9.0"]
    MP["Mission Planner"]
    PER["Perception<br/>CenterPoint, 점군 처리"]
    LOC["Localization<br/>EKF Localizer"]
    PL["Planning<br/>Behavior Path Planner"]
    SO["Static Obstacle Avoidance"]
    MO["Planning<br/>속도, 정지, 궤적"]
    CT["Control"]
  end
  IF["CARLA-ROS 2 Interface"]
  SIM["CARLA Simulator<br/>Town03"]

  UI --> PS
  PS <--> DJ
  PS --> PO
  ODD --> PO
  PS --> RO
  PO --> RO
  DJ --> RO
  RO --> MP --> PL
  PL <--> SO
  PL --> MO --> CT --> IF -->|"차량 제어"| SIM
  LOC --> PL
  SIM -->|"LiDAR, IMU, 차속"| IF
  IF ==>|"LiDAR 점군"| PER
  IF -->|"IMU, 차속"| LOC
  PER ==>|"인식 차량"| PL
  PER ==>|"장애물 점군"| MO
  SIM -.->|"자차 위치"| LOC
  SIM -.->|"신호 상태"| MO
  SIM -.->|"도로별 차량 수"| DJ
  SIM -.->|"날씨"| ODD

  classDef carla fill:#FFE0B2,stroke:#E65100,color:#111111
  classDef stock fill:#E3F2FD,stroke:#1565C0,color:#111111
  classDef custom fill:#E8F5E9,stroke:#2E7D32,color:#111111
  classDef modified fill:#FCE4EC,stroke:#AD1457,color:#111111
  class SIM carla
  class MP,PER,MO,CT stock
  class UI,PS,DJ,PO,ODD,RO custom
  class IF,LOC,PL,SO modified
```

| 표시 | 의미 |
|---|---|
| 파랑 / 초록 / 분홍 / 주황 | Autoware 기본 모듈 / 직접 개발 / 수정한 모듈 / CARLA |
| 굵은 선 | 실제 LiDAR 점군으로 인식한 데이터 |
| 점선 | CARLA Ground Truth(시뮬레이터가 알려 주는 정답) |

**정답을 쓰는 부분:** 자차 위치, 신호 상태, 도로별 차량 수, 날씨.
**LiDAR로 인식하는 부분:** 주변 차량과 보행자 등 모든 장애물. CARLA 차량 ID나 위치는 쓰지 않습니다.

노드, 토픽, 시작 순서는 [docs/architecture.md](docs/architecture.md)에 있습니다.

## 주요 알고리즘

| 알고리즘 | 요약 |
|---|---|
| Dijkstra 경로 탐색 | 도로 비용 = 거리 + 1300 × 차량 수 ÷ max(도로 길이, 30 m) + 20 × 차선 변경 횟수 |
| 다중 목적지 순서 | 최대 4곳의 모든 방문 순서(24가지)를 비교해 전체 비용이 가장 작은 순서 선택 |
| 차선 변경 | Frenet 후보를 먼저 시도하고, 안전한 후보가 없으면 PathShifter 사용 |
| 정지 차량 회피 | 옆 차로 전체로 이동했다가 안전 거리를 확인하고 복귀 |
| 장애물 인식 | 차량은 CenterPoint, 분류되지 않은 물체는 경로 위 점군으로 판단해 정지 |
| 갓길 정차 | 연결된 갓길 구간에서 폭과 승객 거리를 따져 정차 위치 선택 |

수식, 파라미터, 실패 조건은 [docs/algorithms.md](docs/algorithms.md)에 있습니다.

## 직접 개발한 기능과 수정한 Autoware 모듈

**직접 개발**

| 기능 | 위치 |
|---|---|
| 승객 호출, 다중 목적지, 승하차 | `src/passenger`, `scripts/run/interactive_pose_manager.py` |
| 동적 Dijkstra 경로 | `src/dynamic_routing` |
| 갓길 탐색, 강우 정차와 재출발 | `src/pull_over` |
| 경로 요청 관리 | `src/route_ownership.py` |
| 운행 조건 감시 | `src/odd_monitor` |
| RViz 패널과 지도 도구 | `rviz_interactive_control` |
| 시나리오 배치, 통합 테스트 | `scripts/run/interactive_scenarios.py`, `tests` |

**수정한 Autoware 모듈**

| 모듈 | 기존 문제 | 수정 |
|---|---|---|
| Lane Change | 뒤로 가는 Frenet 후보 생성 | 역주행 후보 제거, Frenet 우선 사용, 변경 중 감속 |
| Behavior Path Planner | 경로가 끊기면 다음 경로를 만들지 못함 | 차선 재탐색 또는 정지, 회피와 차선 변경 동시 실행 방지 |
| Goal Planner | 다른 방향 차선을 현재 차선으로 선택 | 진행 방향 확인, 빈 경로 처리 |
| Start Planner | 출발 방향에 맞지 않는 원호 | 좌우 출발에 맞춰 계산 |
| Static Obstacle Avoidance | 차로 안에서만 비켜 감 | 옆 차로 전체로 회피한 뒤 복귀 |
| EKF Localizer | 측정값이 없는 주기에도 진단 수행 | 해당 주기의 진단 생략 |

원인, 수정 함수, 한계는 [docs/custom-autoware.md](docs/custom-autoware.md)에 있습니다.

## 테스트와 검증 결과

| 구분 | 결과 |
|---|---|
| 단위 테스트 (Python) | 602 통과, 2 예상된 실패(알려진 결함) |
| C++ 테스트 (차선 변경, RViz 패널) | 통과 |
| 통합 테스트 (CARLA 주행) | 9개 항목 중 8개 PASS, 시나리오 4는 2회 중 1회 FAIL. 충돌 0회 |

| 통합 테스트 | 결과 | 확인한 내용 |
|---|---|---|
| 시작 점검 | PASS | 노드 165개, LiDAR와 CenterPoint 10 Hz, 지도 체크섬 일치 |
| 시나리오 1. 회전교차 | PASS | 회전 차량 2대 사이로 통과, 약 53초 |
| 시나리오 2. 차량 40대 + 비 | PASS | 탑승, 강우 정차(차로), 재출발, 하차 |
| 시나리오 3. 장애물 회피 | PASS | 정지 차량 4대 회피, 원차선 복귀, 66초 |
| 시나리오 4. 56번 도로 | **2회 중 1회 FAIL** | 1회는 5대 통과, 1회는 3대를 지난 뒤 차로에 멈춰 도착하지 못함 |
| 시나리오 5. 9번 도로 | PASS | 정지 차량 5대 통과, 원차선 복귀 |
| 앞차 추종 | PASS | 4 m/s 차량을 23~27초간 추종 |
| 보행자 앞 정지 | PASS | 7.6 m 앞에서 정지 후 재출발 |
| 다중 목적지 택시 | PASS | 승객 탑승 후 목적지 2곳, 297초 |

- 통합 테스트는 항목마다 **1~2회 주행**한 결과입니다. 반복 성공률은 측정하지 않았습니다. 보행자와 다중 목적지 시험은 시험 도구의 문제로 처음에 실패해 도구를 고친 뒤 통과했습니다.
- **NOT_TESTED:** 긴급 제동(AEB) 단독 동작, 강우 시 갓길 정차의 자동 시험(두 번 모두 차로에 정차), 정답 위치를 쓰지 않는 주행, 다른 GPU 환경.
- 판정 기준과 이전 버전의 측정값은 [docs/validation.md](docs/validation.md), 실행 방법은 [tests/README.md](tests/README.md)에 있습니다.

```bash
./scripts/test/run_unit_tests.sh          # CARLA 불필요
./scripts/test/run_cpp_tests.sh           # CARLA 불필요
./scripts/test/run_integration_tests.sh   # 실행 중인 세션 필요
```

## 프로젝트 파일 구조

```text
autoTAXI/
├── src/                         경로 계산, 갓길, 승객, 경로 소유권
├── scripts/
│   ├── run/                     실행 스크립트, 택시·날씨·시나리오 관리
│   ├── maps/                    지도 복원과 보정
│   └── test/                    테스트 실행
├── rviz_interactive_control/    RViz 패널과 위치 선택 도구 (C++)
├── third_party/v4_overlays/     수정한 Autoware 모듈
├── runtime-libs/                수정한 EKF 라이브러리 (빌드된 파일)
├── config/, launch/             파라미터, 시나리오, 실행 구성
├── maps/, data/, assets/        지도, 갓길 자료, 인식 모델
├── docker/                      Autoware 실행 이미지
├── tests/                       단위·통합 테스트
├── validation/                  검토한 시험 결과
├── docs/                        기술 문서 (archive/는 이전 기록)
└── 실행방법.md                  조작과 시연 순서
```

## 설치 및 실행 방법

### 필요한 것

- Ubuntu 24.04, NVIDIA GPU(8 GB에서 확인)와 드라이버, Docker, NVIDIA Container Toolkit
- X11 또는 Xwayland 화면
- 디스크 여유 약 80 GB
- `sudo apt install git git-lfs python3 python3-yaml jq iproute2 x11-utils`

### 설치 1. 내려받기

점군 지도(257 MB)는 Git LFS로 받습니다.

```bash
git lfs install
git clone https://github.com/jongho1234/autoTAXI.git
cd autoTAXI
python3 scripts/maps/restore_project_maps.py --map-root "$HOME/autoware_data/maps"
```

마지막 명령은 파일을 검사한 뒤 지도를 복사합니다. 같은 자리에 다른 지도가 있으면 덮어쓰지 않고 멈춥니다.

### 설치 2. Docker 이미지

```bash
docker pull carlasim/carla:0.9.15
docker build -f docker/autoware-carla/Dockerfile \
  -t self-driving-car/autoware-carla:1.9.0-readyfix docker/autoware-carla
docker build --target runtime -f docker/autoware-carla/Dockerfile.bootstrap \
  -t self-driving-car/autoware-carla:1.9.0-bootstrap docker/autoware-carla
```

### 설치 3. 차량 인식 모델

TensorRT 엔진은 GPU마다 달라서 저장소에 없습니다. 쓸 컴퓨터에서 한 번 만듭니다.

```bash
docker run --rm --gpus all --network host -e ROS_DOMAIN_ID=77 \
  -v "$PWD/assets/models/centerpoint_tiny:/models:rw" \
  --entrypoint bash self-driving-car/autoware-carla:1.9.0-bootstrap -lc '
    source /opt/ros/jazzy/setup.bash; source /opt/autoware/setup.bash
    ros2 launch autoware_lidar_centerpoint lidar_centerpoint.launch.xml \
      model_name:=centerpoint_tiny model_path:=/models build_only:=true'
(cd assets/models/centerpoint_tiny && ls -l *.engine && sha256sum *.onnx *.engine *.yaml > SHA256SUMS)
```

`.engine` 파일이 2개 보여야 합니다. GPU나 드라이버를 바꾸면 다시 만드세요.

### 설치 4. CARLA 컨테이너

```bash
export XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
docker create --name carla_0915 --init --gpus all --privileged --network host \
  -e DISPLAY="${DISPLAY:-:0}" -e SDL_VIDEODRIVER=x11 \
  -e XAUTHORITY=/tmp/interactive.Xauthority \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$XAUTHORITY:/tmp/interactive.Xauthority:ro" \
  carlasim/carla:0.9.15 /bin/bash ./CarlaUE4.sh -vulkan -nosound \
  -quality-level=Low -windowed -ResX=640 -ResY=360 -norhithread \
  '-ExecCmds=t.MaxFPS 20,r.RHICmdBypass 1,r.RHICmdUseParallelAlgorithms 0'
```

### 실행

```bash
AUTOWARE_MAP_ROOT="$HOME/autoware_data/maps" CARLA_RENDER_MODE=gui \
INTERACTIVE_MAP=Town03 TOWN03_MAP_VARIANT=corrected_v4 INTERACTIVE_SIGNAL_MODE=carla \
EGO_VEHICLE_MODEL=vehicle.ford.crown INTERACTIVE_LOCALIZATION_MODE=carla_ground_truth \
./scripts/run/interactive_persistent_demo_v4.sh start
```

첫 실행은 `third_party/v4_overlays`와 RViz 패널을 빌드하느라 오래 걸립니다. 이때 인터넷이 필요합니다. 다음부터는 약 3분입니다.

```bash
./scripts/run/interactive_persistent_demo_v4.sh status   # 상태
./scripts/run/interactive_persistent_demo_v4.sh hold     # 차만 세우기
./scripts/run/interactive_persistent_demo_v4.sh stop     # 전체 종료
```

코드나 설정은 반드시 `stop`한 뒤에 고치세요. 켜진 상태에서 고치면 무결성 검사 때문에 이후 명령이 실패합니다.

조작과 시연 순서는 [실행방법.md](실행방법.md), 오류 해결은 [docs/troubleshooting.md](docs/troubleshooting.md)에 있습니다.

## 알려진 한계

- 실제 도로용이 아닙니다. 자차 위치, 신호, 날씨를 시뮬레이터 정답으로 받습니다.
- Town03 일부 도로에는 갓길이 없습니다. 이때는 차로에 정차합니다.
- 교차로나 회전교차로 근처에서 비가 오면 갓길이 아닌 차로에 설 수 있습니다. 우회전 직전에는 다시 출발하지 못한 사례가 있습니다.
- 정지 차량이 양쪽에 늘어선 도로(시나리오 4)에서 중간에 멈춘 뒤 움직이지 않은 사례가 있습니다. 원인은 아직 확인하지 못했습니다.
- 정지 차량 회피는 차 간격 45 m까지 확인했습니다. 35 m에서는 2회 중 1회 실패했습니다(이전 버전).
- 회전교차로에 차가 약 8초 간격으로 계속 돌면 진입하지 못하고 기다립니다(이전 버전).
- CARLA가 시작 중에 종료될 때가 있습니다(`Signal 11`).

## 출처 및 라이선스

- [Autoware](https://github.com/autowarefoundation/autoware)(Apache-2.0), [CARLA](https://github.com/carla-simulator/carla), Town03 지도, CenterPoint 모델의 출처와 조건은 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)와 [licenses/](licenses/)에 있습니다.
- 수정한 Autoware 모듈은 원본과 같은 Apache-2.0입니다.
- RViz 패널은 Apache-2.0입니다. 그 밖에 직접 작성한 코드의 라이선스는 아직 정하지 않았습니다.
