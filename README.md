# autoTAXI — CARLA + Autoware 자율주행 택시

CARLA 0.9.15의 Town03 지도에서 Autoware 1.9.0(ROS 2 Jazzy)으로 달리는 택시입니다.
RViz에서 승객과 목적지를 찍으면 승객 옆 갓길에 서서 태우고, 목적지까지 데려다줍니다.

조작 순서와 주행 중 명령은 [실행방법.md](실행방법.md)에 있습니다.

## 할 수 있는 것

- **택시**: 승객 위치(지도에 `P`)와 목적지 1~4개(`A`~`D`)를 찍고 호출합니다. 짧은 순서로 들르고 마지막 목적지에서 내려 줍니다.
- **갓길 정차**: 승객과 가까운 갓길을 고릅니다. 커브와 경사 구간도 지원합니다.
- **비 대응**: 비가 오면 갓길에 서고, 그치면 원래 목적지로 다시 출발합니다.
- **경로 계산**: 거리, 차량 수, 차선 변경 횟수로 비용을 계산합니다. 도로를 막으면 돌아갑니다.
- **회전교차로**: 도는 차에 양보하고 들어가며, 안쪽에서 차선을 바꿉니다.
- **장애물**: 앞차 추종, 정지 차량 회피, 사람 앞 정지. 차량과 사람은 라이다로만 인식합니다.
- **시나리오**: RViz 패널에서 차량 배치 5종을 골라 놓습니다([설명](docs/town03-scenarios.md)).

차 위치, 신호등 상태, 경로 비용의 차량 수는 CARLA에서 직접 읽습니다. 실제 도로용이 아닌 시뮬레이션 프로젝트입니다.

## 필요한 것

- Ubuntu 24.04, NVIDIA GPU(8 GB에서 확인)와 드라이버, Docker, NVIDIA Container Toolkit
- X11 또는 Xwayland 화면
- 디스크 여유 약 80 GB
- `sudo apt install git git-lfs python3 python3-yaml jq iproute2 x11-utils`

## 설치

### 1. 내려받기

점군 지도(257 MB)는 Git LFS로 받습니다.

```bash
git lfs install
git clone https://github.com/jongho1234/autoTAXI.git
cd autoTAXI
python3 scripts/maps/restore_project_maps.py --map-root "$HOME/autoware_data/maps"
```

마지막 명령은 파일을 검사한 뒤 지도를 복사합니다. 같은 자리에 다른 지도가 있으면 덮어쓰지 않고 멈춥니다.

### 2. Docker 이미지

```bash
docker pull carlasim/carla:0.9.15
docker build -f docker/autoware-carla/Dockerfile \
  -t self-driving-car/autoware-carla:1.9.0-readyfix docker/autoware-carla
docker build --target runtime -f docker/autoware-carla/Dockerfile.bootstrap \
  -t self-driving-car/autoware-carla:1.9.0-bootstrap docker/autoware-carla
```

### 3. 차량 인식 모델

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

### 4. CARLA 컨테이너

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

## 실행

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

### 시작이 안 될 때

| 증상 | 해결 |
|---|---|
| `carla.log`에 `Signal 11` | CARLA가 스스로 꺼진 것입니다. `docker stop carla_0915`와 `aw_interactive_persistent_...` 컨테이너를 내리고 다시 시작 |
| `Map missing or checksum mismatch` | `git lfs pull` |
| CenterPoint 체크섬 오류 | 설치 3번을 다시 실행 |

로그는 `logs/interactive-persistent-current/`에 있습니다.

## 폴더

| 폴더 | 내용 |
|---|---|
| `scripts/run` | 실행 스크립트, 택시·비·시나리오 관리 |
| `scripts/maps` | 실행할 때 지도를 고치고 검사하는 코드 |
| `src` | 경로 계산, 갓길 선택, 승객, 차량 제어 |
| `rviz_interactive_control` | RViz 패널과 지도 도구 |
| `third_party/v4_overlays` | 고친 Autoware 모듈 5개 |
| `config`, `launch` | 설정과 실행 구성 |
| `maps`, `data`, `assets` | 지도, 갓길 자료, 인식 모델 |
| `runtime-libs` | 고친 Autoware EKF 라이브러리(빌드된 파일) |

## 알려진 한계

- 교차로 바로 앞 같은 곳에서 비가 오면 갓길 대신 차선에 설 수 있습니다.
- 정지 차량 회피는 차 간격 45 m까지 확인했습니다. 35 m에서는 멈춘 적이 있습니다.
- 회전교차로에 약 8초 간격으로 차가 계속 돌면 들어가지 못하고 기다립니다.

## 출처와 라이선스

지도, Autoware 모듈, 인식 모델의 출처와 조건은 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)와 `licenses/`를 보세요.
