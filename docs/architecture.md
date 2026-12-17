# 시스템 아키텍처

CARLA 0.9.15의 Town03에서 Autoware 1.9.0(ROS 2 Jazzy)을 구동하고, RViz에서 택시를 호출하는 시스템의 구조를 설명합니다.

- **기준 실행**: `scripts/run/interactive_persistent_demo_v4.sh start`를 환경 변수 없이 실행한 Town03 `corrected_v4` 구성입니다.
- **확인 방법**: 소스 코드를 기준으로 쓰고, 2026-12-17에 실행 중인 시스템의 ROS 2 그래프를 한 번 저장해 대조했습니다. 차량이 정지해 있던 시점의 기록이므로 주행 중에만 나타나는 노드는 들어 있지 않습니다.
- **관련 문서**: 수정한 Autoware 모듈의 상세 내용은 [custom-autoware.md](custom-autoware.md)에 있습니다.

## 1. 실행 구성

### 컨테이너와 호스트

| 위치 | 이름 | 역할 |
|---|---|---|
| 호스트 | `interactive_persistent_demo_v4.sh` | 사전 검사, 지도와 설정 준비, 컨테이너 시작과 종료, 주행 명령 실행 |
| 호스트 | `interactive_ui_command_server.sh` | RViz 패널이 파일로 남긴 명령을 읽어 위 스크립트를 실행 |
| 컨테이너 | `carla_0915` (`carlasim/carla:0.9.15`) | CARLA 서버 |
| 컨테이너 | `aw_interactive_persistent_<시각>` (`self-driving-car/autoware-carla:1.9.0-bootstrap`) | Autoware, RViz, 직접 개발한 ROS 2 노드 |

두 컨테이너는 기본적으로 호스트 네트워크를 쓰며, ROS 2 통신은 Cyclone DDS와 `ROS_DOMAIN_ID=37`을 사용합니다. 저장소는 Autoware 컨테이너의 `/project`에 읽기 전용으로, 세션 로그 폴더는 `/interactive_logs`에 읽기·쓰기로 연결됩니다.

### Autoware 컨테이너의 주요 프로세스

| 프로세스 | 역할 | 기본 실행 |
|---|---|---|
| `persistent_carla_interface.py` | CARLA와 ROS 2를 연결하고 시뮬레이션 시간을 진행 | 예 |
| `carla_traffic_manager.py` | 주변 차량의 자동 주행(Traffic Manager) | 예 |
| `follow_ego_camera.py` | CARLA 화면이 자차를 따라가게 함 | 예 |
| `dynamic_route_node.py` | Dijkstra 경로 탐색, 패널용 도로망 생성 | 예 |
| `route_segments` (C++) | 탐색 경로가 Autoware 지도에서 유효한지 확인 | 예, 위 노드가 빌드 후 실행 |
| `carla_ground_truth_localization.py` | CARLA 자세를 Autoware 위치 입력으로 변환 | 예 |
| `unrecognized_obstacle_points.py` | 인식된 차량의 점을 뺀 장애물 점군 발행 | 예 |
| `interactive_pose_manager.py` | 출발지, 목적지, 승객 호출, 강우 대응 관리 | 예 |
| `publish_carla_signals.py` | CARLA 신호등 상태 발행 | 예 |
| `interactive_pedestrian_tool.py` | RViz에서 배치한 보행자와 차량을 CARLA에 생성 | 예 |
| `weather_odd_monitor.py` | 날씨가 ODD 범위 안인지 발행 | 예 |
| `interactive_scenarios.py` | RViz 시나리오 실행 | 예 |
| `interactive_collision_guard.py`, `interactive_drive_trace.py` | 충돌 감시, 주행 기록 | 주행 명령마다 |
| `gui_weather_executor.py` | 강우 시 갓길 정차와 재출발 | 자율주행 중 비가 올 때만 |

시뮬레이션 시간은 CARLA 인터페이스만 진행시킵니다. 동기 모드에서 한 단계는 0.05초입니다.

### 시작 순서

1. 실행 환경을 검사합니다. 재사용할 수 있는 세션이 있으면 그 세션을 계속 씁니다.
2. 제한속도, 주차 차로, 신호 정보를 반영한 Lanelet2 지도와 Autoware 설정을 준비합니다.
3. CARLA를 시작하고, 수정한 Autoware 모듈을 빌드합니다. 이전 빌드 결과는 캐시로 남습니다.
4. Autoware 컨테이너를 만들고 Town03을 불러온 뒤 Traffic Manager, CARLA 인터페이스 순서로 시작합니다.
5. 센서 토픽을 확인하고 RViz 패널을 빌드한 다음 Dijkstra 노드를 시작합니다.
6. 미인식 점군 노드를 시작하고 Autoware와 RViz를 실행합니다. 위치 추정이 준비될 때까지 기다린 뒤 모델과 수정 모듈이 실제로 로드됐는지 확인합니다.
7. Pose Manager, 신호 발행, 배치 도구, 날씨 감시, 시나리오, 명령 처리기 순서로 시작합니다.

## 2. 전체 구조

선 모양은 데이터의 출처를 나타냅니다.

- **점선**: CARLA 정답값(Ground Truth)
- **굵은 선**: 실제 LiDAR 점군과 그 인식 결과
- **가는 실선**: 그 밖의 명령과 데이터

```mermaid
flowchart TB
  RVIZ["RViz 사용자 인터페이스<br/>택시 호출, 목적지, Drive, Stop"]
  CARLA["CARLA Simulator 0.9.15<br/>Town03_Opt"]

  subgraph APP["택시 서비스 계층"]
    PM["Passenger Service<br/>interactive_pose_manager"]
    DIJ["Dynamic Dijkstra Routing<br/>experimental_dynamic_route"]
    OWN["Route Ownership<br/>경로 요청 잠금과 소유권 확인"]
    PULL["Pull Over<br/>승하차 정차 위치, 강우 갓길 정차"]
    ODD["ODD Monitor<br/>기본은 날씨 상태만 발행"]
  end

  subgraph BRG["CARLA-ROS 2 연결"]
    IF["CARLA-ROS 2 Interface<br/>persistent_carla_interface"]
    SENSOR["LiDAR 및 센서 데이터<br/>LiDAR, IMU, 차속"]
    GTLOC["Ground Truth 위치 변환<br/>carla_ground_truth_localization"]
    SIG["신호 상태 발행<br/>publish_carla_signals"]
  end

  subgraph AW["Autoware 1.9.0"]
    PER["Autoware Perception<br/>CenterPoint, 추적, 예측, 지면 제거"]
    UNREC["미인식 장애물 점군<br/>unrecognized_obstacle_points"]
    LOC["Localization<br/>EKF Localizer"]
    MISSION["Mission Planner<br/>AD API routing"]
    BPP["Planning: Behavior Path Planner<br/>차선 변경, 출발, 목적지 정차"]
    AVOID["Static Obstacle Avoidance<br/>정지 차량 회피"]
    PLAN["Planning: 속도 및 궤적<br/>신호, 횡단보도, 장애물 정지"]
    CTRL["Control<br/>궤적 추종, Command Gate"]
  end

  RVIZ -->|"호출, 출발지, 목적지"| PM
  PM -->|"호출 상태"| RVIZ
  PM -->|"승하차 위치, 강우 정차 요청"| PULL
  PULL -->|"정차 목표"| OWN
  PM -->|"경로 요청"| OWN
  PM <-->|"첫 경로 계산 (JSON 파일)"| DIJ
  DIJ -->|"재경로 요청"| OWN
  OWN -->|"set_route, change_route"| MISSION
  ODD -->|"날씨 상태 (강우 처리 시)"| PULL

  MISSION -->|"route"| BPP
  BPP <-->|"모듈 실행"| AVOID
  BPP -->|"path_with_lane_id"| PLAN
  PLAN -->|"trajectory"| CTRL
  CTRL -->|"제어 명령"| IF
  IF -->|"차량 제어"| CARLA

  CARLA --> SENSOR
  SENSOR --> IF
  IF ==>|"LiDAR 점군"| PER
  PER ==>|"인식 객체"| BPP
  PER ==>|"장애물 점군"| UNREC
  UNREC ==>|"미인식 점군"| PLAN
  IF -->|"IMU, 차속"| LOC
  LOC -->|"kinematic_state"| BPP
  LOC -->|"kinematic_state"| CTRL

  IF -.->|"Ground Truth 차량 자세"| GTLOC
  GTLOC -.->|"Ground Truth 위치"| LOC
  CARLA -.->|"Ground Truth 신호"| SIG
  SIG -.->|"신호 상태"| PLAN
  CARLA -.->|"Ground Truth 차량 수"| DIJ
  CARLA -.->|"Ground Truth 날씨"| ODD
  CARLA -.->|"Ground Truth 날씨, 정차 확인"| PM

  classDef carla fill:#FFE0B2,stroke:#E65100,color:#111111
  classDef stock fill:#E3F2FD,stroke:#1565C0,color:#111111
  classDef custom fill:#E8F5E9,stroke:#2E7D32,color:#111111
  classDef modified fill:#FCE4EC,stroke:#AD1457,color:#111111

  class CARLA,SENSOR carla
  class PER,MISSION,PLAN,CTRL stock
  class RVIZ,PM,DIJ,OWN,PULL,ODD,GTLOC,SIG,UNREC custom
  class IF,LOC,BPP,AVOID modified
```

| 색 | 구분 | 해당 구성요소 |
|---|---|---|
| 주황 | CARLA | 시뮬레이터와 센서 |
| 파랑 | 기존 Autoware 기능 | 인식, Mission Planner, 속도 및 궤적 계획, 제어 |
| 초록 | 직접 개발 | 택시 서비스, Dijkstra, Route Ownership, Pull Over, ODD Monitor, 정답값 변환 노드, RViz 패널 |
| 분홍 | 수정한 Autoware 모듈 | CARLA 인터페이스, EKF Localizer, Behavior Path Planner, 정지 장애물 회피 |

그림을 읽을 때 알아둘 점은 다음과 같습니다.

- **파랑으로 표시한 모듈도 설정은 다릅니다.** 코드는 그대로지만 장애물 정지 거리, 신호 정지 여유, 종방향 제어 등의 파라미터를 Town03에 맞게 바꿉니다.
- **Behavior Path Planner는 본체 외에 네 모듈을 수정했습니다.** 차선 변경, 출발, 목적지 정차, 정지 장애물 회피입니다.
- **RViz는 기존 프로그램에 직접 개발한 패널과 도구를 더한 것입니다.**
- **Route Ownership과 Pull Over는 독립 노드가 아닙니다.** Pose Manager, Dijkstra 노드, 강우 실행기가 불러 쓰는 Python 모듈입니다.

### Route Ownership

여러 프로그램이 동시에 경로를 바꾸지 못하게 막는 장치입니다. 경로 요청은 `src/route_ownership.py`의 `send_route`를 거칩니다.

- 요청자는 `gui`, `dijkstra`, `weather`, `passenger`, `preferred`로 구분합니다.
- 세션 폴더의 `mode-coordinator.json`을 파일 잠금으로 보호하며, 앞선 요청의 결과가 확정되지 않았거나 정지 명령으로 세대 번호(epoch)가 바뀌면 새 요청을 거부합니다.
- 발행된 `/planning/mission_planning/route`의 UUID로 실제 적용 여부를 확인합니다.
- 이 보호는 저장소의 프로그램에만 적용됩니다. 외부 ROS 2 클라이언트가 Autoware 서비스를 직접 호출하는 것은 막지 못합니다.

## 3. 택시 호출 한 건의 흐름

```mermaid
sequenceDiagram
  actor U as 사용자
  participant R as RViz 패널
  participant M as Pose Manager
  participant H as 호스트 명령 처리기
  participant D as Dijkstra 탐색
  participant A as Autoware
  participant C as CARLA

  U->>R: 승객 위치와 목적지(최대 4곳) 선택, 호출
  R->>M: /interactive/passenger/request
  M->>H: ui-command.request 파일에 hold 기록
  H->>A: change_to_stop
  A-->>M: 정지 모드와 속도 확인 (HOLD)
  M->>C: 대기 승객 NPC 생성
  M->>M: 승차 정차 위치 탐색 (갓길 우선, 없으면 최우측 차로)
  M->>A: 필요하면 clear_route, 이어서 set_route_points
  A-->>M: /planning/mission_planning/route
  M->>H: ui-command.request 파일에 drive 기록
  H->>H: 경로 검사, 충돌 감시 시작
  H->>A: change_to_autonomous
  A->>C: 제어 명령 (CARLA-ROS 2 Interface 경유)
  opt 더 나은 경로가 있고 재경로 조건을 만족
    C-->>D: 도로별 차량 수 (Ground Truth)
    D->>A: change_route
  end
  A-->>M: RouteState ARRIVED
  M->>A: change_to_stop
  M->>C: 정지 확인, 뒷문 열기, NPC 제거, 뒷문 닫기
  opt 목적지 2곳 이상
    M->>M: Dijkstra 거리로 방문 순서 전체 비교
  end
  loop 남은 목적지마다
    M->>A: 경로 요청 후 같은 절차로 주행과 정차
    M->>C: 문 동작, 마지막 목적지에서는 하차 NPC 표시
  end
  M-->>R: /interactive/passenger/status (COMPLETED)
```

- **버튼 명령은 파일로 전달됩니다.** 패널과 Pose Manager는 `ui-command.request`에 명령을 쓰고, 호스트의 명령 처리기가 실행합니다. 주행 요청은 정지 상태, 경로, 궤적, 날씨 검사를 통과해야 Autoware에 전달됩니다.
- **승객 이동의 첫 경로는 Autoware Mission Planner가 계산합니다.** 요청에는 `set_route_points`를 씁니다. Dijkstra가 첫 경로를 직접 정하는 것은 RViz에서 일반 차로를 목적지로 찍은 경우이며, 이때는 `set_route`를 씁니다.
- **주행 중 재경로는 조건을 모두 만족할 때만 요청합니다.** Dijkstra 노드가 `change_route`를 호출합니다.
- **승하차는 가상 동작입니다.** NPC가 걸어서 타거나 내리지 않고, 문이 열린 동안 제거되거나 생성됩니다.

## 4. 토픽과 서비스

**실측** 열은 저장한 ROS 2 그래프와 대조한 결과입니다.

- **확인**: 발행자와 구독자가 모두 보임
- **조건부**: 특정 상황이나 설정에서만 연결됨
- **코드**: 코드로만 확인함. 저장한 그래프가 토픽마다 구독자를 8개까지만 담고 이름에 `debug`가 든 토픽을 싣지 않았기 때문

메시지 형식의 `/msg/`와 `/srv/`는 줄여 썼습니다.

### CARLA 인터페이스와 센서

기본 토픽을 발행하는 코드는 이미지에 설치된 `autoware_carla_interface` 패키지에 있습니다. 저장소에는 이를 확장하는 진입점과 센서 설정이 있습니다.

| 토픽 | 형식 | 발행 | 구독 | 소스 파일 | 실측 |
|---|---|---|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | CARLA 인터페이스 | 전체 노드 | `scripts/run/persistent_carla_interface.py` | 확인 |
| `/sensing/lidar/top/pointcloud_before_sync` | `sensor_msgs/PointCloud2` | CARLA 인터페이스 | `crop_box_filter_self` | `config/candidates/town03_front_vehicle_long_range_lidar.yaml` | 확인 |
| `/sensing/gnss/pose_with_covariance` | `geometry_msgs/PoseWithCovarianceStamped` | CARLA 인터페이스 | `carla_ground_truth_localization`, `pose_initializer` | `scripts/run/carla_ground_truth_localization.py` | 확인 |
| `/sensing/imu/tamagawa/imu_raw` | `sensor_msgs/Imu` | CARLA 인터페이스 | `imu_corrector` | 위 LiDAR 설정과 같은 파일 | 확인 |
| `/sensing/camera/CAM_FRONT/image_raw` | `sensor_msgs/Image` | CARLA 인터페이스 | 없음 | 위 LiDAR 설정과 같은 파일 | 발행만 확인 |
| `/vehicle/status/velocity_status` | `autoware_vehicle_msgs/VelocityReport` | CARLA 인터페이스 | `vehicle_velocity_converter`, 자동 긴급 제동 | 설치 패키지 | 확인 |
| `/control/command/control_cmd` | `autoware_control_msgs/Control` | `vehicle_cmd_gate` | CARLA 인터페이스, `raw_vehicle_cmd_converter` | `launch/town01_persistent_bridge.launch.py` | 확인 |
| `/control/command/actuation_cmd` | `tier4_vehicle_msgs/ActuationCommandStamped` | `raw_vehicle_cmd_converter` | CARLA 인터페이스 | `launch/town01_persistent_bridge.launch.py` | 확인 |
| `/control/command/gear_cmd` | `autoware_vehicle_msgs/GearCommand` | `vehicle_cmd_gate` | CARLA 인터페이스 | `scripts/run/bridge_spawn_hold.py` | 확인 |

### 위치 추정과 인식

| 토픽 | 형식 | 발행 | 구독 | 소스 파일 | 실측 |
|---|---|---|---|---|---|
| `/localization/pose_estimator/pose_with_covariance` | `geometry_msgs/PoseWithCovarianceStamped` | `carla_ground_truth_localization` | `ekf_localizer` | `scripts/run/carla_ground_truth_localization.py` | 확인 |
| `/localization/kinematic_state` | `nav_msgs/Odometry` | `stop_filter` | 제어, AD API | Autoware | 확인 |
| `/localization/kinematic_state` | `nav_msgs/Odometry` | `stop_filter` | Pose Manager, Dijkstra 노드, 미인식 점군 노드 | `scripts/run/interactive_pose_manager.py` 등 | 코드 |
| `/perception/object_recognition/detection/centerpoint/objects` | `autoware_perception_msgs/DetectedObjects` | `lidar_centerpoint` | `multi_object_tracker` | `launch/town01_interactive_mission.launch.xml` | 확인 |
| `/perception/object_recognition/tracking/objects` | `autoware_perception_msgs/TrackedObjects` | `multi_object_tracker` | `map_based_prediction`, 미인식 점군 노드 | `scripts/run/unrecognized_obstacle_points.py` | 확인 |
| `/perception/object_recognition/objects` | `autoware_perception_msgs/PredictedObjects` | `map_based_prediction` | `behavior_path_planner`, `behavior_velocity_planner`, 자동 긴급 제동 | Autoware | 확인 |
| `/perception/obstacle_segmentation/pointcloud` | `sensor_msgs/PointCloud2` | 점군 필터 | 미인식 점군 노드, 자동 긴급 제동 | `scripts/run/unrecognized_obstacle_points.py` | 확인 |
| `/perception/obstacle_segmentation/unrecognized_pointcloud` | `sensor_msgs/PointCloud2` | 미인식 점군 노드 | `behavior_velocity_planner`, `motion_velocity_planner` | `scripts/run/prepare_carla_ground_truth_launch.py` | 확인 |
| `/perception/traffic_light_recognition/traffic_signals` | `autoware_perception_msgs/TrafficLightGroupArray` | `carla_ground_truth_traffic_signals` | 계획, 예측 | `scripts/run/publish_carla_signals.py` | 확인 |
| `/perception/object_recognition/detection/carla_ground_truth/objects` | `autoware_perception_msgs/DetectedObjects` | CARLA 인터페이스 | `multi_object_tracker` | `scripts/run/persistent_carla_interface.py` | 조건부, 기본 비활성 |

### 경로와 운전 모드

| 토픽 또는 서비스 | 형식 | 발행 또는 호출 | 구독 또는 제공 | 소스 파일 | 실측 |
|---|---|---|---|---|---|
| `/api/routing/set_route_points` (서비스) | `autoware_adapi_v1_msgs/SetRoutePoints` | Pose Manager | AD API routing | `scripts/run/interactive_pose_manager.py` | 서버 확인 |
| `/api/routing/set_route` (서비스) | `autoware_adapi_v1_msgs/SetRoute` | Pose Manager | AD API routing | `scripts/run/interactive_pose_manager.py` | 서버 확인 |
| `/api/routing/change_route` (서비스) | `autoware_adapi_v1_msgs/SetRoute` | Dijkstra 노드 | AD API routing | `src/dynamic_routing/autoware_reroute.py` | 서버 확인 |
| `/api/routing/clear_route` (서비스) | `autoware_adapi_v1_msgs/ClearRoute` | Pose Manager, 강우 실행기 | AD API routing | `scripts/run/interactive_pose_manager.py` | 서버 확인 |
| `/planning/set_waypoint_route` (서비스) | `autoware_planning_msgs/SetWaypointRoute` | 강우 실행기 | `route_selector` | `scripts/run/gui_weather_executor.py` | 서버 확인, 호출은 조건부 |
| `/planning/set_lanelet_route` (서비스) | `autoware_planning_msgs/SetLaneletRoute` | 강우 실행기 | `route_selector` | `scripts/run/gui_weather_executor.py` | 서버 확인, 호출은 조건부 |
| `/api/operation_mode/change_to_autonomous`, `change_to_stop` (서비스) | `autoware_adapi_v1_msgs/ChangeOperationMode` | `mode_command.py`, Pose Manager | AD API operation mode | `scripts/run/mode_command.py` | 서버 확인 |
| `/api/routing/state` | `autoware_adapi_v1_msgs/RouteState` | AD API routing | Pose Manager, Dijkstra 노드, 시나리오 노드 | `scripts/run/interactive_pose_manager.py` | 확인 |
| `/api/operation_mode/state` | `autoware_adapi_v1_msgs/OperationModeState` | AD API operation mode | CARLA 인터페이스, Dijkstra 노드 | `scripts/run/bridge_spawn_hold.py` | 확인 |
| `/planning/mission_planning/route` | `autoware_planning_msgs/LaneletRoute` | `mission_planner` | Dijkstra 노드, Pose Manager | `src/route_ownership.py` | 확인 |
| `/planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id` | `autoware_internal_planning_msgs/PathWithLaneId` | `behavior_path_planner` | `behavior_velocity_planner`, Pose Manager | `third_party/v4_overlays/bpp-recovery/src/behavior_path_planner_node.cpp` | 확인 |
| `/planning/scenario_planning/modified_goal` | `autoware_planning_msgs/PoseWithUuidStamped` | `behavior_path_planner` | `mission_planner`, Pose Manager | `scripts/run/interactive_pose_manager.py` | 확인 |
| `/planning/trajectory` | `autoware_planning_msgs/Trajectory` | `planning_validator` | 제어, Dijkstra 노드, Pose Manager | `src/dynamic_routing/autoware_reroute.py` | 확인 |
| `/control/autoware_operation_mode_transition_manager/debug_info` | `autoware_operation_mode_transition_manager/OperationModeTransitionManagerDebug` | 운전 모드 전환 관리자 | CARLA 인터페이스, Pose Manager | `scripts/run/bridge_spawn_hold.py` | 코드 |

### RViz와 택시 서비스

| 토픽 | 형식 | 발행 | 구독 | 소스 파일 | 실측 |
|---|---|---|---|---|---|
| `/interactive/passenger/request`, `cancel` | `std_msgs/String` (JSON) | RViz 패널 | Pose Manager | `rviz_interactive_control/src/passenger_control.cpp` | 확인 |
| `/interactive/passenger/status` | `std_msgs/String` (JSON) | Pose Manager | RViz 패널 | `scripts/run/interactive_pose_manager.py` | 확인 |
| `/interactive/passenger/pickup_pose`, `dropoff_pose` | `geometry_msgs/PoseStamped` | RViz 위치 선택 도구 | RViz 패널 | `rviz_interactive_control/src/passenger_pose_tool.cpp` | 조건부, 도구 선택 시 발행 |
| `/interactive/start_pose` | `geometry_msgs/PoseWithCovarianceStamped` | RViz | Pose Manager | `launch/town01_interactive_mission.launch.xml` | 확인 |
| `/interactive/goal_pose` | `geometry_msgs/PoseStamped` | RViz | Pose Manager | `launch/town01_interactive_mission.launch.xml` | 확인 |
| `/interactive/pedestrian/placement`, `/interactive/vehicle/placement` | `autoware_simulation_msgs/SimulatedObject` | RViz | `interactive_pedestrian_tool_bridge` | `scripts/run/interactive_pedestrian_tool.py` | 확인 |
| `/pull_over_manager/shoulder_preview` | `visualization_msgs/MarkerArray` | Pose Manager | RViz | `scripts/run/prepare_interactive_rviz_config.py` | 발행자 확인 |
| `/experimental/dynamic_routing/segment_request`, `segment_response` | `std_msgs/String` (JSON) | Dijkstra 노드, `dynamic_route_segments` | 서로 상대 노드 | `src/dynamic_routing/rviz_hover/route_segments.cpp` | 확인 |
| `/experimental/dynamic_routing/status` | `std_msgs/String` (JSON) | Dijkstra 노드 | 없음 | `src/dynamic_routing/dynamic_route_node.py` | 발행만 확인 |
| `/project/odd/weather/status` | `std_msgs/String` (JSON) | `project_weather_odd_monitor` | 강우 실행기 | `scripts/run/weather_odd_monitor.py` | 발행 확인, 구독은 강우 시 |
| `/project/odd/status` | `std_msgs/String` (JSON) | `project_odd_monitor` | Town01 주행 검증기 | `scripts/run/odd_monitor.py` | 비활성 |
| `/interactive/static_avoidance/stop_request` | `unique_identifier_msgs/UUID` | 없음 | Pose Manager | `scripts/run/interactive_pose_manager.py` | 비활성, 저장소에 발행 코드 없음 |

### 파일로 전달되는 데이터

일부 연결은 ROS 2가 아니라 세션 로그 폴더의 파일을 씁니다.

| 파일 | 쓰는 쪽 | 읽는 쪽 | 내용 |
|---|---|---|---|
| `ui-command.request` | RViz 패널, Pose Manager | 호스트 명령 처리기 | 주행, 정지, 출발지 적용 명령 |
| `ui-command.status` | 호스트 명령 처리기 | RViz 패널, Pose Manager | 명령 실행 결과 |
| `mode-coordinator.json` | 운전 모드와 경로를 요청하는 프로그램 | CARLA 인터페이스, RViz 패널 등 | 정지와 주행 상태, 경로 소유권 |
| `dijkstra-initial-request.json`, `dijkstra-initial-response.json` | Pose Manager, Dijkstra 노드 | 서로 상대 노드 | 첫 경로 계산 요청과 결과 |
| `dynamic-routing/status.json`, `display_network.json` | Dijkstra 노드 | RViz 패널 | 경로, 비용, 도로망 표시 |
| `scenario.request.json`, `scenario-status.json` | RViz 패널, 시나리오 노드 | 서로 상대 노드 | 시나리오 요청과 상태 |

## 5. Ground Truth와 LiDAR 사용 구분

주변 차량과 장애물은 LiDAR로 인식하지만, 자차 위치와 신호등은 CARLA 정답값을 씁니다. 따라서 이 시스템의 주행 결과를 위치 추정이나 신호 인식 성능의 근거로 볼 수 없습니다.

| 데이터 | 출처 | 전달 방법 |
|---|---|---|
| 자차 위치와 방향 | Ground Truth | CARLA 인터페이스가 자차 자세를 GNSS 토픽으로 발행하고, 뒷바퀴 축 위치로 옮겨 EKF에 입력 |
| 차속, 조향각 | Ground Truth | CARLA 인터페이스가 차량 상태 토픽으로 발행 |
| IMU | 시뮬레이션 센서 | CARLA IMU 센서 |
| 신호등 상태 | Ground Truth | CARLA 신호등 상태를 읽어 발행. 카메라 신호 인식은 끔 |
| 경로 비용용 차량 수 | Ground Truth | Dijkstra 노드가 2초마다 자차를 뺀 차량의 위치를 차로별로 집계 |
| 날씨 | Ground Truth | Pose Manager와 ODD Monitor가 CARLA 날씨를 직접 조회 |
| 승객 위치, 문 주변 확인, 정차 확인 | Ground Truth | CARLA의 NPC와 자차 상태를 직접 조회 |
| 충돌 여부 | CARLA 충돌 센서 | 주행 명령마다 충돌 감시 프로그램이 기록 |
| 주변 차량 | **LiDAR** | CenterPoint Tiny → 추적 → 예측 → 계획 |
| 차량으로 인식되지 않은 장애물 | **LiDAR** | 지면을 제거한 점군에서 추적 중인 차량의 점을 뺀 뒤 정지 계획에 입력 |
| 점유 격자(Occupancy Grid) | **LiDAR** | Autoware 인식 |
| 카메라 영상 | 시뮬레이션 센서 | 발행되지만 기본 구성에서 구독하는 노드가 없음 |

- **위치 추정**: NDT 정합은 실행되지 않습니다. `INTERACTIVE_LOCALIZATION_MODE=ndt`로 바꿀 수 있지만, 기본 LiDAR 설정은 멀리 있는 건물 점을 제거하므로 NDT에 맞는 설정이 아닙니다.
- **군집화(Clustering)**: 관련 노드가 실행되지만 결과를 구독하는 노드가 없습니다. 추적에는 CenterPoint 결과가 쓰입니다.
- **정답 객체**: `INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS=1`로 실행하면 추적 입력이 LiDAR 인식 대신 CARLA의 차량과 보행자 정답값으로 바뀝니다.

### 기본 설정값

Town03 `corrected_v4`에서 환경 변수를 지정하지 않았을 때 적용되는 값입니다.

| 환경 변수 | 기본값 | 의미 |
|---|---|---|
| `INTERACTIVE_MAP` | `Town03` | CARLA 지도는 `Town03_Opt` |
| `TOWN03_MAP_VARIANT` | `corrected_v4` | 수정한 Lanelet2 지도 |
| `INTERACTIVE_LOCALIZATION_MODE` | `carla_ground_truth` | 자차 위치에 정답값 사용 |
| `INTERACTIVE_SIGNAL_MODE` | `carla` | 신호에 정답값 사용. `config/maps/town03.yaml`에서 결정 |
| `INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS` | `0` | 객체 정답값을 쓰지 않음 |
| `INTERACTIVE_FRONT_VEHICLE_CANDIDATE` | `centerpoint_tiny` | LiDAR 차량 인식 모델 |
| `INTERACTIVE_CARLA_LIDAR_CANDIDATE` | `long_range_900k` | 128채널, 100 m, 10 Hz LiDAR 설정 |
| `INTERACTIVE_FRONT_VEHICLE_RESPONSE` | `0` | 자체 앞차 대응 기능 끔 |
| `INTERACTIVE_FULL_LANE_AVOIDANCE` | `1` | 옆 차로를 이용한 정지 차량 회피 |
| `INTERACTIVE_PASSENGER_SIMPLE` | `1` | 승객 서비스 사용 |
| `CROWN_ISOLATED_FORCE` | `1` | 주행 중 제동력을 CARLA `add_force`로 적용 |
| `TOWN03_SIGNAL_CYCLE_S` | `20` | 신호 주기(초). 신호 발행 노드가 CARLA 신호등을 직접 전환 |

`long_range_900k`는 이름과 달리 설정 파일의 초당 점 수가 2,304,000입니다.

## 6. ODD Monitor의 범위

운행 설계 영역(ODD, Operational Design Domain) 감시는 두 가지이며 기본 실행 여부가 다릅니다.

| 프로그램 | 감시 대상 | 기본 실행 |
|---|---|---|
| `weather_odd_monitor.py` | 태양 고도, 구름, 강수, 젖은 노면, 안개 | 예. 상태만 발행하며 차량을 제어하지 않음 |
| `odd_monitor.py` | 위 날씨에 더해 도로 구간, 속도, 센서 수신 상태 | **아니요.** Town01 기준 실행(`baseline_demo.sh`)에서 `odd_monitor.sh`로 따로 시작 |

Town03에서 강우 정차를 시작하는 조건은 ODD 상태가 아닙니다. Pose Manager가 CARLA 강수량을 직접 읽어 10 이상이면 시작합니다. ODD 날씨 상태는 강우 실행기가 재출발할 수 있는지 판단할 때 씁니다.

## 7. 폴더와 모듈 대응

| 폴더 또는 파일 | 모듈 | 구분 | 기본 실행에서 사용 |
|---|---|---|---|
| `scripts/run/` | 실행 스크립트, Pose Manager, 신호, 시나리오, 운전 모드 관리 | 직접 개발 | 예(Town01용과 검사용 일부 제외) |
| `scripts/maps/` | Town03 지도 보정 | 직접 개발 | 일부, 시작할 때 |
| `launch/` | Autoware, RViz, CARLA 인터페이스 실행 | 직접 개발 | 예(`town01_`로 시작하는 이름이지만 Town03에도 사용) |
| `src/dynamic_routing/` | Dynamic Dijkstra Routing | 직접 개발 | 예 |
| `src/passenger/` | Passenger Service | 직접 개발 | 예 |
| `src/pull_over/` | Pull Over | 직접 개발 | 예 |
| `src/route_ownership.py` | Route Ownership | 직접 개발 | 예 |
| `src/odd_monitor/` | ODD Monitor | 직접 개발 | 날씨 부분만 |
| `src/carla_force_brake/` | CARLA 인터페이스 실행부와 제동력 제어 | 수정한 Autoware 모듈과 직접 개발 | 예 |
| `src/front_vehicle_response/` | 자체 앞차 대응 | 직접 개발 | 아니요 |
| `src/experimental_perception/` | 카메라 인식 실험 | 직접 개발 | 아니요 |
| `src/scenario_manager/` | 이전 시나리오 도구 | 직접 개발 | 아니요. 현재 시나리오는 `interactive_scenarios.py` |
| `rviz_interactive_control/` | RViz 패널과 위치 선택 도구 | 직접 개발 | 예 |
| `third_party/v4_overlays/` | Behavior Path Planner 본체와 하위 모듈 4개 | 수정한 Autoware 모듈 | 예 |
| `runtime-libs/`, `third_party/v4_overlays/ekf-localizer/` | EKF Localizer 라이브러리와 수정 패치 | 수정한 Autoware 모듈 | 예 |
| `scripts/test/`, `tests/` | 단위, C++, 통합 테스트 | 직접 개발 | 아니요 |
| `docker/autoware-carla/` | 실행 이미지, CARLA 인터페이스 패치 | 직접 개발 | 예 |
| `config/` | Autoware 파라미터, 차량과 센서 설정, 시나리오 | 설정 | 예 |
| `assets/models/centerpoint_tiny/` | CenterPoint Tiny 모델 | 외부 모델(수정 없음) | 예 |
