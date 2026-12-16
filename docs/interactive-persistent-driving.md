# Persistent RViz Interactive Driving

이 모드는 한 세션에서 Autoware full stack과 RViz를 한 번만 실행하고, start/goal
주행을 반복한다. 현재 `interactive_demo.sh`의 기본 경로이며 공식 회귀 기준인
`baseline_demo.sh`는 변경하지 않는다. 예전 재시작형 경로는
`INTERACTIVE_LEGACY_RESTART=1` 호환 옵션으로 남아 있다.

## 감사 결과와 결론

기존 `interactive_demo.sh apply`는 manager, 결합된 interactive launch(Autoware와
RViz), camera helper, bridge를 모두 종료한 뒤 다시 시작했다. RViz가 결합 launch
안에 있었기 때문에 함께 종료된 것이며, Autoware/RViz 전체 재시작이 API상 필수인
것은 아니었다.

실제 Autoware 1.9.0 graph에서 사용한 공식 경계는 다음과 같다.

- STOP: `/api/operation_mode/change_to_stop`
- route cleanup: `/api/routing/clear_route`, 이후 RouteState `UNSET`
- localization: `/api/localization/initialize`
- autonomous: `/api/operation_mode/change_to_autonomous`

일반적인 planning/control state reset service는 없다. Route `UNSET`, STOP,
새 localization과 새 route를 그 상태 경계로 사용한다. MRM/emergency API는 일상적인
재배치 reset에 사용하지 않는다.

결론은 **FULL STACK CAN REMAIN RUNNING**이다. CARLA server, Autoware full stack,
RViz는 유지하고 bridge/Ego/sensor publisher만 재시작한다. 단, 설치된 bridge를
그대로 재시작하면 process-local GameTime과 초기 `/clock=0` 때문에 ROS 시간이
역행한다. opt-in wrapper는 CARLA world의 누적 `elapsed_seconds`를 사용하고 초기
0 샘플을 내보내지 않는다. 공식 baseline bridge는 수정하지 않았다.

| 구성 | 처리 | 근거 |
|---|---|---|
| CARLA server | KEEP | 같은 Town01 world와 누적 simulation time 유지 |
| Autoware full stack | KEEP | 공식 STOP/route/localization API로 복구 가능 |
| RViz | KEEP | interactive launch PID와 창 유지 |
| bridge | RESTART | 설치된 interface에는 안전한 in-process respawn API가 없음 |
| Ego와 4개 sensor | RESTART | bridge 소유 actor를 정리하고 새 spawn 생성 |
| localization | RESET | 공식 initialize API, 위치+yaw 5초 안정성 검사 |
| routing | RESET | clear 후 UNSET, 새 Goal 뒤에만 SET 허용 |
| planning/control | RESET | STOP+UNSET 경계와 새 trajectory; 이전 명령 사용 금지 |

## 상태 전이

```text
STOP/ARRIVED
  -> STOP API + 실제 CARLA speed < 0.1 m/s 확인
  -> clear_route + UNSET
  -> 기존 bridge 완전 종료 (tick owner 0)
  -> 새 bridge/Ego 시작 (tick owner 1)
  -> camera/lidar/GNSS/IMU/velocity/clock freshness 확인
  -> localization initialize
  -> position/yaw 5초 안정 확인
  -> READY_FOR_GOAL
  -> 새 Goal / Route SET / trajectory
  -> Autonomous / Driving / ARRIVED / STOP
```

NDT가 재초기화 직후 반대 방향 후보에 수렴할 수 있어 `INITIALIZED` 한 번만으로
통과시키지 않는다. 위치 3 m, yaw 30도 범위가 5초 유지되어야 하며 실패하면 정지
상태에서 공식 API를 제한 횟수 재호출한다. 이 검사를 통과하기 전에는 Route와
Autonomous를 허용하지 않는다.

별도로 재시작한 페달 변환 노드도 bridge 종료 후 정상 종료한다. 시작점 적용이
bridge 종료 후 중단되어 `REPOSITIONING`에 남은 경우, `apply`를 재실행하면
해당 iteration의 STOP/UNSET 확인 기록과 선택 ID를 확인하고 같은 시작점의
재배치를 이어 간다. bridge가 없는 동안 정지된 `/clock`을 기다리지 않는다.
완료 후 `READY_FOR_GOAL`로 전환하고 새 Goal을 선택한다.

drive 직전에는 CARLA collision sensor를 Ego에 붙인다. 이 observer는
`world.tick()`, autopilot, transform, `VehicleControl`을 사용하지 않는다. 도착 후
sensor를 제거하고 collision 0건일 때만 iteration을 PASS로 기록한다.

## 사용법

```bash
cd ~/self_driving_car
./scripts/run/interactive_demo.sh start
```

도심 지도 Town10HD에서 별도로 실험하려면 기존 interactive session을 종료한 뒤:

```bash
./scripts/run/interactive_demo.sh stop
INTERACTIVE_MAP=Town10HD ./scripts/run/interactive_demo.sh start
```

Town10HD는 CARLA 0.9.15의 `Town10HD_Opt`와 CARLA Autoware Contents의
Lanelet2/point-cloud 데이터를 사용한다. 시작 전 CARLA spawn point와 Lanelet2
도로 정합은 확인했지만, 주행 회귀 검증은 별도로 필요하다. 공식 baseline 및
현재 ODD 정책은 Town01 전용이다.

RViz의 `Interactive Driving` 패널을 사용한다. 패널이 안 보이면 RViz의
`Panels` 메뉴에서 `Interactive Driving` 표시를 켠다.

1. **2D Pose Estimate**로 lane 위의 Start와 진행 방향을 선택한다.
2. 선택이 유효하면 Start가 자동 적용된다. bridge/Ego가 재초기화되고
   localization이 확인되면 패널 상태가 `APPLY PASS`로 바뀐다.
3. **2D Goal Pose**로 목적지와 도착 방향을 선택한다.
4. 패널에서 **Drive to selected Goal**을 누른다. 주행 후 ARRIVED/실제 STOP까지
   확인한다.
5. 같은 Start면 새 Goal을 선택하고 4번만 반복한다.
6. Start도 바꾸면 새 Start를 선택하고 자동 적용이 끝난 뒤 3번부터 반복한다.
7. 세션 종료는 패널의 **STOP + End session** 버튼을 누른다. 주행 중 누르면
   Autoware STOP 요청 후 세션 종료를 진행한다.

터미널에서 전체 세션을 종료할 때는 다음 명령을 사용한다.

```bash
INTERACTIVE_MAP=Town03 ./scripts/run/interactive_demo.sh stop
```

STOP API 요청, RViz/보조 노드 정리, bridge 정리, Autoware/CARLA 컨테이너 종료
순서가 터미널에 표시된다. 각 프로세스의 정상 종료를 기다려 수십 초가 걸릴 수
있다. Dynamic Routing도 함께 정리한다. bridge 정리가 실패해도 컨테이너 종료를
계속 진행하며, 두 컨테이너의 종료를 확인한 경우에만 `STOP COMPLETE`와
`STOPPED` 상태를 기록한다. 컨테이너와 로그는 삭제하지 않는다.

상태 확인과 세션 종료는 다음과 같다.

```bash
./scripts/run/interactive_demo.sh status
./scripts/run/interactive_demo.sh stop
```

새 Goal은 STOP mode와 실제 Ego 속도 0.1 m/s 미만을 확인한 뒤 기존 route를
clear하고 새 Route/trajectory만 만든다. Autoware, RViz, CARLA bridge를 재시작하지
않는다.

RViz 패널은 세션 시작 때 작은 전용 RViz plugin을 빌드해 로드한다. 유효한 Start는
pose manager가 요청 파일로 자동 적용하고, 패널 버튼은 Drive/Stop 요청을
host-side dispatcher에 전달한다. dispatcher는 allowlist된 `apply`/`drive`/`stop`만
기존 wrapper에 전달한다. panel은 Autoware
planning/control 코드를 수정하거나 CARLA를 직접 제어하지 않는다.

## ODD monitor

현재 ODD profile은 공식 short/corner baseline 구역용이며 임의 interactive route에는
자동 적용하지 않는다. 따라서 bridge reset 중 예상된 sensor 단절이 fault latch로
오인되지 않는다. 기존 monitor와 fault latch 구현은 변경하지 않았다. 향후
interactive ODD profile을 연결할 때는 `REPOSITIONING`에서 interruption을 허용하고
`DRIVING`에서는 기존 freshness/ODD 검사를 유지해야 한다.

## 2026-10-03 검증

원시 증거는 `logs/interactive-persistent-20261003-085933/`에 있다.

| 반복 | 경로 | Ego ID | 결과 |
|---|---|---:|---|
| 1 | short, x=229.78 → 259.78 | 202 | ARRIVED, STOP, collision 0, PASS |
| 2 | 다른 직선, x=235.0 → 265.0 | 208 | ARRIVED, STOP, collision 0, PASS |
| 3 | 90° corner | 214 | ARRIVED, STOP, collision 0, PASS |

세 반복에서 container ID, Autoware launch PID, pose initializer PID, control container
PID와 RViz PID가 같았다. bridge launch PID만 `543(preview) -> 2342 -> 6583 ->
13045`로 바뀐다. `/clock` publisher는 항상 1개였고 ROS time-jump 경고와 중복
node는 0건이었다. 정확한 PID/start time은 `persistence-processes.jsonl`에 있다.

회귀 결과도 모두 PASS였다.

- 공식 short: 30.91 m, `logs/baseline-demo-20261003-091122/`
- 공식 corner: 106.70 m, 최대 heading 변화 90.85도,
  `logs/baseline-demo-20261003-091415/`
- 기존 non-persistent interactive straight: ARRIVED/STOP,
  `logs/interactive-demo-20261003-091737/`

기본 `interactive_demo.sh` 명령과 같은-Start Goal 변경 검증은
`logs/interactive-persistent-20261003-131033/`에서 PASS했다. 첫 apply 전후
Autoware/RViz PID는 `763/1180`으로 같았다. Goal A와 Goal B 사이에는 bridge PID도
`2348`로 같았고 둘 다 실제 주행 후 ARRIVED/STOP이었다. Start C apply에서는
bridge만 `2348 -> 6850`, Ego만 `202 -> 209`로 바뀌었으며 Autoware/RViz PID는
그대로였다.

## 일반 GUI Auto/Drive 복구 (2026-11-02)

RViz의 **Auto**와 Interactive Driving의 **Drive to selected Goal**은 같은
`interactive_demo.sh drive` 절차를 사용한다. 현재 선택 Goal/수용 Route,
진단상의 Autonomous 가용성, 최신 Trajectory/Localization, 실제 2초 정지를
확인하고 Coordinator에서 출발을 승인한다. 짧은 실험용 주행 허가를 따로
발급할 필요가 없다. 사용자 STOP, 승하차 HOLD, 우천 HOLD는 우선한다.

RViz **STOP**은 실제 STOP/HOLD를 확인하면서 화면과 목적지를 유지한다.
CLI에서도 `./scripts/run/interactive_demo.sh hold`로 같은 동작을 요청할 수 있다.
기존 Interactive Driving의 세션 종료 **Stop** 및 CLI `stop`은 전체 세션을 종료한다.
STOP 또는 새 임무가 들어오면 이전 도착 대기 작업은 취소된다.
명령별 진단은 세션의 `ui-command-history.log`와
`iteration-*-autonomous-request.log`에 남는다.

이 복구의 실제 확인 범위는 기존 사용자 목적지를 유지한 2.027m 저속 출발,
RViz STOP 및 추가 5초 HOLD다. 해당 장거리 목적지의 ARRIVED까지 재시험한
결과는 아니다. 임시 0.6m/s 시험 제한은 확인 후 해제했다.

## 기존 검증의 제한 사항

- Town01과 현재 map bundle에서만 검증했다.
- bridge와 Ego/sensor actor는 start 적용마다 재시작한다.
- NDT는 안정 수렴 전에 공식 초기화 재시도가 필요할 수 있어 apply 시간이 늘 수 있다.
- ODD monitor는 임의 interactive route에 아직 연결하지 않는다.
- 장거리·한 바퀴·신호·동적 장애물 경로는 이번 검증 범위 밖이다.


## CARLA 렌더링 선택 (Phase 22.8)

기존 GUI 기본 실행은 유지한다. 모드를 바꾸기 전 현재 세션에서 STOP/HOLD를 확인하고 `./scripts/run/interactive_demo.sh stop`으로 종료한다. 진행 중인 주행에서 렌더링·센서 프로필을 바꾸지 않는다.

```bash
# 반복 갓길 검증 기본값: No-rendering (명시적 CARLA_RENDER_MODE가 우선)
CARLA_WORKLOAD=validation INTERACTIVE_MAP=Town03 TOWN03_MAP_VARIANT=corrected_v2 EGO_VEHICLE_MODEL=vehicle.ford.crown ./scripts/run/interactive_demo.sh start

# 기존 CARLA 화면과 RGB를 사용하는 시연
CARLA_RENDER_MODE=gui INTERACTIVE_MAP=Town03 TOWN03_MAP_VARIANT=corrected_v2 EGO_VEHICLE_MODEL=vehicle.ford.crown ./scripts/run/interactive_demo.sh start

# No-rendering과 센서/알고리즘이 호환되지 않을 경우: 실제 렌더링 유지, 창만 숨김
CARLA_RENDER_MODE=offscreen INTERACTIVE_MAP=Town03 TOWN03_MAP_VARIANT=corrected_v2 EGO_VEHICLE_MODEL=vehicle.ford.crown ./scripts/run/interactive_demo.sh start
```

No-rendering은 CARLA World의 `no_rendering_mode=true`와 RGB 센서 없는 명시적 프로필을 함께 사용한다. LiDAR/GNSS/IMU 설정·주기·잡음, Ford Crown 물리/제어, Coordinator, 안전 여유는 변경하지 않는다. 카메라 기반 기능은 이 모드에서 사용할 수 없다. RViz와 기존 패널은 유지되며 RGB 영상 대신 LiDAR·지도·경로를 확인할 수 있다. Off-screen은 창만 숨길 뿐 렌더링과 RGB 센서를 유지한다. 세 모드 모두 기존 Low 품질 설정을 사용한다.

실제 주행은 기존 허용 절차를 통과해야 한다. 렌더링 옵션은 DRIVE 허용 권한을 생성하지 않는다. 세션의 `render-profile.json`, `sensor_mapping.yaml`, `state.env`에 선택 내용을 기록한다. 실행 옵션 때문에 CARLA 컨테이너를 재구성할 때 기존 종료 컨테이너를 `_saved_날짜시각` 이름으로 보존한다.

## Town03 GUI Vulkan 시작 오류 대응 (2026-11-03)

`INTERACTIVE_MAP=Town03 ./scripts/run/interactive_demo.sh start`로 실행한
CARLA가 `FPackedUniformBuffers::Init` / `FVulkanPendingGfxState`의 RHI 스레드에서
SIGSEGV로 종료한 기록을 확인했다. 기본값 `CARLA_RHI_THREAD=0`은
`-norhithread`를 적용하여 GUI 렌더링을 유지하면서 해당 스레드 경로를
피한다. 이 옵션의 의미는 [Unreal Engine 인자 문서](https://dev.epicgames.com/documentation/en-us/unreal-engine/unreal-engine-command-line-arguments-reference)를 참고한다.

GUI/Off-screen에서는 `CARLA_MAX_FPS=30` (`t.MaxFPS`)으로 화면 프레임 상한을
설정한다. No-rendering에는 이 프레임 상한을 적용하지 않는다. Bridge의 동기
tick, fixed delta, 차량 속도 제한, Controller 및 안전 설정은 변경하지 않는다.
종료 후 `CARLA_RHI_THREAD=1`로 기존 스레드 설정을 명시적으로 선택할 수 있다.
차량이 움직이는 동안 옵션을 바꾸지 않는다. 이 대응이 모든 화면 멈춤이나 호스트
재부팅의 원인까지 해결했다는 의미는 아니다.
