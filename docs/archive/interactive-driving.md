# RViz Interactive Driving Mode

이 모드는 사람이 Town01 RViz 지도에서 start와 goal을 선택해 Autoware
Routing, Planning, Control로 CARLA Ego를 주행시키기 위한 별도 도구다. 공식
회귀 기준은 계속 `scripts/run/baseline_demo.sh`이며, interactive 성공을 공식
baseline PASS로 취급하지 않는다.

> 현재 `interactive_demo.sh` 기본값은 Autoware/RViz 지속 실행형이다. 사용법과
> 최신 구조는 `interactive-persistent-driving.md`를 참고한다. 아래의 전체 재시작
> 설명은 `INTERACTIVE_LEGACY_RESTART=1` 호환 경로 기록이다.

## RViz audit

Autoware 1.9.0 image와 실제 CARLA 실행 중 ROS graph를 조사한 결과는 다음과
같다.

| RViz 기능 | 기본 출력/API | CARLA 구성에서의 실제 상태 |
|---|---|---|
| 2D Pose Estimate | `PoseWithCovarianceStamped` → `/initialpose` | initial-pose ADAPI adaptor와 `autoware_carla_interface`가 모두 구독한다. CARLA interface는 기존 Ego에 `set_transform()`을 호출하므로 interactive start에 사용하면 안 된다. |
| 2D Goal Pose | `PoseStamped` → `/planning/mission_planning/goal` | routing adaptor가 `/api/routing/set_route_points`를 호출한다. 연결 가능하다. |
| 2D Rough Goal Pose | `PoseStamped` → `/rviz/routing/rough_goal` | 같은 routing adaptor가 goal modification 허용 옵션으로 Route API를 호출한다. |
| Route panel | plugin은 설치되어 있으나 기본 `autoware.rviz` Panels에는 없음 | 별도 panel을 새로 추가하지 않았다. |
| Operation Mode panel | debug plugin은 설치되어 있으나 기본 config에는 없음 | 기본 `ControlModeDisplay`는 표시용이다. 실행은 안전 확인이 포함된 `drive` 명령으로 한다. |

Interactive launch는 설치된 `autoware.rviz`를 그대로 사용하면서 **RViz
프로세스에만** 다음 remap을 적용한다.

```text
/initialpose                    -> /interactive/start_pose
/planning/mission_planning/goal -> /interactive/goal_pose
/rviz/routing/rough_goal        -> /interactive/goal_pose
```

따라서 `/initialpose`에는 RViz publisher가 없고 CARLA teleport callback이
실행되지 않는다. Goal은 기본 연결로도 동작하지만, 이 모드에서는 lane/heading
검증, 응답 확인, 로그 기록을 위해 작은 adapter가 Route API를 직접 호출한다.

## 설계

```text
Start:
RViz 2D Pose Estimate
  -> /interactive/start_pose
  -> CARLA driving-lane + Lanelet2 + heading + vehicle proximity validation
  -> JSON 저장
  -> apply: Autoware/bridge 정상 종료
  -> ROS map pose를 CARLA spawn_point로 변환
  -> single bridge 재시작, 새 Prius spawn
  -> Autoware 재시작, localization INITIALIZED

Goal:
RViz 2D Goal Pose 또는 2D Rough Goal Pose
  -> /interactive/goal_pose
  -> 같은 map/lane/heading validation
  -> /api/routing/set_route_points (orientation 포함)
  -> RouteState SET 및 trajectory

Drive:
drive readiness 검사
  -> /api/operation_mode/change_to_autonomous
  -> Autoware Planning -> Control -> CARLA Ego
  -> ARRIVED에서 /api/operation_mode/change_to_stop
```

Helper는 `world.tick()`, actor `set_transform()`, CARLA autopilot 또는
`VehicleControl`을 사용하지 않는다. bridge만 synchronous tick owner다.

## 사용법

프로젝트 루트에서 다음 순서로 실행한다.

```bash
./scripts/run/interactive_demo.sh start
```

RViz 상단의 **2D Pose Estimate**를 누르고 주행 lane 위를 클릭한 채 마우스를
진행 방향으로 드래그한다. `status`에서 `valid: true`와 변환된 spawn을 확인한다.

```bash
./scripts/run/interactive_demo.sh status
./scripts/run/interactive_demo.sh apply
```

CARLA와 RViz가 잠시 재기동된다. `APPLY PASS` 후 **2D Goal Pose** 또는
**2D Rough Goal Pose**로 목적지와 도착 방향을 선택한다. Route API 성공과
trajectory를 확인하고 주행을 시작한다.

```bash
./scripts/run/interactive_demo.sh status
./scripts/run/interactive_demo.sh drive
```

도착하면 manager가 STOP을 요청한다. 언제든 다음 명령으로 세션을 종료한다.

```bash
./scripts/run/interactive_demo.sh stop
```

잘못된 위치나 방향은 `status`의 `last-selection-error.json`과 session log에
거부 이유가 표시된다. 새로 유효한 pose를 선택하면 다시 진행할 수 있다.

## 좌표 변환

설치된 `autoware_carla_interface`의 변환 코드와 기존 short/corner 좌표를
기준으로 다음 convention을 그대로 사용한다.

```text
CARLA x       = ROS map x
CARLA y       = -ROS map y
CARLA yaw deg = -degrees(ROS quaternion yaw)
CARLA z       = max(0.3, nearest driving waypoint z + 0.3)
```

position을 임의로 옮기거나 yaw를 lane 방향으로 덮어쓰지 않는다. 선택값이
CARLA driving lane에서 2 m, Lanelet2 road polygon에서 1 m 이내이고 lane 진행
방향과 60도 이내일 때만 수락한다. 다른 non-Ego 차량이 5 m 이내면 spawn
collision 위험으로 거부한다. 최종 spawn 가능 여부는 bridge의 실제 actor
생성도 다시 확인한다.

## 로그

각 실행은 `logs/interactive-demo-YYYYMMDD-HHMMSS/`에 보존된다. 주요 파일은
다음과 같다.

- `selected-start-pose.json`, `converted-carla-spawn.json`
- `selected-goal-pose.json`, `route-request.json`, `route-response.json`
- `session-events.jsonl`: localization, route state, operation mode, trajectory,
  Ego odometry, ARRIVED/STOP
- preview/active bridge, Autoware, camera log
- readiness와 topic 검증 결과

## 2026-09-16 검증 결과

- 직선: RViz 입력 토픽과 같은 `/interactive/*` 입력으로 기존 short 위치를
  선택했다. 새 Ego spawn, localization `INITIALIZED`, route `SET`, trajectory,
  autonomous, 약 31 m 실제 이동, `ARRIVED -> STOP`: **PASS**.
- 90도 코너: 기존 corner 위치/방향을 interactive 입력으로 선택했다. route와
  trajectory 생성, 실제 회전 주행, `(392.29, -99.64)` 부근 정지,
  `ARRIVED -> STOP`: **PASS**.

원시 증거는 각각 `logs/interactive-demo-20260916-082907/`와
`logs/interactive-demo-20260916-083435/`에 있다.

추가 후 공식 regression도 기존 wrapper와 verifier로 다시 실행했다.

- 공식 short: **PASS**, 30.91 m, 증거
  `logs/baseline-demo-20260916-084129/normal-mission.jsonl`
- 공식 corner: **PASS**, 106.70 m, 최대 heading 변화 90.88도, 증거
  `logs/baseline-demo-20260916-084436/normal-mission.jsonl`

`baseline_demo.sh`, short/corner preset, `verify_normal_mission.py`와 공식 launch는
수정하지 않았다.

## 제한 사항

- Town01과 현재 외부 Lanelet2/pointcloud bundle만 대상으로 한다.
- legacy 호환 경로의 start 적용에는 bridge/Autoware/RViz 재시작이 필요하다.
- 클릭 순간의 start 화살표는 기본 RViz tool 표시이며, 적용 뒤에는 실제 Ego가
  선택 start와 heading을 표시한다.
- CARLA lane, Lanelet2 road와 방향이 맞는 pose만 수락한다. 고정 구조물 충돌은
  road-lane 검사와 bridge 실제 spawn 결과에 의존한다.
- 복잡한 장거리 route, Town01 한 바퀴, 신호와 동적 장애물은 이번 검증 범위가
  아니다.
