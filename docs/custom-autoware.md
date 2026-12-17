# Autoware 수정 사항

Autoware 1.9.0을 기준으로 여섯 모듈을 수정해 사용합니다. 이 문서는 각 모듈의 원본(upstream) 코드와 현재 코드를 비교한 결과입니다.

- Universe 모듈 5개: Autoware Universe 0.52.0, commit `6e477c645efec33f7909095eea684474e97f5e3d`
- Core 모듈 1개(EKF Localizer): Autoware Core 1.9.0

표기 원칙은 다음과 같습니다.

- **개발 중 측정**: 과거 개발 빌드(2026-12-16 기준 기록)에서 얻은 값입니다. 대부분 1회 주행이며 현재 빌드에서 다시 잰 값이 아닙니다.
- **측정 기록 없음**: 효과를 따로 잰 기록이 없습니다.
- **코드에서 추정**: 원인을 실험이 아니라 코드와 주석으로 판단했습니다.

## 한눈에 보기

| 모듈 | 원본 패키지 | 핵심 변경 | 효과 근거 | 기본 실행에서 사용 |
|---|---|---|---|---|
| [bpp-lane-speed](#1-bpp-lane-speed) | `autoware_behavior_path_lane_change_module` | Frenet 우선 선택, 역주행 후보 제거, 차선 변경 감속 | 단위 시험 코드, 주행 측정 기록 없음 | 사용(일부 분기는 비활성) |
| [bpp-recovery](#2-bpp-recovery) | `autoware_behavior_path_planner` | 경로 단절 시 차선 재탐색 또는 정지, 회피와 차선 변경의 동시 실행 방지 | 측정 기록 없음 | 사용 |
| [gp-passenger-shift](#3-gp-passenger-shift) | `autoware_behavior_path_goal_planner_module` | 진행 방향을 고려한 현재 차선 선택, 빈 경로 처리, 주차 방식 실행 중 전환 | 개발 기록에 원인과 수정 기재, 수치 없음 | 사용(일부 분기는 비활성) |
| [start-planner-recovery](#4-start-planner-recovery) | `autoware_behavior_path_start_planner_module` | 좌우 출발 방향에 맞는 원호 계산 | 측정 기록 없음 | 사용 |
| [static-full-lane](#5-static-full-lane) | `autoware_behavior_path_static_obstacle_avoidance_module` | 정지 차량을 옆 차선 전체로 회피한 뒤 복귀 | 개발 중 측정 있음 | 사용 |
| [EKF Localizer](#6-ekf-localizer) | `autoware_ekf_localizer` | 측정값이 없는 주기의 게이트 진단 생략 | 측정 기록 없음 | 사용 |

Universe 모듈의 원본은 모두 `planning/behavior_path_planner/` 아래에 있습니다. 수정본은 `third_party/v4_overlays/<모듈명>/`에 있으며, 각 절의 파일 경로는 저장소 루트 기준입니다.

## 1. bpp-lane-speed

**원본**: `autoware_behavior_path_lane_change_module` (차선 변경, Lane Change)

### 기존 문제점

- Frenet 좌표계(Frenet frame) 후보에 뒤로 가는 구간이 생길 수 있었습니다.
- Frenet 생성기는 차선 변경 가능 구간의 끝 근처에서만 쓰였고, 안전한 후보가 없으면 다른 방식으로 재시도하지 않았습니다.
- 회피 동작으로 자차(Ego)가 이미 목표 차선에 가까우면, 목표 차선의 정지 차량이 해당 차선 물체로 분류되지 않을 수 있었습니다.

### 원인

- 목표 거리 `target_s`는 목표 차선 끝에서 잘리지만 종단 속도, 가속도, 소요 시간은 그대로 남았습니다. 이 조건으로 만든 5차 다항식(quintic polynomial)은 중간 속도가 음수가 될 수 있습니다. 기록된 실패 조건은 단위 시험에 들어 있습니다.
- Frenet 사용 조건이 `is_ego_near_current_terminal_start`에 묶여 있었습니다.
- 물체 분류가 자차와 물체의 횡방향 거리(`is_lateral_far`)를 먼저 요구했습니다(코드에서 추정).

### 수정 방법

- 종방향 속도가 음수인 표본 조건은 Frenet 계산 전에 거부하고, 생성된 후보도 진행 거리 s가 감소하면 버립니다.
- 일반 차선 변경(`NORMAL`)은 위치와 관계없이 Frenet을 먼저 시도합니다. 안전한 후보가 없으면 같은 안전 검사로 PathShifter를 시도합니다.
- 정지 물체의 외곽(footprint)이 목표 차선과 겹치면 횡방향 거리가 작아도 목표 차선 물체로 분류합니다.
- 승인된 일반 차선 변경에서는 시작점 속도보다 4 km/h 낮게 제한합니다. 하한은 25 km/h이고, 시작 전 30 m와 종료 후 20 m에서 부드럽게 연결합니다. 이미 더 낮은 속도는 올리지 않습니다.
- 후보 거부 사유를 `LC_PREP_REJECT`, `FRENET_PROFILE_REJECT`, `FRENET_CANDIDATE_REJECT` 디버그 로그로 남깁니다.

### 수정된 파일과 함수

경로 접두어: `third_party/v4_overlays/bpp-lane-speed/`

| 파일 | 함수 |
|---|---|
| `include/autoware/behavior_path_lane_change_module/utils/frenet_progress.hpp` (신규) | `check_longitudinal_progress()` |
| `src/interface.cpp` | `LaneChangeInterface::plan()` |
| `src/scene.cpp` | `NormalLaneChange::get_lane_change_paths()`, `get_path_using_frenet()`, `hasFinishedLaneChange()`, `check_candidate_path_safety()` |
| `src/utils/path.cpp` | `init_sampling_parameters()`, `get_prepare_segment()`, `generate_frenet_candidates()` |
| `src/utils/utils.cpp` | `filter_target_lane_objects()`, `is_valid_start_point()`(로그만 추가) |
| `test/test_frenet_longitudinal_progress.cpp` (신규), `test/test_lane_change_scene.cpp`, `CMakeLists.txt` | 회귀 시험 추가 |

### 개선 효과

- 역방향 진행 조건을 거부하는지, Frenet을 먼저 선택하는지 확인하는 시험 코드가 있습니다.
- 주행에서 이 모듈만 분리해 비교한 측정 기록은 없습니다.

### 현재 한계

- `hasFinishedLaneChange()`와 `check_candidate_path_safety()`의 `AVOIDANCE_BY_LANE_CHANGE` 전용 분기는 현재 실행되지 않습니다. 실행 설정에서 `launch_avoidance_by_lane_change_module`이 `false`입니다.
- Frenet 우선 선택은 `frenet.enable`이 켜져 있어야 동작합니다. 수정본 패키지의 기본값은 `true`지만, 실행 시에는 Docker 이미지의 설정을 읽으며 이 저장소가 값을 덮어쓰지 않습니다.
- 감속 폭, 하한 속도, 연결 거리는 코드 상수라서 바꾸려면 다시 빌드해야 합니다.

## 2. bpp-recovery

**원본**: `autoware_behavior_path_planner` (행동 경로 계획 관리자, Behavior Path Planner)

### 기존 문제점

- 자차가 현재 경로 차선을 벗어났다고 판단되면, 자차와 이어지지 않는 목적지 주변 경로가 출력될 수 있었습니다.
- 회피와 경로 차선 변경이 동시에 횡방향 이동을 요청할 수 있었습니다.

### 원인

코드에서 추정했습니다.

- 원본은 실행 중인 모듈이 없고 경로를 이탈하면 바로 `createGoalAroundPath()` 결과를 반환합니다. 이 경로가 자차와 연결되는지는 검사하지 않습니다.
- 모듈 실행 요청을 모을 때 이미 승인된 회피 또는 차선 변경이 있는지 구분하지 않습니다.

### 수정 방법

1. 이탈로 판단되면 거리와 방향 조건을 만족하는 경로 차선(route lanelet)을 다시 찾아 사용합니다.
2. 찾지 못하면 목적지 주변 경로가 자차와 연결될 때만 사용합니다.
3. 연결되지 않으면 자차 위치에 속도 0인 짧은 경로를 출력합니다. 최종 출력 경로에도 같은 연결 검사를 적용합니다.
4. 승인된 회피가 진행 중이면 새 경로 차선 변경을 막고, 차선 변경이 승인된 상태면 새 정적 장애물 회피를 막습니다.

### 수정된 파일과 함수

| 파일 | 함수 |
|---|---|
| `third_party/v4_overlays/bpp-recovery/src/planner_manager.cpp` | `PlannerManager::run()`, `SubPlannerManager::getRequestModules()` |

### 개선 효과

측정 기록 없음. 코드상으로는 자차와 떨어진 경로 대신 정지 경로가 출력되고, 두 횡방향 동작이 겹쳐 시작되지 않습니다.

### 현재 한계

- 연결이 회복될 때까지 정지 상태가 이어집니다. 새 경로를 직접 요청하지는 않습니다.
- 동시 실행 방지는 모듈 이름 `lane_change_left`, `lane_change_right`, `static_obstacle_avoidance`에만 적용됩니다.
- 이 변경을 겨냥한 전용 시험은 추가되지 않았습니다.

## 3. gp-passenger-shift

**원본**: `autoware_behavior_path_goal_planner_module` (갓길 정차, Goal Planner / Pull Over)

### 기존 문제점

- 경로가 자기 자신과 교차하는 지점에서 반대 방향 차선을 현재 차선으로 선택해 영구 정지하거나 프로세스가 종료됐습니다. 개발 기록에는 Town03의 (-145.5, 3) 지점이 적혀 있습니다.
- 주차 방식의 사용 여부를 실행 중에 바꿔도 이미 만들어진 모듈에는 반영되지 않았습니다.

### 원인

- 공용 함수 `utils::getExtendedCurrentLanes()`는 시작 차선을 거리만으로 고릅니다.
- 빈 정지 경로에서 가장 가까운 점을 찾으면 예외가 발생해 계획 컨테이너 전체가 종료될 수 있습니다.
- 원본의 `GoalPlannerModule::updateModuleParams()`는 빈 함수입니다.

### 수정 방법

- 가장 가까운 차선과 진행 방향이 맞는 차선이 다르면 방향이 맞는 차선에서 확장하는 `goal_planner_utils::getExtendedCurrentLanes()`를 추가하고, 모듈 안의 호출을 이 함수로 바꿨습니다.
- 현재 차선을 한 주기 동안 잃거나 정지 경로가 비면 이전 모듈의 출력을 유지합니다.
- 후진 원호 주차(`ARC_BACKWARD`)와 자유 공간 주차(freespace parking)의 허용 여부를 실행 중에 갱신합니다. 승객 요청 주행에서는 실행 스크립트가 두 방식을 끕니다.

### 수정된 파일과 함수

경로 접두어: `third_party/v4_overlays/gp-passenger-shift/`

| 파일 | 함수 또는 변수 |
|---|---|
| `include/autoware/behavior_path_goal_planner_module/goal_planner_module.hpp` | `updateModuleParams()` 선언, `arc_backward_allowed_`, `freespace_allowed_` |
| `include/autoware/behavior_path_goal_planner_module/util.hpp`, `src/util.cpp` | `getExtendedCurrentLanes()` (신규) |
| `src/goal_planner_module.cpp` | 동작 변경: `GoalPlannerModule::updateModuleParams()`, `syncWithThreads()`, `selectPullOverPath()`, `planPullOver()`, `generateStopPath()` |
| `src/goal_planner_module.cpp` | 차선 선택 호출 교체: `LaneParkingPlanner::onTimer()`, `GoalPlannerModule::generateDrivableLanes()`, `generateStopPath()`, `calcTurnSignalInfo()`, `isSafePath()` |
| `src/goal_searcher.cpp` | `GoalSearcher::countObjectsToAvoid()`, `getClosestGoalCandidateAlongLanes()` |
| `src/pull_over_planner/freespace_pull_over.cpp` | `FreespacePullOver::plan()` |

### 개선 효과

개발 기록에는 위 교차 지점의 정지 원인을 고친 항목으로 적혀 있습니다. 전후를 비교한 수치는 없습니다. 같은 기록의 정차 거리 개선은 이 모듈만의 효과인지 구분할 수 없어 여기에 적지 않았습니다.

### 현재 한계

- 후진 원호 주차는 `config/maps/town03_goal_planner.param.yaml`에서 이미 꺼져 있어 후보가 생성되지 않습니다. 따라서 `selectPullOverPath()`에 추가한 필터는 현재 설정에서 결과를 바꾸지 않습니다.
- 실행 중 갱신되는 값은 두 주차 방식의 허용 여부뿐입니다. 시작할 때 꺼져 있던 방식은 나중에 켜도 새로 만들어지지 않습니다.
- 방향이 맞는 차선을 찾지 못하면 원본의 거리 기준 선택으로 돌아갑니다.

## 4. start-planner-recovery

**원본**: `autoware_behavior_path_start_planner_module` (출발, Start Planner / Pull Out)

### 기존 문제점

클로소이드(clothoid) 출발 경로를 왼쪽으로 만들 때 180도에 가까운 고리 모양이 생길 수 있었습니다.

### 원인

- 첫 번째 원호가 항상 시계 방향, 두 번째 원호가 항상 반시계 방향으로 고정돼 있었습니다.
- 원호의 회전각을 부호 없는 최단 각도로 계산해 지정한 회전 방향과 반대로 바뀔 수 있었습니다.

### 수정 방법

- 목표의 횡방향 위치에 따라 첫 원호의 방향을 정하고, 두 번째 원호는 반대 방향으로 둡니다. 횡방향 차이가 거의 없으면 방향각 차이로 정합니다.
- 두 원의 접선 조건(중심 거리 = 두 반지름의 합)으로 두 번째 반지름을 다시 유도했습니다.
- 회전 방향의 부호를 유지한 채 회전각을 계산합니다.

### 수정된 파일과 함수

| 파일 | 함수 |
|---|---|
| `third_party/v4_overlays/start-planner-recovery/src/clothoid_pull_out.cpp` | `calc_circular_path()`, `convert_arc_to_clothoid()` |

### 개선 효과

측정 기록 없음. 개발 기록의 경사 갓길 출발 결과는 제동 및 브리지 제어 수정의 효과이므로 이 모듈의 성과로 보지 않습니다.

### 현재 한계

- 두 원호로 연결할 수 없는 위치에서는 클로소이드 경로를 만들지 못합니다. 이때는 설정된 다음 방식인 `SHIFT`가 쓰일 수 있습니다(`search_priority: ["CLOTHOID", "SHIFT"]`).
- 후진 출발은 `enable_back: false`로 꺼져 있습니다.
- 왼쪽 출발을 확인하는 전용 회귀 시험은 추가되지 않았습니다.

## 5. static-full-lane

**원본**: `autoware_behavior_path_static_obstacle_avoidance_module` (정적 장애물 회피, Static Obstacle Avoidance)

여섯 모듈 중 변경이 가장 큽니다. 차선을 막은 정지 차량을 옆 차선 전체로 피하고 원래 차선으로 돌아오는 동작을 추가했습니다.

### 기존 문제점

- 차선 중앙에 멈춘 차량은 갓길 주차 차량이 아니라는 이유로 회피 대상에서 빠질 수 있었습니다.
- 차량을 발견한 뒤 감속과 회피 준비가 늦어 장애물 뒤에 멈출 수 있었습니다.
- 인식이 잠깐 끊기면 승인된 회피가 취소돼 45 m 간격 슬라럼에서 0.58 m/s까지 느려졌습니다(개발 중 측정).
- 복귀 경로가 길어 다음 정지 차량 앞에서 복귀를 끝내기 어려웠습니다.

### 원인

- 원본의 대상 필터는 도로 가장자리와 갓길 조건으로 주차 차량을 구분합니다.
- 대상이 한 주기만 사라져도 취소 상태로 바뀔 수 있습니다.
- 복귀 길이를 공칭 횡방향 저크(nominal lateral jerk)로 계산해 한 차선 이동에 약 70 m가 필요했습니다(코드 주석).
- 모호한 정지 차량 설정을 실행 중에 갱신할 때 잘못된 파라미터 이름 공간을 사용했습니다.

### 수정 방법

1. **대상 선택**: 기준 경로를 막은 정지 승용차이고 합법적으로 이동할 옆 차선이 있으면 회피 후보로 넘깁니다. 옆 차선은 Lanelet2 routing graph에서 찾습니다.
2. **접근 속도**: 남은 거리, 횡가속도 및 저크 한계로 가능한 회피 속도를 계산하고 미리 감속합니다. 공간이 모자라면 회피가 아직 가능한 위치에서 기다립니다.
3. **경로 검증**: 장애물을 지나는 동안 차량 외곽이 목표 차선 안에 있는지, 횡가속도 한계를 지키는지, 목표 차선의 정지 차량과 겹치지 않는지 확인합니다. 하나라도 어기면 후보를 버립니다.
4. **취소 지연**: 대상이 사라져도 1초 동안은 회피를 유지합니다.
5. **원차선 복귀**: 복귀 길이를 실제 속도와 횡방향 한계로 계산하고 시작점을 4 m 앞당깁니다. 옆 차선의 다음 정지 차량을 복귀 기한으로 사용합니다.

실행 스크립트는 다음 값을 적용합니다.

| 항목 | 수정본 패키지 기본값 | 실행 값 |
|---|---|---|
| 사용 차선 `use_lane_type` | `opposite_direction_lane` | `same_direction_lane` |
| 모호한 정지 차량 정책 | `manual` | `auto` |
| 회피 시작 속도 상한 `full_lane_departure_speed` | 1.85 m/s | 5.0 m/s |
| 복귀 속도 기준 `full_lane_return_speed` | 3.0 m/s | 6.0 m/s |
| 횡가속도 한계 `max_accel_values` | 0.5 m/s² | 1.2 m/s² |
| 정지 확인 시간 `th_stopped_time` | 3초 | 1초 |
| 보행자와 미분류 물체 회피 | 켬 | 끔(정지로 대응) |

### 수정된 파일과 함수

경로 접두어: `third_party/v4_overlays/static-full-lane/`. 헤더는 `include/autoware/behavior_path_static_obstacle_avoidance_module/`에 있습니다.

| 파일 | 함수 또는 변경 |
|---|---|
| `src/full_lane_target.hpp` (신규) | `blocksReferencePath()`, `fullLaneTarget()` |
| `src/scene.cpp` | `StaticObstacleAvoidanceModule::isExecutionRequested()`, `isExecutionReady()`, `getCurrentModuleState()`, `fillFundamentalData()`, `fillAvoidanceTargetObjects()`, `createObjectData()`, `fillShiftLine()`, `updateEgoBehavior()`, `plan()`, `planWaitingApproval()`, `updatePathShifter()`, `addNewShiftLines()`, `initVariables()` |
| `src/shift_line_generator.cpp` | `getReturnLength()` (신규), `ShiftLineGenerator::generateAvoidOutline()`, `addReturnShiftLine()` |
| `src/utils.cpp` | `isNeverAvoidanceTarget()`, `fillAvoidanceNecessity()`, `hasStationaryVehicleCollisionInTargetLane()` (신규) |
| `src/manager.cpp` | `StaticObstacleAvoidanceModuleManager::updateModuleParams()` |
| `helper.hpp` | `getShiftSpeedLimit()`, `getFullLaneShiftLength()`, `getFullLaneShiftSpeed()` (신규), 복귀 확정 시점 조건 |
| `data_structs.hpp`, `parameter_helper.hpp`, `scene.hpp`, `utils.hpp` | 속도 파라미터, 상태 변수, 함수 선언 |

### 개선 효과

아래는 모두 **개발 중 측정**이며 LiDAR 인식만 사용한 시험입니다.

| 항목 | 이전 | 이후 |
|---|---|---|
| 복귀 경로 길이 | 68.7 m | 약 30 m |
| 한 대 회피 후 차선 복귀 완료 | 57.5 m / 10.6초 | 37.9 m / 6.6초, 충돌 0 |
| 45 m 간격 슬라럼 최저 속도(1회) | 0.58 m/s까지 감속 | 4.09 m/s, 완주, 충돌 0 |

옆 차선 뒤에서 5, 10, 12 m/s로 오는 차량은 각 1회 시험에서 먼저 보낸 뒤 회피했고 충돌은 0이었습니다. 이 시험은 이후 되돌린 감속 코드가 포함된 빌드로 수행했습니다.

### 현재 한계

- 35 m 간격에서는 2회 중 1회, 셋째 차량 약 12 m 뒤에 멈춘 채 빠져나가지 못했습니다(개발 중 측정, 충돌 없음).
- 같은 차로에 45 m 간격으로 4대를 둔 시험은 실패했습니다(개발 중 측정, 1회). 위 슬라럼은 1·2차로에 번갈아 배치한 조건입니다.
- 복귀 도중 원래 차선 12 m 뒤에 제동하지 않는 10 m/s 차량이 나타나면 추돌당했습니다(개발 중 측정).
- 전체 차선 회피는 `CAR`로 분류된 물체에만 적용됩니다. 트럭과 버스는 원본 규칙을 따릅니다.
- 교차로 안의 차량에는 적용하지 않으며, 이동할 옆 차선이 없으면 회피하지 않습니다.
- 양방향 시연 모드(`INTERACTIVE_STATIC_AVOIDANCE_DEMO=1`)는 해시가 고정된 별도 빌드가 필요합니다. 이 바이너리는 저장소에 없고 현재 소스로 같은 파일이 나오는지도 확인되지 않았습니다.

## 6. EKF Localizer

**원본**: Autoware Core 1.9.0 `localization/autoware_ekf_localizer` (확장 칼만 필터 위치 추정, Extended Kalman Filter)

### 기존 문제점

새 위치(pose) 또는 속도(twist) 측정값이 없는 주기에도 지연 게이트(delay gate)와 마할라노비스 게이트(Mahalanobis gate)가 경고로 보고됩니다.

### 원인

코드에서 추정했습니다. 원본은 매 주기 두 게이트의 통과 여부를 `false`로, 관련 값을 NaN으로 초기화합니다. 대기열(queue)이 비면 이 값이 갱신되지 않은 채 진단 함수로 전달돼 `WARN`이 됩니다. 이 수정을 시작한 당시의 기록은 남아 있지 않습니다.

### 수정 방법

해당 주기의 `queue_size`가 0보다 클 때만 두 게이트의 진단을 추가합니다. pose와 twist에 똑같이 적용합니다. 필터의 예측, 갱신, 공분산(covariance) 계산은 바꾸지 않았습니다.

### 수정된 파일과 함수

| 파일 | 함수 또는 용도 |
|---|---|
| 원본 `localization/autoware_ekf_localizer/src/ekf_localizer.cpp` | `EKFLocalizer::timer_callback()` |
| `third_party/v4_overlays/ekf-localizer/ekf_localizer.patch` | 복원한 수정 패치 |
| `scripts/run/build_ekf_localizer.sh` | 빌드 및 SHA-256 비교 |
| `runtime-libs/libautoware_ekf_localizer.so` | 실행에 사용하는 바이너리 |

### 소스 복원과 빌드

수정 소스는 유실된 상태였습니다. 배포된 바이너리와 원본 라이브러리의 역어셈블(disassembly) 결과를 비교해 패치를 복원했습니다. 다음 조건으로 다시 빌드한 파일은 배포된 바이너리와 바이트 단위로 같습니다.

- Docker 이미지: `self-driving-car/autoware-carla:1.9.0-readyfix`
- 소스 경로: `/trial/ekf_localizer`
- 빌드 형식: `CMAKE_BUILD_TYPE=Release`
- SHA-256: `74d95aa6521207d7647f83d9581846dcc32c85e4ad412fd2a7b057130505d3bb`

빌드 스크립트는 결과의 SHA-256을 출력하고 위 값과 비교합니다. 패치의 주석은 복원하면서 새로 쓴 것이며 원래 주석은 알 수 없습니다.

### 개선 효과

측정 기록 없음. 코드상으로는 측정값이 없는 주기의 불필요한 게이트 경고가 사라집니다. 위치 정확도를 높이는 수정은 아닙니다.

### 현재 한계

- 측정값이 계속 들어오지 않는 상황은 게이트 진단이 아니라 기존의 미갱신 횟수(`no_update_count`) 진단으로 확인해야 합니다.
- 실행 스크립트는 위 SHA-256과 다른 라이브러리를 거부합니다. 소스를 바꾸면 스크립트의 해시도 함께 바꿔야 합니다.
- 기본 적용 조건은 Town03, `corrected_v4` 지도, CARLA Ground Truth 위치 추정입니다. 다른 구성은 이미지의 원본 라이브러리를 사용합니다.

## 오버레이 빌드와 마운트

수정본은 Docker 이미지의 Autoware를 고치지 않고 실행할 때 덧씌웁니다(overlay). 처리는 `scripts/run/interactive_persistent_demo_v4.sh`가 맡습니다.

1. `build_v4_source_overlay()`가 네트워크를 끈 임시 컨테이너에서 `colcon build`를 실행합니다. 소스는 읽기 전용이며 옵션은 `BUILD_TESTING=OFF`, `CMAKE_BUILD_TYPE=Release`입니다.
2. 결과는 `runtime-builds/<Docker 이미지 ID>/<모듈명>/`에 저장합니다. 이미지가 바뀌면 다른 폴더를 사용하며, 이 폴더는 Git에서 제외됩니다.
3. 결과를 실행 컨테이너의 `/tmp/v4-<모듈명>`에 읽기 전용으로 연결하고 각 `local_setup.bash`를 읽은 뒤 Autoware를 시작합니다.
4. EKF는 시작할 때 빌드하지 않습니다. SHA-256을 확인한 라이브러리 파일을 이미지의 원본 위치에 읽기 전용으로 연결합니다.
5. 실행 후 `scripts/run/verify_bpp_frenet_kink_runtime.py`로 차선 변경과 정적 장애물 회피, 갓길 정차 라이브러리가 실제로 로드됐는지 확인합니다.

원본과 비교할 때는 아래 환경 변수로 수정본을 끌 수 있습니다.

| 모듈 | 끄는 방법 | 참고 |
|---|---|---|
| bpp-lane-speed | `CROWN_BPP_LANE_SPEED=0` | 원본 대신 Frenet 역방향 진행 방지 패치만 적용한 빌드를 사용 |
| bpp-recovery | `CROWN_BPP_PATH_RECOVERY=0` | |
| gp-passenger-shift | `CROWN_PASSENGER_FORWARD_PARKING=0` | 승객 주행의 주차 방식 제한도 함께 꺼짐 |
| static-full-lane | `INTERACTIVE_FULL_LANE_AVOIDANCE=0` | 관련 정지 및 감속 설정도 함께 꺼짐 |
| EKF Localizer | `TOWN03_EKF_LOCALIZER_LIBRARY=` (빈 값) | |
| start-planner-recovery | 없음 | 항상 적용 |

시작 과정에서는 오버레이에 포함된 시험을 실행하지 않습니다(`BUILD_TESTING=OFF`). 이와 별도로 `scripts/run/build_bpp_frenet_kink_fix.sh`가 Frenet 역방향 진행 방지 패치만 적용한 빌드를 만들고 시험합니다. 빌드 캐시가 없으면 이때 GitHub에서 원본 소스를 내려받으므로 네트워크가 필요합니다. 기본 실행에서는 이 빌드 대신 bpp-lane-speed가 사용됩니다.

## 라이선스

Autoware Universe와 Core는 Apache License 2.0을 따르며, 수정본도 원본의 저작권 및 라이선스 표기를 유지합니다. 출처와 고지는 [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md), 라이선스 전문은 [Apache 2.0](../licenses/CenterPoint-Apache-2.0-LICENSE.txt)에서 확인할 수 있습니다.
