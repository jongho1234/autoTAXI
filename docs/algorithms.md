# 알고리즘 설명

이 문서는 CARLA 0.9.15 Town03와 Autoware 1.9.0(ROS 2 Jazzy)으로 만든 자율주행 택시의 주요 알고리즘을 **현재 코드 기준**으로 설명합니다. 기준 실행 경로는 [interactive_persistent_demo_v4.sh](../scripts/run/interactive_persistent_demo_v4.sh)의 기본값(Town03, `corrected_v4` 지도, Ford Crown)입니다. 다른 실행 스크립트나 환경 변수를 쓰면 동작이 달라질 수 있습니다.

- 수치는 설정 파일이나 코드에 있는 값입니다. 실행 중에 바뀌는 값은 "실행 시"라고 적었습니다.
- 주행 결과는 **개발 중 측정**이라고 표시했습니다. 정해진 장면에서 소수 회 주행한 결과이며, 일반 성능이나 안전을 보장하지 않습니다.
- 설치된 Autoware가 제공하고 이 저장소가 바꾸지 않은 값은 여기서 단정하지 않습니다.

## 목차

1. [Dijkstra 경로 탐색](#1-dijkstra-경로-탐색)
2. [다중 목적지 최적화](#2-다중-목적지-최적화)
3. [Frenet 차선 변경](#3-frenet-차선-변경)
4. [PathShifter](#4-pathshifter)
5. [정지 차량 회피](#5-정지-차량-회피)
6. [CenterPoint 인식과 미분류 물체 정지](#6-centerpoint-인식과-미분류-물체-정지)
7. [갓길 정차](#7-갓길-정차)
8. [승객 탑승 및 하차](#8-승객-탑승-및-하차)
9. [강우 대응 및 재출발](#9-강우-대응-및-재출발)
10. [회전교차로](#10-회전교차로)
11. [앞차 추종과 제동](#11-앞차-추종과-제동)
12. [Route Ownership](#12-route-ownership)

## 정답값과 인식값의 구분

이 시스템은 시뮬레이터 정답값(CARLA ground truth)과 LiDAR 인식을 함께 씁니다. 따라서 전체를 "센서만으로 주행"한다고 볼 수 없습니다.

| 정보 | 출처 | 구현 |
| --- | --- | --- |
| 자차 위치 | **CARLA 정답값** (EKF 입력) | [carla_ground_truth_localization.py](../scripts/run/carla_ground_truth_localization.py) |
| 신호등 상태 | **CARLA 정답값** (카메라 인식 안 씀) | [publish_carla_signals.py](../scripts/run/publish_carla_signals.py) |
| 도로별 차량 수 (경로 비용) | **CARLA 정답값** | [ground_truth.py](../src/dynamic_routing/ground_truth.py) |
| 날씨, 승객 NPC, 물리적 정지 확인 | **CARLA 정답값** | [weather_odd_monitor.py](../scripts/run/weather_odd_monitor.py), [passenger_door_sequence.py](../scripts/run/passenger_door_sequence.py) |
| 주행 중 주변 차량·보행자 | **LiDAR** + CenterPoint Tiny | [6절](#6-centerpoint-인식과-미분류-물체-정지) |
| 분류되지 않은 물체 | **LiDAR** 점군 | [unrecognized_obstacle_points.py](../scripts/run/unrecognized_obstacle_points.py) |

## 기본 실행에서 켜지는 기능

| 기능 | 기본값 | 제어 변수 |
| --- | --- | --- |
| CenterPoint Tiny 인식 | 켜짐 | `TOWN03_SAFE_PERCEPTION=1` |
| 정답 물체를 계획에 입력 | **꺼짐** | `INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS=0` |
| 차로 전체를 비키는 회피 | 켜짐 | `INTERACTIVE_FULL_LANE_AVOIDANCE=1` |
| 수정한 차선 변경 모듈 | 켜짐 | `CROWN_BPP_LANE_SPEED=1` |
| 가상 승객 서비스 | 켜짐 | `INTERACTIVE_PASSENGER_SIMPLE=1` |
| 힘 기반 제동 | 켜짐 (Ford Crown) | `CROWN_ISOLATED_FORCE=1` |
| 자체 앞차 대응 모듈 | **꺼짐** | `INTERACTIVE_FRONT_VEHICLE_RESPONSE=0` |
| 제동 거리 감시 | **꺼짐** | `GUI_BRAKING_GUARD_ENABLE=0` |

---

## 1. Dijkstra 경로 탐색

**목적.** 출발 위치에서 목적지까지 거리, 교통량, 차선 변경 부담을 합한 비용이 가장 작은 차로 순서를 찾습니다.

**입력.** 벡터 지도(Lanelet2), 출발·목적지 위치, 차단 도로, 도로별 차량 수, 차선 변경 계획기(BPP, Behavior Path Planner)의 현재 파라미터.
**출력.** lanelet 순서. Autoware RouteHandler로 다시 검증한 뒤 경로로 설정합니다.

### 방법과 수식

[lanelet_graph.py](../src/dynamic_routing/lanelet_graph.py)의 `LaneletGraph`가 직진·좌우 차선 변경 연결을 그래프로 만듭니다. 비용은 [route_query.py](../src/dynamic_routing/route_query.py)의 `RouteQuery`와 [cost_model.py](../src/dynamic_routing/cost_model.py)가 계산합니다.

```math
C = D + 1300 \sum_{g} \frac{N_g}{\max(L_g,\,30)} + 20\,M
```

- $D$: 주행 거리(m). 첫 차로와 마지막 차로는 실제 출발·목적지 지점까지만 셉니다.
- $N_g$, $L_g$: 같은 방향 도로 묶음 $g$ 의 차량 수와 길이(m). 묶음에 들어갈 때 한 번만 더하므로 lanelet이 잘게 나뉘어 있어도 중복되지 않습니다.
- $M$: 차선 변경 횟수.

비용의 단위는 m로 환산한 값입니다. 예를 들어 130 m 도로에 차가 3대 있으면 30 m를 더합니다.

**탐색.** 상태는 (현재 차로, 경유 진행도, 지나온 도로 순서)입니다. 같은 상태에서 비용과 위치가 모두 나쁜 후보는 버립니다. 목적지에서 거꾸로 계산한 최소 잔여 비용을 하한으로 쓰므로, 엄밀히는 A\*와 같은 방향성을 준 Dijkstra입니다. 비용이 같으면 차선을 일찍 바꾸는 경로를 고릅니다.

**차선 변경 가능 여부.** 연결만 있다고 허용하지 않고, `change_distance()`로 필요한 길이를 계산합니다. 횡이동량 $w$, 횡가속도 한계 $a$, 횡저크(jerk) 한계 $j$, $r=a/j$ 일 때 횡이동 시간은 다음과 같습니다.

```math
T = \begin{cases}
4\sqrt[3]{\dfrac{w}{2j}} & w \le 2jr^3 \\[2ex]
4r + 2p,\quad p = \dfrac{-3ar + \sqrt{(3ar)^2 + 4a(w - 2ar^2)}}{2a} & w > 2jr^3
\end{cases}
```

```math
L_{\text{필요}} = v_{\min}\,(T_{\text{준비}} + T) + L_{\text{여유}}
```

이 길이가 두 차로의 공통 구간에 들어가지 않으면 그 차선 변경은 쓰지 않습니다. 파라미터는 실행 중인 BPP에서 읽으며, 값을 얻지 못하면 차선 변경을 불가능으로 봅니다.

**회전교차로.** `unroll_ring()`이 고리를 한 줄의 거리 축으로 펴서 진입점부터 셉니다. `laps_ring()`은 한 바퀴를 넘는 경로를 막습니다.

**차단과 재탐색.** 차단된 lanelet은 탐색에서 제외합니다(`partial_block_policy: exclude`). 주행 중 재탐색은 [autoware_reroute.py](../src/dynamic_routing/autoware_reroute.py)의 `AutowareReroute`가 맡습니다. BPP가 허용 신호를 보내고, 차선 변경 중이 아니며, 도로 순서가 실제로 달라지고, 비용이 더 작을 때만 `/api/routing/change_route`를 요청합니다. 남은 경로가 차단되었으면 비용 비교 없이 떠납니다.

**대안 경로.** [road_network.py](../src/dynamic_routing/road_network.py)의 `second_road_path()`가 첫 경로와 도로 순서가 다른 후보 중 가장 싼 것을 찾습니다. 거리와 비용이 **둘 다** 2배를 넘을 때만 버립니다. 이 결과는 화면 표시용입니다.

### 주요 파라미터

[config/dynamic_routing.yaml](../config/dynamic_routing.yaml)

| 파라미터 | 값 | 뜻 |
| --- | --- | --- |
| `vehicle_density_m2_per_vehicle` | 1300 | 교통 가중치 |
| `min_road_length_m` | 30 | 짧은 도로의 밀도 과대 계산 방지 |
| `lane_change_m_per_change` | 20 | 차선 변경 1회 비용 |
| `max_states` / `max_seconds` | 30000 / 2.0 s | 탐색 한도 |
| `ground_truth_period_s` / `ground_truth_timeout_s` | 2.0 / 6.0 s | 차량 수 갱신 / 유효 시간 |
| `cooldown_s` | 10 s | 재탐색 간 최소 간격 |
| `excluded_transitions` | 2346 → 11640 | 쓰지 않는 연결 |

### 실패할 때와 한계

- 갈 수 있는 길이 없으면 경로를 만들지 않고 NO ROUTE로 알립니다. 주행 중 남은 경로가 차단되고 우회로도 없으면 3초 뒤 정지(HOLD)를 요청합니다(`hold_for_block()`).
- 교통량은 센서가 아니라 CARLA 정답값이며, 현재 차량 수만 쓰고 미래 교통은 예측하지 않습니다.
- 신호 대기 시간과 도로별 속도는 비용에 없습니다. 최단 "시간" 경로가 아닙니다.
- 같은 설정 파일의 `congestion` 벌점은 이전 모델이며, `cost_weights`가 있으면 쓰지 않습니다.

**개발 중 측정.** 240개 경로 비교에서 교통량 때문에 경로가 바뀐 비율은 차량 20대에서 10%, 60대에서 16%였습니다.

---

## 2. 다중 목적지 최적화

**목적.** 승객이 목적지를 2~4개 지정하면 전체 이동 비용이 가장 작은 방문 순서를 고릅니다.

**입력.** 탑승 위치(또는 방금 멈춘 위치), 남은 목적지, 차단 도로, 실시간 교통 비용.
**출력.** 방문 순서와 바로 다음 목적지.

### 방법과 수식

구현은 [interactive_pose_manager.py](../scripts/run/interactive_pose_manager.py)의 `select_nearest_destination_goal()`입니다. 이름은 "가장 가까운 목적지"지만, 실제로는 **모든 순서를 비교하는 완전 탐색**입니다.

```math
\pi^* = \arg\min_{\pi}\left[ c(s,\pi_1) + \sum_{k=1}^{n-1} c(\pi_k,\pi_{k+1}) \right]
```

$s$ 는 현재 정차 위치, $c$ 는 두 정차 지점 사이의 Dijkstra 비용입니다. 목적지는 최대 4개이므로 순서는 최대 $4! = 24$ 가지입니다. 출발점으로 돌아오는 비용은 넣지 않습니다.

구간 비용은 `_passenger_directed_distance()`가 계산합니다. 실제 정차 지점 사이의 거리에 1절의 교통 비용을 더하고 차단 도로를 뺍니다. 일방통행을 따르므로 $c(A,B)$ 와 $c(B,A)$ 는 다릅니다.

**다시 계산하는 시점.** 승객이 탄 직후, 그리고 경유지마다 문을 닫은 뒤입니다. 그때의 실제 정차 위치에서 남은 목적지만으로 다시 계산합니다. 주행 중에는 순서를 바꾸지 않습니다.

### 주요 파라미터

별도 가중치는 없고 [config/dynamic_routing.yaml](../config/dynamic_routing.yaml)의 교통 비용을 씁니다. 경유지 1~3개와 최종 목적지 1개라는 제한은 [npc.py](../src/passenger/npc.py)에서 검사합니다.

### 실패할 때와 한계

- 남은 목적지 중 하나라도 정차 위치를 찾지 못하거나, 모두 방문하는 순서가 없으면 선택 전체가 실패합니다. 일부만 방문하지 않습니다.
- 순서 계산에는 **차선 변경 비용과 차선 변경 가능 길이가 빠져 있습니다.** 따라서 실제 경로 비용과 조금 다를 수 있습니다.
- 교통 비용이 주행 중 바뀌어도 다음 정차 때까지 순서는 그대로입니다.

---

## 3. Frenet 차선 변경

**목적.** 경로를 따르는 차선 변경에 부드러운 곡선을 만듭니다.

**입력.** 준비 구간의 끝 상태(위치, 속도, 가속도), 목표 차로 중심선, 주변 물체.
**출력.** 안전 검사를 통과한 차선 변경 경로.

### 방법과 수식

Autoware 차선 변경 모듈을 수정한 [bpp-lane-speed](../third_party/v4_overlays/bpp-lane-speed)를 씁니다. 원래는 차로 끝 근처에서만 Frenet을 우선했지만, 여기서는 일반 차선 변경 전체에서 먼저 시도합니다([scene.cpp](../third_party/v4_overlays/bpp-lane-speed/src/scene.cpp) `get_lane_change_paths()`).

목표 차로 중심선을 따라가는 거리 $s$ 와 옆으로 떨어진 거리 $d$ 를 각각 5차 다항식(quintic polynomial)으로 만듭니다.

```math
s(t)=\sum_{i=0}^{5} a_i t^i,\qquad d(t)=\sum_{i=0}^{5} b_i t^i,\qquad 0 \le t \le T
```

횡이동 시간 $T$ 는 횡저크와 횡가속도 한계에서 구합니다. 종방향 끝 조건은 [path.cpp](../third_party/v4_overlays/bpp-lane-speed/src/utils/path.cpp)의 `init_sampling_parameters()`가 정합니다.

```math
v_1=\max(v_{\min},\,v_0+a_0T),\qquad
s_1=\min\!\left(s_{\text{end}},\; s_0+\frac{v_0+v_1}{2}T\right)
```

**뒤로 가는 곡선 거부.** 목표 차로의 기준선이 짧으면 $s_1$ 은 $s_{\text{end}}$ 로 잘리지만 $v_1$ 과 $T$ 는 그대로입니다. 이때 다항식이 앞으로 갔다가 뒤로 되돌아오는 모양이 될 수 있습니다. 그래서 두 번 검사합니다.

```math
\dot s(t) \ge -10^{-3}\ \text{m/s},\qquad s_i \ge s_{i-1} - 10^{-3}\ \text{m}
```

첫째는 [frenet_progress.hpp](../third_party/v4_overlays/bpp-lane-speed/include/autoware/behavior_path_lane_change_module/utils/frenet_progress.hpp)의 `check_longitudinal_progress()`, 둘째는 `generate_frenet_candidates()`입니다. 실제로 실패했던 조건은 [test_frenet_longitudinal_progress.cpp](../third_party/v4_overlays/bpp-lane-speed/test/test_frenet_longitudinal_progress.cpp)에 남아 있습니다.

남은 후보는 평균 곡률이 작은 순서로 정렬하고, 충돌 검사를 처음 통과한 것을 씁니다.

### 주요 파라미터

overlay에 포함된 [lane_change.param.yaml](../third_party/v4_overlays/bpp-lane-speed/config/lane_change.param.yaml)

| 파라미터 | 값 |
| --- | --- |
| 횡저크 `lateral_jerk` | 0.5 m/s³ |
| 횡가속도 최소 / 최대 | 0.4 / 0.65 m/s² |
| 최소 차선 변경 속도 | 2.78 m/s |
| 준비 시간 | 2.0 ~ 4.0 s |
| `th_average_curvature` | 0.015 1/m |

실행 시 실제로 읽는 파일은 설치된 Autoware의 설정입니다. 1절의 경로 탐색은 실행 중인 값을 직접 조회합니다.

### 실패할 때와 한계

- 안전한 Frenet 후보가 없으면 [PathShifter](#4-pathshifter)로 넘어갑니다.
- 되돌아가는 후보는 고치지 않고 버립니다. 공간이 짧으면 후보가 하나도 남지 않을 수 있습니다.

---

## 4. PathShifter

**목적.** Frenet으로 안전한 경로를 만들지 못했을 때 쓰는 예비 방법입니다. 정지 차량 회피(5절)도 같은 방식을 씁니다.

**입력.** 기준 경로, 횡이동량, 속도, 횡가속도·횡저크 한계.
**출력.** 기준 경로를 옆으로 민 경로.

### 방법과 수식

저크가 일정한 구간을 이어 붙여 횡이동을 만듭니다. 횡이동량 $d$, 저크 한계 $j$, 가속도 한계 $a$ 에 대해 필요한 시간과 길이는 다음과 같습니다.

```math
T_j=\sqrt[3]{\frac{32|d|}{j}},\qquad T_a=\sqrt{\frac{8|d|}{a}},\qquad L = v\,T
```

저크만 제한될 때 $T_j$ 는 1절의 $4\sqrt[3]{w/2j}$ 와 같은 값입니다.

차선 변경에서는 `get_path_using_frenet()`이 안전한 후보를 찾지 못하면 [scene.cpp](../third_party/v4_overlays/bpp-lane-speed/src/scene.cpp)의 `get_path_using_path_shifter()`를 부릅니다. 준비 구간, 주변 물체, 충돌 검사는 Frenet과 **같은 것**을 쓰므로, 예비 방법이라고 안전 기준이 낮아지지 않습니다.

**주요 파라미터.** 3절과 같은 파일의 횡저크·횡가속도 한계를 씁니다.

### 실패할 때와 한계

- 두 방법이 모두 실패하면 차선을 바꾸지 않고 현재 차로에 머뭅니다.
- 기준 경로를 옆으로 미는 방식이라, 급하게 굽은 곳에서는 실제 곡률이 커질 수 있습니다.

---

## 5. 정지 차량 회피

**목적.** 차로를 막고 멈춘 차량을 옆 차로로 완전히 비켜 지나간 뒤 원래 차로로 돌아옵니다(Static Obstacle Avoidance).

**입력.** 추적된 정지 차량, 기준 경로, 같은 방향 옆 차로, 신호 상태.
**출력.** 횡이동 경로와 접근 속도.

### 방법과 수식

[static-full-lane](../third_party/v4_overlays/static-full-lane)은 Autoware 정적 회피 모듈을 수정한 것입니다.

**대상.** 승용차(CAR)로 분류되고 멈춰 있으며, 차체가 기준 경로를 가로막을 때입니다(`blocksReferencePath()`, [full_lane_target.hpp](../third_party/v4_overlays/static-full-lane/src/full_lane_target.hpp)). 목표 차로는 같은 방향의 인접 차로이며(`fullLaneTarget()`), 빨간 신호를 기다리는 차로에서는 쓰지 않습니다.

**횡이동 길이.** [helper.hpp](../third_party/v4_overlays/static-full-lane/include/autoware/behavior_path_static_obstacle_avoidance_module/helper.hpp)의 `getFullLaneShiftLength()`

```math
L(d,v)=\max\!\left(12,\;\; 2\Delta s + v\cdot\max\!\left(\sqrt{\frac{8|d|}{a}},\;\sqrt[3]{\frac{32|d|}{j}}\right)\right)
```

$d$ 는 횡이동량, $\Delta s$ 는 경로점 간격, $a=1.2\ \text{m/s}^2$, $j=1.0\ \text{m/s}^3$ 입니다.

**속도 선택.** `getFullLaneShiftSpeed()`는 남은 거리 안에 들어가는 가장 빠른 속도를 이분 탐색(12회)으로 찾습니다. 범위는 1.39 m/s부터 5.0 m/s입니다.

**접근 속도.** 남은 거리 $x$ 에서 목표 속도 $v_f$ 까지 $1.5\ \text{m/s}^2$ 로 줄이도록 속도를 제한합니다.

```math
v(x)=\sqrt{v_f^2 + 2\cdot1.5\cdot x}
```

**검증.** 차체 전체가 목표 차로 안에 있는지, 그 차로의 다른 정지 차량과 겹치지 않는지, 뒤에서 오는 차와 충돌하지 않는지 검사합니다.

**복귀.** 복귀 길이는 Autoware 기본 길이와 $L(d, \max(v, 1.39, 6.0))$ 중 짧은 쪽입니다. 앞에 정지 차량이 또 있으면 그 전에 피할 수 있는 위치를 복귀 한계로 씁니다.

**흔들림 방지.** 인식이 한 주기 끊겨 물체가 사라져도 1.0초 안에는 이미 승인된 회피를 취소하지 않습니다([scene.cpp](../third_party/v4_overlays/static-full-lane/src/scene.cpp) `target_lost_time`).

### 주요 파라미터

실행 시 [interactive_persistent_demo_v4.sh](../scripts/run/interactive_persistent_demo_v4.sh)가 설치된 설정에 덮어쓰는 값입니다.

| 파라미터 | 값 |
| --- | --- |
| `use_lane_type` | `same_direction_lane` |
| 주차 여부가 모호한 차량의 정지 판정 시간 `th_stopped_time` | 1.0 s |
| `full_lane_departure_speed` | 5.0 m/s |
| `full_lane_return_speed` | 6.0 m/s |
| 횡가속도 한계 | 1.2 m/s² |
| 보행자·미분류 물체 회피 | 끔 (정지로 대응) |

### 실패할 때와 한계

- 가장 느린 속도로도 공간이 모자라거나 옆 차로가 안전하지 않으면 비키지 않고 앞차 뒤에서 멈춰 기다립니다.
- 트럭, 버스, 보행자, 미분류 물체는 차로 전체 회피의 대상이 아닙니다.
- 중앙선을 넘어 피하지 않습니다.
- 정지 차량 간격이 35 m인 장면에서는 2회 중 1회가 세 번째 차 뒤에서 멈췄습니다(개발 중 측정). 이미 옆 차로로 이동한 뒤 뒤차가 감속하지 않으면 충돌할 수 있습니다.

**개발 중 측정.** 복귀 완료까지의 거리와 시간이 57.5 m / 10.6초에서 37.9 m / 6.6초로 줄었습니다. 정지 차량 간격 45 m의 연속 회피에서는 충돌이 없었습니다.

---

## 6. CenterPoint 인식과 미분류 물체 정지

**목적.** LiDAR로 차량과 보행자를 찾고, 신경망이 분류하지 못한 물체 앞에서도 멈춥니다.

**입력.** 시뮬레이션 LiDAR 점군.
**출력.** 추적된 물체 목록, 추적 상자 밖에 남은 점군.

### 방법과 수식

**1) 점군 정리.** [persistent_carla_interface.py](../scripts/run/persistent_carla_interface.py)가 관심 영역(ROI, Region of Interest)만 남깁니다.

```math
-80 < x < 100,\qquad |y| < 40,\qquad z < 2.2 + 0.06\sqrt{x^2+y^2}\quad(\text{m})
```

높이 한계가 거리에 따라 커지는 것은 오르막의 먼 점이 잘리지 않게 하기 위해서입니다.

**2) 물체 인식.** CenterPoint Tiny([설정](../assets/models/centerpoint_tiny/centerpoint_tiny_ml_package.param.yaml))가 승용차, 트럭, 버스, 자전거, 보행자를 찾고, Autoware가 추적합니다.

**3) 미분류 점 추출.** [unrecognized_obstacle_points.py](../scripts/run/unrecognized_obstacle_points.py)가 지면을 뺀 점군에서 추적 상자(0.6 m 확대) 안의 점을 지웁니다. 상자는 점군 시각까지 속도로 옮겨 맞춥니다.

```math
P_{\text{미분류}} = P_{\text{장애물}} \setminus \bigcup_i \text{Box}_i(t)^{+0.6\,\text{m}}
```

**4) 정지.** 남은 점군을 Autoware `obstacle_stop`에 넣습니다. 연결은 [prepare_carla_ground_truth_launch.py](../scripts/run/prepare_carla_ground_truth_launch.py)가 합니다. 인식된 차는 이 점군에서 빠지므로 회피(5절)할 수 있고, 분류되지 않은 물체는 정지로 처리합니다.

### 주요 파라미터

| 항목 | 값 | 파일 |
| --- | --- | --- |
| LiDAR | 128채널, 100 m, 초당 2,304,000점 | [town03_front_vehicle_long_range_lidar.yaml](../config/candidates/town03_front_vehicle_long_range_lidar.yaml) |
| 신경망 입력 범위 | 전후좌우 ±76.8 m | CenterPoint 설정 |
| 격자 크기 | 0.32 × 0.32 m | CenterPoint 설정 |
| 점수 기준 | 승용차 0.20, 나머지 0.35 | CenterPoint 설정 |
| 정지 여유 거리 `stop_margin` | 8.0 m 이상 | 실행 시 설정 |

### 실패할 때와 한계

- 추적 정보가 0.6초, 자세 정보가 0.3초보다 오래되면 점을 지우지 않고 **전체 점군을 그대로 보냅니다.** 덜 멈추는 쪽이 아니라 더 멈추는 쪽으로 실패합니다.
- LiDAR는 100 m까지 보지만 신경망은 76.8 m까지만 봅니다. 그보다 먼 물체는 분류되지 않습니다.
- 보행자는 옆으로 피하지 않고 멈춥니다.
- [config/perception](../config/perception)의 군집화(clustering) 설정은 Town01용이며 이 기본 경로에서 쓰지 않습니다.
- 시뮬레이션 LiDAR 결과이므로 실제 센서 성능을 뜻하지 않습니다.

**개발 중 측정.** 차량 인식 거리가 40 m에서 75 m로 늘었습니다. 30 m 앞 보행자 장면에서는 8.3 m 앞에서 멈췄다가 다시 출발했습니다.

---

## 7. 갓길 정차

**목적.** 승객 가까이의 갓길에 차체 전체가 들어가는 정차 위치를 고르고, 앞으로만 움직여 들어갑니다.

**입력.** 지도의 갓길(`road_shoulder`) 영역, 승객·목적지 위치, 차량 크기.
**출력.** 뒤축 기준 정차 자세와 진입 경로.

### 방법과 수식

[shoulder_segments.py](../src/pull_over/shoulder_segments.py)의 `ShoulderMap`은 경계 끝점이 0.05 m 안에서 만나는 갓길 조각을 하나로 잇습니다. 정차 후보는 차체 외곽에 0.15 m를 더한 영역이 갓길 안에 모두 들어가야 합니다.

```math
\text{Footprint}(x,y,\psi)^{+0.15\,\text{m}} \subseteq \text{Shoulder}
```

[interactive_pose_manager.py](../scripts/run/interactive_pose_manager.py)의 `_select_passenger_goal_for_target()`이 50 m 안의 후보를 **뒷문에서 승객까지의 거리**가 짧은 순서로 고릅니다.

진입 경로는 Autoware Goal Planner가 만듭니다. 순서는 평행 이동(SHIFT), 전진 원호, 후진 원호이며, 승객 운행에서는 전진 방식을 씁니다.

### 주요 파라미터

[town03_goal_planner.param.yaml](../config/maps/town03_goal_planner.param.yaml)

| 파라미터 | 파일 값 | 승객 운행 시 |
| --- | --- | --- |
| 전방 탐색 거리 | 40 m | 0.1 m (반경 30 m 미만 굽은 길은 8 m) |
| 경계 여유 `margin_from_boundary` | 0.75 m | 0.25 m |
| 횡방향 간격 `lateral_offset_interval` | 0.5 m | 0.25 m |
| `minimum_request_length` | 0.0 m | 60.0 m |
| 정차 진입 속도 | 3.0 m/s | 같음 |
| 최대 감속도 / 저크 | 2.5 m/s² / 2.0 m/s³ | 같음 |

승객 운행용 값은 [gui_weather_runtime.py](../scripts/run/gui_weather_runtime.py)의 `begin_forward_recovery()`가 적용하고 끝나면 되돌립니다. 갓길 위에 승객이 있으면 굽은 길에서도 전방 탐색은 0.1 m로 유지합니다.

### 실패할 때와 한계

- 갓길 경로가 거부되면 다른 갓길을 최대 4곳, 30초 안에서 찾습니다. 그래도 없으면 맨 오른쪽 차로에 정차합니다(`RIGHTMOST_LANE_STOP`).
- 지도에 갓길이 없거나 폭이 좁은 곳은 쓸 수 없습니다.
- 정차 위치 앞으로 갓길이 20 m 이상 이어져야 합니다. 더 짧으면 Goal Planner가 진입 경로를 만들지 못해 후보에서 뺍니다.
- 실제 주정차 금지 규정은 판단하지 않습니다.

**개발 중 측정.** 경사 갓길 4곳에서 종방향 오차 0.7 m, 횡방향 오차 0.07 m 이내였습니다.

---

## 8. 승객 탑승 및 하차

**목적.** 승객 근처에 멈추고, 문을 열고 닫는 동안 차가 움직이지 않게 합니다.

**입력.** 탑승·목적지 위치, CARLA 정지 상태, 정지 명령 상태(HOLD).
**출력.** 문 제어, 승객 상태, 다음 구간 출발 요청.

### 방법

상태 전이는 [interactive_pose_manager.py](../scripts/run/interactive_pose_manager.py)가, 문 순서는 [passenger_door_sequence.py](../scripts/run/passenger_door_sequence.py)의 `PassengerDoorSequence`가 맡습니다.

```mermaid
stateDiagram-v2
    [*] --> 호출대기
    호출대기 --> 정차위치선택: 호출
    정차위치선택 --> 이동중: 경로 승인
    이동중 --> 탑승: 정지 확인
    탑승 --> 이동중: 문 닫힘
    이동중 --> 경유: 경유지 정지 확인
    경유 --> 이동중: 문 닫힘
    이동중 --> 하차: 최종 목적지 정지 확인
    하차 --> [*]: 문 닫힘
```

**정차 위치와 문 거리.** 문 중심은 뒤축에서 앞으로 0.7 m, 오른쪽으로 1 m로 봅니다. 후보는 이 점과 승객의 거리로 정렬하고, 문이 열리는 자리(앞 0.7 m, 오른쪽 1.6 m)에서 승객까지 1.9 m 이상인 후보를 우선합니다. 승객이 갓길 안에 서 있으면 차 앞부분이 닿지 않도록, 뒤축이 승객보다 6.02 m 이상 못 미친 후보를 우선합니다. 조건에 맞는 후보가 없으면 전체 후보에서 고릅니다.

**문 순서.** CARLA 0.9.15는 문 각도를 알려 주지 않으므로 시뮬레이션 시간으로 판단합니다([timed_carla_door.py](../src/passenger/timed_carla_door.py)).

| 단계 | 시간 |
| --- | --- |
| 문 열림 | 2.0 s |
| 열린 채 대기 | 3.0 s |
| (하차) 승객 표시 후 대기 | 3.0 s |
| 문 닫힘 | 2.0 s |

문을 열기 전에 HOLD 확정, 속도 0.05 m/s 미만, 브레이크 0.5 이상, 오른쪽 뒷문 주변의 차량·보행자 유무를 확인합니다. 문이 닫힐 때까지 출발 차단 파일(`passenger-rr-door-open`)이 남아 있어 주행을 시작할 수 없습니다.

### 주요 파라미터

[passenger_virtual_service.yaml](../config/passenger_virtual_service.yaml): 탑승·하차·정차 탐색 거리 각각 50 m.

### 실패할 때와 한계

- 문 주변에 다른 물체가 있거나(`RR_DOOR_NEARBY_ACTOR`), 문이 열린 동안 차가 0.05 m 이상 움직이거나, 전체가 35초를 넘으면 순서를 중단합니다.
- 탑승은 **가상 처리**입니다. 승객 NPC는 걸어와 타지 않고, 문이 열리면 사라지고 하차 때 다시 나타납니다.
- 경유지에서는 문만 열고 닫습니다.
- 문이 실제로 열렸는지는 확인할 수 없습니다(`physically_confirmed=False`).
- 별도의 3차원 문 간섭 검사([door_clearance.py](../src/passenger/door_clearance.py))는 기본 실행에서 쓰지 않습니다.

**개발 중 측정.** 뒷문과 승객 사이 거리가 4.4 m에서 2.7 m로 줄었습니다.

---

## 9. 강우 대응 및 재출발

**목적.** 비가 오면 갓길이나 현재 차로에 멈추고, 그치면 원래 목적지로 다시 출발합니다.

**입력.** CARLA 날씨, 현재 경로, 갓길 정보.
**출력.** 갓길 정차 경로, 정지 명령, 원래 목적지 복귀.

### 방법

[gui_weather_runtime.py](../scripts/run/gui_weather_runtime.py)의 `tick()`이 비를 감지하면 [gui_weather_executor.py](../scripts/run/gui_weather_executor.py)를 실행합니다.

1. **정지.** 먼저 정지하고 HOLD를 확인합니다.
2. **갓길 탐색.** 현재 갓길과 앞으로 지날 경로 옆 갓길에서 최대 5곳 정도를 고릅니다. 차를 다시 빼낼 수 있도록 앞쪽 공간이 20 m 이상인 곳을 우선합니다.
3. **이동.** 후보마다 경로 생성과 주행 가능 여부를 확인하고, 처음 통과한 곳으로 저속 이동합니다.
4. **대기.** 날씨가 정상으로 돌아올 때까지 멈춰 있습니다.
5. **재출발.** 마른 상태가 시뮬레이션 시간 5초 이상 이어지면 원래 목적지로 전진 복귀합니다. 승객이 타고 있으면 같은 운행을 이어 갑니다.

갓길 이동 제한 시간은 경로 길이 $\ell$ 에 맞춥니다.

```math
t_{\max} = \min\!\left(600,\;\max\!\left(120,\;30+\frac{2\ell}{0.8}\right)\right)\ \text{s}
```

### 주요 파라미터

| 항목 | 값 | 위치 |
| --- | --- | --- |
| 비 판정 | 강수량 ≥ 10 | `--rain-threshold` 기본값 |
| 정상 판정 | 강수량 0, 젖음 0, 구름 ≤ 20, 안개 ≤ 5, 태양 고도 ≥ 10° | [config/odd.yaml](../config/odd.yaml) |
| 갓길 이동 중 가속도 / 저크 | 0.5 m/s² / 0.5 m/s³ | `speed_profile()` |
| 갓길 후보 조건 | 전방 10 m 이상, 방향 차 60° 이내 | [pull_over_selection.yaml](../config/pull_over_selection.yaml) |

### 실패할 때와 한계

- 쓸 수 있는 갓길이 없으면 현재 자리에 정지를 유지합니다(`MINIMUM_RISK_STOP`).
- 맨 오른쪽 차로로 옮겨 정차하는 코드(`execute_rightmost_fallback()`)와 설정은 있지만, 현재 실행 흐름(`run_cycle()`)에서는 **호출하지 않습니다.**
- 화면 도로 번호 72에서는 갓길을 찾지 않고 차로 안에 멈추도록 코드에 고정되어 있습니다.
- 정상 판정이 비 판정보다 엄격합니다. 비가 그쳐도 노면이 젖어 있거나 구름이 많으면 출발하지 않습니다.
- 승객 탑승 중 복귀하다가 다시 비가 오면 자동으로 재시도하지 않고 정지를 유지합니다.
- 탑승 전 승객에게 가던 중이면 호출을 취소하고 날씨가 갠 뒤 다시 호출합니다.
- 교차로 우회전 직전에 비가 오면 교차로 안에 멈춘 뒤 재출발하지 못한 사례가 있습니다(개발 중 측정).

---

## 10. 회전교차로

**목적.** 중앙 회전교차로를 2차로 고리로 다루고, 안에서 도는 차에게 양보하며 진입합니다.

**입력.** Town03 벡터 지도, 실제 차선 표시 증거, 주변 차량 예측 경로.
**출력.** 회전교차로 정보가 들어간 지도, 진입·양보 판단.

### 방법과 수식

**지도.** [town03_v4_roundabout.py](../scripts/maps/town03_v4_roundabout.py)가 다음을 처리합니다.

- 나란한 고리 차로 14쌍을 점선 경계로 이어 고리 안 차선 변경을 허용합니다. 실제 점선이 표본의 85% 이상에서 확인된 쌍만 처리합니다.
- 진입 7개, 진출 10개와 내부 차로를 묶은 회전교차로 규제 요소(regulatory element)를 추가합니다.
- 지나치게 긴 진입 차로 4개를 나눠 정지선 위치를 바로잡습니다.

**경로.** 1절의 고리 처리로 한 바퀴 안에서 진출하는 길을 찾습니다.

**양보.** Autoware Roundabout 모듈이 자차와 다른 차가 충돌 영역을 쓰는 시간을 비교합니다. 자차 통과 시간이 $[t_{\text{in}}, t_{\text{out}}]$ 일 때, 다른 차가 다음 구간에 있으면 기다립니다.

```math
[\,t_{\text{in}} - 1.5,\;\; t_{\text{out}} + 1.0\,]\ \text{s}
```

방향지시등은 진입할 때 왼쪽, 나갈 때 오른쪽입니다.

### 주요 파라미터

[town03_roundabout.param.yaml](../config/maps/town03_roundabout.param.yaml)

| 파라미터 | 값 | 기존 값 |
| --- | --- | --- |
| `collision_start_margin_time` | 1.5 s | 3.0 s |
| `collision_end_margin_time` | 1.0 s | 2.0 s |
| `minimum_default_velocity` | 2.5 m/s | – |

### 실패할 때와 한계

- 지도 해시나 차선 증거가 예상과 다르면 지도 생성을 중단합니다. 다른 지도에는 그대로 쓸 수 없습니다.
- 차가 계속 이어지면 오래 기다립니다. 차 간격 12.5초에서는 진입했고, 8.4초에서는 75초 이상 기다렸습니다(개발 중 측정).
- 여유 시간을 기존 값보다 줄였으므로, 인식이나 예측이 틀리면 여유가 그만큼 작습니다.

**개발 중 측정.** 48개 경로 비교에서 우회가 13개에서 8개로, 경로 없음이 3개에서 0개로 줄었습니다.

---

## 11. 앞차 추종과 제동

**목적.** 앞차와 거리를 두고 따라가거나 멈추며, 요청한 감속도와 실제 감속도를 맞춥니다.

**입력.** 추적된 앞차, 미분류 점군, 계획 속도, 실제 속도.
**출력.** 속도 계획, 가속·제동 명령, 차체에 주는 제동력.

### 실제로 쓰는 구성

이 저장소의 [src/front_vehicle_response](../src/front_vehicle_response)는 **기본으로 꺼져 있습니다.** 실제 동작은 Autoware 모듈이 맡습니다.

| 단계 | 담당 | 이 저장소의 설정 |
| --- | --- | --- |
| 정지 | `obstacle_stop` | `stop_margin` 8 m 이상, 점군 검사 사용 |
| 옆 물체 근처 감속 | `obstacle_slow_down` | 정지 물체 옆 3.0 ~ 4.0 m/s, 시간 여유 4.0 s |
| 신호 정지 | `traffic_light` | `stop_margin` 2.0 m |
| 속도 평활화 | velocity smoother | [town03_crown_velocity_smoother.param.yaml](../config/maps/town03_crown_velocity_smoother.param.yaml), [town03_planning_common.param.yaml](../config/maps/town03_planning_common.param.yaml) |
| 종방향 제어 | PID 제어기 | [town03_longitudinal.param.yaml](../config/maps/town03_longitudinal.param.yaml) |
| 실제 제동 | 힘 기반 제동 | [controller.py](../src/carla_force_brake/controller.py) |

움직이는 앞차와의 간격 유지는 설치된 Autoware의 기본 구성에 따르며, 이 저장소는 그 파라미터를 바꾸지 않습니다.

### 제동 수식

CARLA의 브레이크 페달은 요청보다 훨씬 강하게 작동할 수 있습니다. 그래서 주행 중에는 페달 대신 차체에 직접 힘을 줍니다(`ForceController.step()`).

```math
a_{\text{목표}} = \min\big(f(\text{페달}),\,-a_{\text{명령}}\big)
```

```math
e = \operatorname{clip}\big(a_{\text{목표}} + 0.65\,(a_{\text{목표}} - a_{\text{측정}}) + a_{\text{보정}},\;0.05,\;a_{\text{목표}}\big)
```

```math
\vec F = -m\,\min\!\left(e,\;\frac{v-0.06}{\Delta t}\right)\frac{\vec v}{|\vec v|}
```

- $f$ 는 페달 값을 감속도로 바꾸는 꺾은선이며, 최대 7 m/s²입니다.
- $a_{\text{보정}}$ 은 엔진 브레이크 몫을 빼는 값으로 −1.5 ~ 0 m/s² 범위입니다.
- $e$ 의 변화율은 12 m/s³로 제한합니다.
- 측정 감속도에서는 경사의 중력 성분을 뺍니다.
- 속도가 0.08 m/s 이하가 되면 일반 브레이크로 넘겨 정지를 유지합니다.

### 주요 파라미터

| 항목 | 값 |
| --- | --- |
| 일반 가속도 범위 | −1.5 ~ 2.5 m/s² |
| 한계 가속도 범위 | −2.5 ~ 3.0 m/s² |
| PID `kp` / `ki` / `kd` | 1.0 / 0.1 / 0.0 |
| `max_i_effort` | 파일 1.0, 힘 기반 제동을 켜면 실행 시 0.1 |
| 비상 감속 명령 `emergency_acc` | −5.0 m/s² |
| 편안한 비상 정지(MRM) | 감속 −2.0 m/s², 저크 −1.0 m/s³ |

### 실패할 때와 한계

- 힘 기반 제동은 시뮬레이터 전용 방법입니다. 실제 차의 브레이크 모델이 아닙니다.
- 후진이나 주차 브레이크 중에는 쓰지 않습니다.
- `trajectory_checker`의 최소 종가속도 검사는 꺼져 있습니다([설정](../config/maps/town03_v4_trajectory_checker.param.yaml)).

**개발 중 측정.** 양쪽 차로가 막힌 상태에서 3 m/s로 가는 앞차를 14.3 m 간격으로 따라갔고, 앞차가 멈추면 정지, 다시 가면 재출발했습니다.

---

## 12. Route Ownership

**목적.** 화면 조작, 경로 탐색, 승객, 날씨 기능이 서로의 경로를 덮어쓰지 못하게 합니다. 늦게 도착한 예전 응답이 새 운행에 적용되는 것도 막습니다.

**입력.** 경로 요청과 요청자, 현재 정지 상태, Autoware가 게시한 실제 경로.
**출력.** 요청 허용 또는 거부, 소유권 기록.

### 방법

[route_ownership.py](../src/route_ownership.py)의 `RouteOwnership`이 주행·정지 명령과 **같은 잠금(lock)** 안에서 검사합니다.

| 값 | 뜻 |
| --- | --- |
| Lease | 현재 경로의 소유자와 상태(`ACTIVE` / `REVOKED`) |
| Epoch | 정지 명령마다 1씩 커지는 번호. 정지 전 요청을 구분합니다 |
| Revision | 경로 요청과 회수마다 커지는 번호. 늦은 응답을 구분합니다 |
| Generation | 사용자가 목적지를 바꿀 때마다 커지는 번호 |
| UUID | Autoware 경로의 고유 번호. 실제로 게시된 경로가 요청한 것인지 확인합니다 |

응답은 다음을 모두 만족해야 유효합니다.

```math
\text{Lease}=\text{ACTIVE}\;\wedge\;\text{epoch}_{\text{요청}}=\text{epoch}_{\text{현재}}\;\wedge\;\text{revision}_{\text{요청}}=\text{revision}_{\text{Lease}}
```

**순서.**

1. `send()`가 소유자, epoch, generation, 현재 UUID를 확인합니다.
2. 요청을 **보내기 전에** `pending`으로 기록합니다. 전송 중 오류가 나도 "결과를 모르는 요청"으로 남아 중복 전송을 막습니다.
3. `result()`가 응답을 검사하고, 오래된 응답은 실패로 바꿉니다.
4. `observe_route()`가 실제 게시된 경로를 확인합니다. 요청한 적 없는 UUID가 나타나면 소유권을 회수합니다.

**우선순위.** 날씨 대응 중에는 다른 요청을 받지 않습니다. 승객 운행 중에는 일반 요청을 받지 않습니다. 사용자의 정지는 항상 소유권을 회수하지만, 목적지 도착에 따른 정지는 회수하지 않습니다.

### 주요 파라미터

| 항목 | 값 |
| --- | --- |
| 켜는 방법 | 승객 서비스가 켜지면 세션마다 자동 등록 ([pickup_approach.py](../src/passenger/pickup_approach.py) `register_new_session()`) |
| 승객 정차 위치 변경 확인 시간 | 2.0 s |
| 허용하는 정차 위치 변경 | 10 m, 60° 이내 |
| 보관하는 기록 | 최근 256개 |

[route_ownership.example.json](../config/route_ownership.example.json)의 `enabled: false`는 예시 파일의 값이며 기본 실행 상태가 아닙니다.

### 실패할 때와 한계

- 검사에 실패하면 경로를 보내지 않고 이유를 남깁니다(예: `UNRESOLVED_ROUTE_REQUEST`, `OTHER_ROUTE_LEASE_OWNER`).
- 응답을 받지 못한 요청이 있으면 다음 요청을 막습니다. 안전하지만 복구하려면 새 세션이 필요할 수 있습니다.
- 이 코드를 거치지 않는 외부 ROS 프로그램의 요청은 막을 수 없습니다. 바뀐 결과를 감지할 뿐입니다.

---

## 관련 문서

- [수정한 Autoware 모듈](custom-autoware.md)
- [동적 경로 탐색](archive/dynamic-routing.md)
- [Town03 신호 연동](archive/town03-carla-signals.md)
- [Town03 시나리오](archive/town03-scenarios.md)

기존 문서 일부는 이전 버전을 기준으로 합니다. 내용이 다르면 코드와 이 문서를 우선하세요.
