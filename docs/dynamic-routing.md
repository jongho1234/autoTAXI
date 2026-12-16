# Dynamic Dijkstra Routing Visualization

## 목적과 범위

Interactive Driving 위에서 실행하는 **선택형 실험 모듈**이다. 동일한 Lanelet2
지도로 도로 그래프를 만들고, 거리와 실험용 비용으로 Dijkstra 경로를 계산하여
RViz에 표시한다. 기본적으로 정지 상태에서 검증한 후보를 Autoware
Routing API로 전달한다. trajectory/차량 제어 명령을 직접 발행하지 않는다.
`reroute 0`으로 자동 반영을 끄고 `reroute 1`로 다시 켤 수 있다.
화면의 도로 표현에는 보정 지도를 사용하지만 경로 탐색은 실제 Autoware 원본 지도의 연결을 사용한다.
기존 `baseline_demo.sh` 및 `interactive_demo.sh` 주행 절차는 유지된다.
Town03 `interactive_demo.sh start`는 이제 이 모듈의 데이터 노드를 백그라운드로
자동 시작해 기존 Autoware Control 패널용 `display_network.json`과 경로 상태를
준비한다. 이 자동 시작은 별도 RViz를 띄우지 않는다. `dynamic_routing.sh start`는
기존 독립 실험 RViz가 필요한 경우에만 수동으로 사용한다.

## 설치본 Routing 확인

현재 Docker 이미지 `self-driving-car/autoware-carla:1.9.0-bootstrap`의
`autoware_mission_planner_universe` Lanelet2 plugin은
`RouteHandler::planPathLaneletsBetweenCheckpoints`를 호출한다. 설치된
`libautoware_route_handler.so` 동적 심볼은 Lanelet2
`RoutingGraph::build`와 `RoutingGraph::shortestPathIncludingAreas`를 호출한다.
즉, 설치본이 Lanelet2 RoutingGraph의 shortest path를 사용하는 것을 확인했다.
Mission Planner launch는 `/planning/set_lanelet_route` 서비스를 노출하며,
기존 Interactive Driving은 `/api/routing/set_route_points`를 사용한다.
서비스 정의는 각각 `autoware_planning_msgs/srv/SetLaneletRoute`와
`autoware_adapi_v1_msgs/srv/SetRoutePoints`다. Mission Planner의
`allow_reroute_in_autonomous_mode` 파라미터는 `true`지만, 이것만으로 실험
경로의 주행 안전성이 검증되는 것은 아니다.

## 연결 검증과 표시용 단순화

Dijkstra 입력은 Lanelet2의 `following/left/right` 관계다. 설치된 원본은 **406 lanelets / 442 directed connections**이며, 전수 검증한 실험용 복사본은 **409 / 599**이다. 정확히 일치하는 경계의 Point ID 누락 59개, CARLA에서 양방향 이동이 확인된 기존 공유 경계 45개의 marking(90개 관계), 3개의 짧은 누락 구간을 복구한다. 연결을 Python adjacency에 임의로 추가하지 않고 교정된 OSM에서 Lanelet2 RoutingGraph를 다시 읽는다. 정적 CARLA map의 road/section/junction ID 및 Waypoint.next()는 분류와 명시된 누락 검증에만 사용하며 센서 인지나 actor 정보가 아니다. 캐시를 만들거나 업데이트할 때 수동적인 지도 조회가 필요하다.

원본 도로 분류 데이터는 Node 53 / Edge 76, 현재 교정 복사본은 46 / 77이다. 기본 RViz 표시용 projection은 **Node 27 / Edge 48**이다. 이 숫자는 계산 그래프 409 / 599와 다르다. 기존 road Edge ID는 같은 member lanelet을 기준으로 유지한다. 복구된 실제 분기점에서 도로를 나누므로 Edge 수가 늘어난다. 연속 구간의 Degree-2 Node는 실제 lanelet 경로가 존재할 때만 축약한다. 원래 각 lanelet 비용과 전이 제약을 유지하며, 축약된 대표선도 유효한 실제 경로 기하로 만든다. 작은 값 0.569m/0.710m/1.019m 등은 실제 lanelet 길이다. 이를 0으로 버리지 않고 연속 도로 또는 순환 구간의 비용에 포함한다. 실제 분기·끝점은 남긴다.

일반 교차로 1135와 82에는 한 교차로 안에서 여러 CARLA road ID를 지나는 turn lanelet이 있었다. 기존 road ID 투표는 이를 불확실한 일반 도로로 남겨 작은 곡선과 Node 두 개를 표시했다. 별도의 `display_junction` 투표와 Lanelet2의 실제 `previous/following` 연결을 함께 확인하여, `10042/10099`와 `5606/5665`를 각각 Node46과 Node47 내부로 축약한다. 가까운 좌표만으로 합치지 않는다. 각 접근 도로 끝은 같은 대표 Node 좌표에 닿는다. 대표 Node는 허용 회전 규칙이 아니며 모든 출구로 이동할 수 있다는 뜻이 아니다.

숨긴 turn lanelet의 길이·Base/Transition 분류·penalty는 바꾸지 않고 실제 경로 비용에 포함한다. `display_network.json.junctions`와 `graph_audit.json.collapsed_display_junctions`에 원본 Node/Edge/lanelet을 기록한다. 기존 lanelet BLOCK/혼잡과 숨긴 원본 Edge ID의 명령도 유지하며, 내부 turn의 차단/혼잡은 대표 Node를 빨강/주황으로 표시한다. 회전교차로의 다각형·port·방향·lanelet 경로 증거는 이번 정리에서 변경하지 않았다.

### 끊긴 도로

원본 지도에서 가까운 끝점이지만 연결되지 않은 후보 45쌍을 확인했다. 이 중 화면상 끝점 5곳은 CARLA의 실제 directed Waypoint.next()를 조사해 허용된 연결임을 확인했다. `map_repairs.py`의 전수 검증은 이 5곳에 더하여 같은 종류의 모든 정확한 경계 ID 누락을 조사한다. 좌표 근접만으로 연결하거나 나머지 후보를 일괄 병합하지 않는다.

| 위치 | 복구한 directed lanelet 연결 | 원인 |
|---|---|---|
| 북쪽 세로→가로 | 7622→1013, 1041→7663 | 같은 경계 좌표의 Point ID 불일치 |
| 중앙 세로→가로 | 7250→1703, 1675→7293 | 같은 경계 좌표의 Point ID 불일치 |
| 오른쪽 세로→가로 | 1647→10245, 10292→1675 | 같은 경계 좌표의 Point ID 불일치 |
| 남쪽 사선 분기 | 2467→9148 | 같은 경계 좌표의 Point ID 불일치 |
| 오른쪽 작은 회차 연결 | 11231→새 connector→3008 | CARLA road81 약 0.463m 누락 |

설정 `repair_verified_town03_gaps: true`가 기본이다. `dynamic-routing/Town03/lanelet2_map.osm`에만 복사본을 만들고 설치된 지도·Autoware Route를 쓰지 않는다. 정적 CARLA 조회에서 허용 경로를 확인한 뒤 정확히 일치하는 점 ID만 정리한다. CARLA road81의 46cm 구간 및 road35의 66/78cm 구간은 기존 끝점을 움직이지 않고 짧은 lanelet을 삽입한다. 공유 경계 marking은 CARLA의 양방향 차선 이동을 5개 지점에서 확인한 경우에만 dashed로 복구한다. 원래 406개 lanelet의 좌표·길이와 모든 기존 연결을 보존하고, 화이트리스트 밖의 추가 연결이 발생하면 실행을 거부한다. 보고서는 같은 위치의 `lanelet2_map.repairs.json` 및 `status.json.map_repairs`에 남긴다. 설정을 false로 바꾸고 Dynamic Routing만 재시작하면 원본 데이터로 돌아간다.

작은 회차부의 연결된 직렬 구간은 실제 곡선 기하를 유지하는 self-loop로 표시한다. 새 짧은 구간의 비용은 약 0.463m이며 그 구간을 방문한 경로에만 더한다. 회전교차로의 polygon은 이 축약에서 제외한다. 원래 lanelet 길이와 비용식은 유지된다. 새로 허용된 실제 연결 때문에 via2369 최소 비용은 341.597→331.487, 3805→1986은 852.999→764.401로 줄었다. 기존 경로에 대한 비용은 그대로이며 경로 선택의 변화는 복원한 연결에서 발생한다. 경유점 없는 1048→3022의 기존 최적 경로/320.136은 그대로다. 기존에 NO ROUTE였던 5곳의 연결 테스트는 새 유효 경로를 생성한다.

이와 별개로 기존 회전교차로 표시용 축약은 서로 다른 순환 지점을 한 Node로 합쳐 self-loop와 길게 늘어난 짧은 Edge를 만들었다. 새 projection에서 이 표시 문제를 해결했다. 원본 Lanelet2 그래프는 그대로다. `graph_audit.json`에 실제 연결 보존, 단절 후보와 경계 ID, 짧은 Edge 처리, 순환 구간의 실제 lanelet 경로 증거를 기록한다.

### 회전교차로

실제 도로망에서 확인한 4개 진입/진출 구간을 port로 삼아 4개 순환 구간의 다각형을 그린다. 내부 보조 선과 Node를 표시하지 않는다. 순환 방향은 실제 directed circle lanelet 기하에서 구하며 작은 화살표로 표시한다. 각 순환 Edge는 실제 Lanelet2 경로 증거가 있어야 생성된다.

**같은 port에 도착해도 차로에 따라 특정 출구가 불가능할 수 있다.** 예를 들어 서쪽 외부 진입→남쪽 출구는 현재 지도에서 직접 유효한 경로가 없지만, 서쪽→남쪽 내부 순환은 inner lane에서 유효하다. 원래 lanelet binding을 유지하므로 닫힌 다각형을 보고 모든 진입·출구 조합이 가능하다고 해석하면 안 된다. `display_network.json`의 `witness_lanelets`, `approach_witness`, `approach_exit_available`로 이 차이를 기록한다. 실제 계산은 항상 Lanelet2에서 수행한다.

## 비용: 과거 E/R 차이와 341.6 기록

단위는 **m-equivalent(거리 상당 가중 비용)**다. Dijkstra는 진입한 각 lanelet의 전체 길이와 penalty를 더한다. 차선 변경으로 같은 도로의 두 lanelet을 방문하면 두 길이 모두 포함한다. 따라서 이 값은 Ego의 실제 이동 거리와 동일하지 않다. 기존 검증된 계산은 바꾸지 않았다.

```text
Total = Base + Turn/Transition + Congestion + Obstacle
```

- Base: 실제 방문한 일반 도로 lanelet 길이 합계. 차선 변경으로 추가 방문한 길이 포함.
- Turn/Transition: 실제 방문한 지도 junction lanelet 길이 합계. 별도의 임의 회전 penalty를 새로 넣은 것이 아니다.
- Congestion/Obstacle: 기존 실험 parameter에 따른 추가 비용.
- 정적 지도 분류가 불확실한 lanelet은 원래 비용을 유지한다. 분류가 확인되지 않은 길이는 Base에 남으며 누락되지 않는다.

기존 `E6:35.2`는 해당 방향 도로에서 하나의 차로를 통과하는 최소 비용이었다. `R102.0`은 실제 경로가 방문한 `7791→2390→2397`의 합계다. E6의 실제 경로 비용은 **70.391(Base, 두 차로 방문) + 31.657(Transition) = 102.048**이다. E45는 **78.853 + 25.085 = 103.938**이다. 이는 계산 오류가 아니라 진입/차로 변경 문맥의 차이다.

아래는 전수 복구 전, Start1048 / Goal3022 / 경유점2369를 사용한 과거 경로의 비용 기록이다. 이 경로 자체의 비용은 유지되지만, 복구 후 새 연결을 사용하는 via2369 최소 경로는 331.487이다. 현재 RViz의 경유점 없는 최적 경로는 320.136이며 아래 과거 경로와 구분한다.

```text
1048→7791→2390→2397→10968→2369→12194→2355→11677→11740→3022
```

새 표시용 Edge에 배분한 정확한 기여 비용:

| 표시 Edge | Base | Transition | Total |
|---|---:|---:|---:|
| 1 (Start 이후 일부 구간) | 50.860122 | 0 | 50.860122 |
| 6 | 70.390942 | 31.656721 | 102.047663 |
| 45 | 78.852637 | 25.085389 | 103.938026 |
| 28 (북쪽→서쪽 순환) | 2.294760 | 60.788149 | 63.082909 |
| 11 (Goal까지 일부 구간) | 21.668732 | 0 | 21.668732 |
| 합계 | 224.067193 | 117.530259 | **341.597452** |

과거 해당 경로의 화면 총비용은 소수 첫째 자리 **341.6**으로 반올림한다. 도로별 평균 라벨은 이 경로 기여 비용 표와 별개다. 첫/마지막 도로는 실제 Start/Goal까지 초록선을 잘라 표시한다. 전체 도로가 합쳐져도 사용하지 않은 부분을 초록색으로 칠하지 않는다.

## 기본 화면과 Cost Mode

기본: 연한 회색 Node / 진한 회색 Edge / 밝은 초록 Optimal / 노란 점선 Alternative / 주황 혼잡 / 빨간 차단 / 파란 Here(현재 위치) / 보라 GOAL. Cost Label은 **기본 OFF**다.

노란 점선은 **도로 순서가 다른 경로 중 두 번째 최소 비용 경로**에서 분기되는 도로 구간이다. 같은 도로의 옆 차로/turn lanelet 변형은 하나의 경로로 취급한다. 공통 도로는 초록색으로 유지하며 노란 선만으로 완전한 경로를 표현하는 것은 아니다. 전체 연속 lanelet 경로는 `status.json.alternative_route`, 도로 순서는 `route_road_signature` / `alternative_road_signature`에서 확인한다. 차로 변형을 옆으로 띄우는 도식은 제거했다. 혼잡은 주황색 실선, 차단은 빨강으로 유지한다.

RViz Displays의 `All road costs (toggle)`을 켜면 Cost Mode다.

- 화면 라벨과 마우스 정보는 **Road ID / Avg Cost**를 표시한다. 표시된 숫자 ID를 `block-road` / `traffic-road`에 그대로 사용한다. CARLA의 원본 road ID와는 다른 대표 도로 구간 번호다.
- 도로별 Cost는 방향별 통과 비용의 산술평균이다. 실제 최적/대체 경로 총비용은 방향별 실제 비용으로 계산한다. 평균 도로 라벨의 합계는 실제 경로 총비용과 다를 수 있다.
- 상세 Base/Transition/Congestion/Obstacle은 JSON/`roads`에 유지한다.
- 마우스 정보는 별도의 Dynamic RViz에서 `Hover Road ID / Total Cost` Display가 제공한다. 클릭이나 도구 선택 없이 동작하며 카메라 좌표로 검사하므로 확대/축소·이동에 대응한다. 최초 시작 시 작은 RViz/helper 패키지만 별도로 빌드한다.

겹치는 라벨/Node/Here/GOAL 글자 주변은 피하고 일부 라벨을 생략한다. 모든 표시 Edge의 방향별 Base/Transition/Congestion/Obstacle/Total은 `display_costs.json`과 `roads`에서 조회 가능하다. 경로별 정확한 합계는 `status.json.display_cost_contributions` / `display_alternative_contributions`다. 원래 개별 lanelet 비용은 `edge_costs.json`에 남는다. `visualization.label_size_m`은 글자 크기다. 확대/축소 및 기존 checkbox만 사용하며 새 클릭 UI는 없다.

차로 상세는 `Lanelet details (toggle)` / `Lanelet route (toggle)`에 남긴다. 갱신마다 DELETEALL로 잔상을 제거한다.

## 대체 경로 검증

기본 RViz 대체 경로는 **Second Distinct Road Path**다. 연속 lanelet의 같은 대표 도로 ID를 하나로 압축한 도로 순서가 같으면 동일 경로로 묶는다. 순환 내부 turn/차로 변형도 별도 후보로 세지 않는다. 각 도로 경로의 비용은 실제 Lanelet2 연결을 만족하는 lanelet 후보 중 최소 값이다. 비용식과 기존 최적 Dijkstra는 유지한다. 차로 변경 차이는 표시 순위에서 제외하지만, 내부의 합법적인 차로 연결 정보는 실제 경로 가능 여부를 검증하기 위해 유지한다.

`second_road_path`는 기존 Lanelet2 edges와 cost를 그대로 읽어 비용 순으로 후보를 검사한다. 공통 진입/진출 도로는 허용한다. 동일 내부 lanelet 반복 및 같은 외부 도로로 되돌아오는 왕복 후보는 제외한다. 막힌 도로·완료된 도로·기존 prefix를 다시 사용해야만 목적지에 도달하는 분기는 먼저 제거한다. 그래서 비용이 낮은 차로 변형이나 왕복 경로를 다수 만든 후 걸러내지 않는다. 탐색 함수 자체는 지도 연결을 만들지 않으며 검증된 복사본 RoutingGraph만 읽는다. 탐색 예산은 `alternative_max_candidates × lanelet 수`이며, 한도에 도달하면 `ALTERNATIVE SEARCH LIMIT`로 표시하고 없음으로 단정하지 않는다. 기본은 경유점 없음(`respect_interactive_waypoints: false`).

### 대체 경로의 우회 품질 정책

`config/dynamic_routing.yaml`의 `alternative_quality_filter`는 최적 경로를 변경하지 않고,
공통 엔진의 최종 대체 후보에만 적용한다. 기본은 전체 Lanelet 길이 합과 기존 Cost가
각각 최적 경로의 **2배를 모두 초과할 때** 제외하는 정책이다. 거리만 길거나 Cost만
높다는 이유로 제거하지 않으며, 도로 개수나 특정 도로 ID는 사용하지 않는다.
거리 합은 그래프의 명목 거리(m)이며 실측 CARLA 이동 거리가 아니다.

활성 corrected_v2 그래프의 Lanelet2432→5444(CARLA 원본 Road30 / 표시 Edge40→57)는
최적287.627875m/Cost와 우회886.476725m/Cost(3.082배)다. 공유 Lanelet 길이는250.117197m이고
도로 재방문은 없어 기존 왕복 필터를 통과했다. 반면3805→1986은852.998711 대비858.762441
(1.006757배)이므로 유지한다. 이 사례를 근거로 추가 거리와 추가 Cost가 각각 원래 경로
전체보다 커지는 우회만 거르는 초기 정책을 선택했으며, 두 비율은 설정으로 조정할 수 있다.

첫 후보가 제외돼도 다음 후보를 비용 순으로 검사한다. 두 상한을 이미 초과한 prefix는
거리/Cost 증가가 음수가 아닐 때만 가지치기한다. 제외 이유·비율·공유 거리 및 선택된
후보의 비율은 `status.json.alternative_diagnostics`에 남긴다. 탐색이 끝나면 경로는[],
Cost는null, 상태는`NO ALTERNATIVE ROUTE`가 되어 두 시각화에서 노란 선과 이전 비용이
제거된다. 예산 한도에 걸리면 기존`ALTERNATIVE SEARCH LIMIT`를 유지한다.

독립 RViz, 통합 패널 및 `network_validation.py`는 같은 설정을 적용한다. 수학적 순위
검사용 직접 함수 호출은 정책을 생략하면 기존 원시 결과를 얻는다. 재현 자료는
`results/dynamic_routing_alternative_quality/validation.json`, 실제 그래프 회귀 fixture는
`tests/fixtures/town03_alternative_quality_graph.json`에 있다.

현재 1048→3022의 최적 도로 순서는 **2→6→45→11**, 비용 **320.136 m-equivalent**다. 지도 내보내기 누락 `10940→2369` 등을 복원한 뒤 차선 도로 경로 **2→5→8→45→11 / 457.083**을 찾았다. 두 후보 모두 실제 Autoware RouteHandler에서 연결과 corridor 생성을 통과했고 실제 CARLA Ego의 목적지 도착을 확인했다. 차로만 다른 후보는 같은 도로 경로다. 이전 Road47 왕복 후보는 제외된다.

BLOCK/혼잡이 바뀌면 해당 상태에서 최적 도로 경로와 다른 도로의 차선을 다시 계산한다. 차단 후 우회 경로는 평상시 2위와 다른 상황이다. 수학적인 차로별 K=2 함수 `second_shortest_path`와 과거 Yen 우회 함수는 기존 검증용으로 남지만 기본 RViz는 사용하지 않는다. 자동 반영은 기본적으로 켜져 있으며 아래 조건을 만족할 때 실제 Route를 변경한다.

제시된 `2→6→47→49→59→22→41→28→11`에서 **41→28의 내부 순환 연결 자체는 존재한다.** 동쪽 진입 lanelet 1696/1703에서 북쪽 원호를 거쳐 서쪽 순환 lanelet 2590/2597까지 도달한다. 현재 Lanelet2 지도에서 연결되지 않는 부분은 그 순환 차로에서 **11번 서쪽 출구로 진출하는 연결**이다. 28의 표시용 대표 경로는 북쪽 외부 진입→서쪽 출구이므로, 이를 동쪽에서 오는 순환 경로와 그대로 이어 붙일 수 없다. 앞서 북쪽 출구→반대 방향 북쪽 진입만 검사하여 41→28 전체가 끊겼다고 설명한 것은 부정확했다. CARLA의 수동적 Waypoint 확인에서도 순환 도로 1624와 서쪽 출구 도로 1608은 별도 연결이다. 북쪽 외부 도로를 추가로 거치는 경로는 존재한다. 이 결과는 현재 지도 연결 검사이며, 실제 차량으로 이 진출의 물리적 불가능을 증명한 것은 아니다(`NOT_PROVEN`). 근거: `dynamic-routing/network-validation/road41-28-recheck.json`. 현재 작업 자료는 `dynamic-routing/network-validation/`이다.

## 실행과 수동 테스트

```bash
INTERACTIVE_MAP=Town03 ./scripts/run/interactive_demo.sh start
./scripts/run/dynamic_routing.sh start
./scripts/run/dynamic_routing.sh status
./scripts/run/dynamic_routing.sh roads
```

기존 Interactive Start/Goal과 localization을 읽는다. 선택 Goal이 현재 iteration에서 유효하지 않으면 `WAITING FOR START AND GOAL`로 표시한다. 다른 창에서 선택한 이전 Goal을 임의로 재사용하지 않는다.

```bash
./scripts/run/dynamic_routing.sh preview 3805 1986
./scripts/run/dynamic_routing.sh block-road 54
./scripts/run/dynamic_routing.sh unblock-road 54
./scripts/run/dynamic_routing.sh traffic-road 54 4
./scripts/run/dynamic_routing.sh reset
```

`preview`는 Dynamic Routing 표시용 Start/Goal만 바꾼다. Autoware Route/Ego/Interactive 상태를 변경하지 않는다. `reset`은 기존 Interactive 입력으로 돌아간다. 표시용 합쳐진 도로를 block/traffic하면 해당 표시 구간의 member lanelet에 적용한다. 내부 순환은 해당 순환 구간에 해당하는 lanelet들을 적용한다. 원래 lanelet 단위 `block LANELET`, `traffic LANELET COUNT`, `obstacle LANELET partial|full|clear`도 유지한다. 빨간 선은 일부 차로 차단도 나타낼 수 있으므로 전체 방향 통행 불가는 방향별 Total=INF로 확인한다.

2대/4대, 25m/60m penalty, 부분 장애물100m는 **실험값**이며 안전 기준이 아니다. road traffic은 해당 구간의 각 진입 lanelet에 penalty를 적용한다. 다른 phase로 합쳐진 도로는 방문 lanelet 수에 따라 총 penalty가 달라질 수 있다. Start lane/Goal/경유점/비용 등급 변경 때만 재계산한다.

선택적 actor 입력 `DYNAMIC_ROUTING_GROUND_TRUTH=1`은 **EXPERIMENTAL GROUND-TRUTH MODE**이며 센서 인지가 아니다. passive observer만 사용하고 world.tick/차량 제어는 하지 않는다.

## 검증 파일과 보호 범위

`tests/test_dynamic_routing.py`에서 실제 Town03 지도 연결·원본 불변·Degree-2 축약·순환 lanelet 경로 증거·방향·비용 분리와 합계·첫/마지막 구간 표시·실제 대체 경로·기존 도로를 유지하는 우회 후보·BLOCK/혼잡·Marker 삭제와 색상 우선순위를 확인한다.

현재 세션 `dynamic-routing/live-routing-audit/`에 정상/차단/혼잡 및 해제 결과·실제 RViz 화면·회전교차로 동쪽 연결 검사·Autoware 적용 전후를 저장한다. 과거 지도에서의 Road51 테스트(3805→1986)는 해당 폴더의 당시 증거다. 현재 지도에서는 Road54를 사용하면 정상 764.401 → BLOCK/traffic4 852.999로 경로가 바뀐다. Road51도 차단 명령을 지원하지만 혼잡 penalty 60만으로는 현재 경로가 바뀌지 않는다. 변화가 없다는 이유만으로 알고리즘 오류로 판단하지 않는다. 이 preview 테스트는 실제 Ego 위치/Autoware Route를 바꾸지 않는다. 기존 연결·비용·표시 축약 검사도 유지한다. Interactive Driving/Perception/ODD, 버전, 원본 지도는 이번 작업에서 수정하지 않는다.

## Autoware 적용

```bash
./scripts/run/dynamic_routing.sh reroute 1
./scripts/run/dynamic_routing.sh status
./scripts/run/dynamic_routing.sh reroute 0
# 처음 실행부터 활성화:
ENABLE_DYNAMIC_REROUTE=1 ./scripts/run/dynamic_routing.sh start
```

`/api/routing/change_route` (`autoware_adapi_v1_msgs/srv/SetRoute`)를 현재 설치된 ROS interface에서 확인했다. 변환은 설치된 `autoware::route_handler::RouteHandler::setRouteLanelets/createMapSegments`를 재사용한다. 실제 `/map/vector_map`의 RoutingGraph에서 모든 이동을 다시 검사하고, 차단 차로를 corridor에서 제외하며 looped segments를 거부한다. 상류 1.9.0 구현도 참고했다: [Routing ADAPI](https://github.com/autowarefoundation/autoware_core/blob/1.9.0/api/autoware_default_adapi/src/routing.cpp), [RouteHandler](https://github.com/autowarefoundation/autoware_core/blob/1.9.0/planning/autoware_route_handler/src/route_handler.cpp).

초기 연동 조건: 실제 입력(preview 금지), 기존 Route SET, 동일 Goal, 최신 localization, STOP 모드, 안정적인 정지. 주행 중에는 대기하며 자동으로 차량을 정지시키거나 engage하지 않는다. 연결이 시각화용 보정 지도에만 있으면 `INCOMPATIBLE CANDIDATE`로 기록한다. API가 성공한 뒤 실제 preferred segments와 새 trajectory의 유한한 점/속도 및 전방 corridor 포함 여부를 확인해야 `APPLIED`다. API 거절 및 적용 후 검증 실패는 구분한다. 적용 후 검증 실패 시 이미 바뀐 Route를 원래 Route가 보존됐다고 주장하지 않는다. 상태는 `reroute_status.json`, 요청/응답은 `reroute_request.json`/`reroute_response.json`에 기록한다. 직접 제어와 외부 tick은 없다.

이전 `live-routing-audit` 테스트에서 API success/code0, 새 Route 확인, trajectory153개 점 검사를 통과했다. 당시 Native preferred lanelets는 원래 경로와 같은 도로 corridor였다. Road51의 실제 우회 주행 및 주행 중 reroute는 해당 테스트에서 검증하지 않았다. 이후의 명시적 실제 주행 시험은 아래 `network-validation` 자료로 구분한다. `reset`은 비용/preview를 초기화하며 명시한 reroute 활성화 설정은 유지한다.


## 전수 연결 검사와 실제 주행 검증

```bash
./scripts/run/dynamic_routing.sh verify-network
# 실제 Autoware에도 교정된 복사본을 사용하려는 경우에만 실행:
# Ego STOP/정지 필요. 기존 Route가 지워지므로 Goal을 다시 선택한다.
./scripts/run/dynamic_routing.sh use-verified-map
# 원본 파일을 덮어쓰지 않고 실행 중 지도만 원래대로 복구:
./scripts/run/dynamic_routing.sh restore-map
```

`verify-network`는 CARLA 정적 지도와 모든 directed connection을 비교하고,
현재 `/map/vector_map`을 받은 설치본 RouteHandler의 실제 연결을 덤프해 대조한다.
`native_map.py`는 STOP에서 기존 map loader component만 교체한다. Autoware core,
pointcloud map, bridge, 원본 지도 파일은 수정하지 않는다. 일반 `start`는 이 작업을
자동 실행하지 않는다. Native map이 교정 복사본과 다르면 missing/extra 관계를
보고하며 PASS로 처리하지 않는다. 실제 route 적용에서도 native helper가 모든
관계를 확인해야 한다.

`use-verified-map`는 현재 Town03의 60km/h 설정도 지도 복사본에 명시한다. 기존
제한속도와 신호등 규제 요소는 유지하고, 제한속도가 없는 도로만 기본 60km/h로
설정한다. Lanelet2의 기본 도시 속도 50km/h가 planning의 60km/h 상한보다 먼저
경로 속도를 제한하던 문제를 해소한다. 지도 기하와 연결은 다시 대조하며
`latest-map-load/map-load.json.speed_limit`에 근거를 기록한다.

`network-validation/final/connectivity-report.json`에 409 lanelets / 599 관계,
CARLA 정적 검사 596 PASS_STATIC / 3 NOT_PROVEN, 설치본 연결과 차이 0을 기록했다.
불확실한 기존 관계는 `11187↔11194`, `11640→11740`이다. 이전 실제 주행에서 문제가
있었던 `2346→11640`은 기존대로 경로 탐색에서 제외한다. CARLA 정적 검사 결과를
실제 주행 성공으로 바꾸어 표현하지 않는다.

`all-road-native-corridors.json`은 표시 도로 48개, 방향별 corridor 88개가 설치본
RouteHandler에서 유효함을 확인한다. 이것도 trajectory 생성 및 물리적 주행 성공과
구분한다. `11187↔11194`는 중간 샘플에는 CARLA 차로 변경 허용이 있지만 끝부분의
매칭 도로/허용 조건이 달라 전체 구간 검증을 통과하지 못했다. 이를 도로 전체가
불가능하다는 판정으로 사용하지 않는다. 자세한 샘플은 `uncertain-native-relations.json`이다.

`live_drive_validation.py`는 명시적으로 실행하는 시험 도구다. 설치본 routing API와
operation-mode API만 호출하며, native 경로/trajectory 준비 이후 CARLA의 실제 위치,
속도, ARRIVED, 목적지 거리, 충돌 이벤트를 기록한다. 마지막에 STOP을 요청한다.
직접 차량 명령이나 외부 tick은 없다. 기본 Dynamic Routing node는 이 도구를 실행하지
않고 실제 주행을 자동 시작하지 않는다.

현재 START/GOAL의 최적 경로는 실제 265.2m, 차선 도로 경로는 실제 415.7m를 이동하여
도착했고 충돌 0이다. 계산 비용 320.136/457.083과 실제 이동 거리는 서로 다른 값이다.
`drive-optimal/actual-drive.json`, `drive-alternative/actual-drive.json`이 증거다.
전수 도로 방문/완주 범위는 `road-drives/coverage.json` 및 `local-road-drives/coverage.json`
에서 확인한다. 도로 방문은 해당 방향의 관측이며 모든 회전/차로 이동 성공을 뜻하지 않는다.

추가 연속 주행에서는 Road47 동쪽 오르막에서 진행이 정지하는 현상을 여러 경로에서
재현했다. 목표 속도 약 0.25m/s인데 실제 속도 0~0.1m/s, CARLA throttle 약 0.26이었다.
`road47-control.json`을 기록했으며 완주 PASS로 처리하지 않는다. 도로 연결은 존재한다.
Planning/Control이나 차량 입력을 강제로 바꾸지 않고 검증된 다른 도로 후보를 사용한다.
정확한 제어 원인과 모든 방향의 완주는 별도 검증이 필요하다.

단독 lanelet에서 시작한 짧은 시험이 실패하면 앞뒤의 실제 연결 lanelet을 포함해
`extended-road-drives`에서 재시험한다. Road61의 첫 시험은 member lanelet 목록의
첫/마지막 항목을 방향 순서로 잘못 사용해 긴 외부 순환 경로를 만들었으므로, 그
timeout은 Road61이 통행 불가능하다는 증거가 아니다. 재시험은 실제 순서
`2812→11231→13344→3008→2728→11260→2805`를 사용한다. Road53/55의 짧은 구간도
앞뒤 도로와 함께 검사한다. 위치 초기화 실패, drive-ready 실패, 실제 주행 중 정지는
각각 다른 원인으로 기록하고 모든 방향/회전을 완주한 것으로 표현하지 않는다.

현재 RViz 정상/차단/혼잡 화면은 `network-validation/rviz-normal.png`,
`rviz-blocked.png`, `rviz-traffic.png`이다. `rviz-tests.json`에는 실제 Dynamic node의
비용 합계와 재계산 결과를 기록한다. 이 세 화면은 preview 검증이며 실제 Autoware
Route를 바꾸지 않는다. 실제 주행 시험은 사용자 요청에 따라 별도로 API를 호출했다.

### 이번 실제 검사 결과

최종 자료는 `network-validation/validation-summary.json`이다. 표시 도로 48개를
검사했고, 결과 범위를 아래와 같이 구분한다. 모든 방향/회전 조합의 실제 완주를
검증한 것은 아니다.

| 범위 | 결과 |
|---|---|
| 설치본 방향별 corridor 88개 | 모두 유효. 물리적 완주와 별개 |
| 개별/연장 주행 시험 25개 도로 | 시험한 방향/구간 도착 PASS |
| 연속 경로의 나머지 18개 도로 | 주행/통과 관측. 모든 방향/전체 길이 PASS로 표시하지 않음 |
| Road 3/47/48/59/73 | 시험 방향에서 실제 정지/밀림 재현, 완주 FAIL |

경사 실패 방향의 lanelet은 각각 `5147/1810/2638/2700/5175`다. 반대 방향까지
통행 불가능하다고 판정하거나 도로 전체를 임의로 삭제하지 않는다. Road48에서는
신선한 trajectory 목표 속도 약 1.56m/s인데 실제 차량은 멈췄고 brake 약 0.16이었다.
Road59/73에서는 throttle 약 0.30~0.34인데 정지/밀림이 관측됐다. 연결 수정만으로는
해결되지 않았다. 정확한 Planning/Control 원인은 아직 확정하지 않았으며 기존 설정은
변경하지 않았다. 현재 목적지의 검증된 최적/차선 도로 경로는 이 실패 방향을 지나지 않는다.

위 경사 실패는 당시 기본 제어 설정의 기록이다. 2026-10-11에는 Road48의 실제
밀림을 재현하고 Town03 전용 경사 보정·저속 PID·Prius 페달 변환을 수정했다.
같은 차량이 Road48 오르막을 통과하고 약 8m 상승했으며, 실제 경로 입력의
60km/h 상한을 확인했다. `docs/town03-baseline.md`와 현재 세션의
`town03-hill-speed-fix.json`에 설정 및 검증 범위를 기록한다. 다른 실패 도로의
모든 방향까지 해결됐다는 의미는 아니다.

Road7은 앞뒤 도로를 포함한 재시험에서 158.9m 도착, Road53/55는 함께 273.7m 도착,
Road61은 올바른 연결 순서로 141.6m 도착을 확인했다. Road19는 정상 시작점에서
접근하는 경로로 744.8m 도착했다 (`drive-road19-flat-approach/actual-drive.json`).
기존 초기화/주행 준비 실패를 도로 자체의 통행 불가로 판정하지 않는다.

마지막에 원래 Start/Goal을 기존 Interactive topic으로 복원하고, 검증된 최적 도로
corridor를 Autoware에 적용해 Route/trajectory153개 점을 확인했다. 설치본
`createMapSegments`는 corridor 안의 preferred lanelet을 정규화하므로, 원시 Dijkstra
lanelet 배열과 preferred 배열은 다를 수 있다. 같은 도로 경로이며 실제 주행 시험도
이 native corridor 변환을 사용한다. Cost는 원시 Dijkstra 경로의 계산값이고 실제
이동 거리나 preferred ID만 나열한 합계로 대체하지 않는다. 차량은 STOP, 자동
reroute는 다시 OFF다. 최종 화면은 `network-validation/final-rviz.png`다.

## 양방향 도로 표시 (2026-11-02)

동일 CARLA road/section, 동일 양 끝 노드, 반대 방향의 유효한 차로 묶음은
화면에서 작은 Road ID 하나로 합친다. corrected_v2의 Road 5/6은 Road 5로 표시한다.
내부 Lanelet 그래프와 방향별 비용, 실제 최적/대체 경로 총비용은 유지한다.
도로 라벨과 hover의 `Avg Cost`는 방향별 통과 비용의 산술평균이다. 선택된
경로의 기여 비용으로 덮어쓰지 않는다. 한 방향이 차단되면 평균을 유한값으로
표시하지 않고 INF와 방향 사용 불가를 표시한다. 단방향은 그 방향 비용을 표시한다.
원래 방향별 값은 `display_costs.json`, 경로별 기여는 status에 보존한다.


## 위치 기반 도로 탐색 후보 (2026-11-09)

현재 기본 Cost는 `C = D + alpha*N + beta*M`이다. 설정은
`config/dynamic_routing.yaml`의 `cost_weights`이며 임시 초기값은
alpha=10 m/대, beta=20 m/회다. 최적화·주행 검증된 가중치는 아니다.
시간·회전 Cost와 정규화는 추가하지 않았다. 기존 설정만 사용하는
CostModel 호출은 호환을 유지하고, 위치 기반 탐색은 RouteQuery를 사용한다.

- D: 현재 위치부터 Goal까지 방향별 도로 중심선 station의 진행 길이.
  첫/마지막 도로를 투영 위치에서 자르고, 같은 도로 내 차선 변경 때 전체
  도로 길이를 중복 가산하지 않는다. 실제 BPP 횡이동 궤적 길이는 아니다.
- N: Ego를 제외한 CARLA actor를 방향·높이가 맞는 Native road Lanelet 하나에
  배정하고, 같은 방향 도로의 모든 차로 수를 합산한다. 도로 방문당 한 번
  부과하며, 첫/마지막 도로에서도 도로 전체 교통량을 혼잡 지표로 사용한다.
  차량 수는 센서 인식 성공을 뜻하지 않는다. 데이터 만료 시 Cost 확인과
  자동 경로 적용을 중단한다. `--manual-costs`는 명시적 수동 시험용이다.
- M: Native 합법 연결을 따르는 경로 witness의 최소 차선 변경 횟수다.
  실제 BPP가 수행할 횟수를 보증하지 않는다. live BPP의 최소 속도,
  준비 시간·횡가속도·jerk·완료 여유를 읽어 연속 허용 구간에서 가능한
  거리 하한을 검사한다. 파라미터 미수신·공간 부족이면 변경 후보를 제외한다.
  동적 장애물·충돌·RTC·Validator 판단은 BPP에 남긴다.

탐색은 활성 Autoware OSM의 Native canPass/following/left/right만 사용한다.
보정 복사본은 기존 도로망 표시용이며 추가 연결을 탐색에 사용하지 않는다.
수동으로 지정한 부분/전체 장애물 차단은 통행 제외 제약으로 유지한다.
CARLA 일반 차량을 정적 통행 금지 장애물로 일괄 변환하지 않는다.

독립 Marker와 Qt는 공통 `route_geometry.route_lines`의 좌표를 사용한다.
Road ID 전체 강조 대신 양 끝을 투영해 자른 polyline을 저장하고 그린다.
같은 도로의 반대 진행 Goal에 역주행 직선을 만들지 않는다. 다른 serial
Lanelet으로 합법 우회가 있으면 탐색할 수 있지만 동일 Lanelet 재진입 루프는
현 Route API와 종점 corridor 제한 때문에 지원하지 않는다.
원래 HOME 마커와 현재 차량/남은 경로 시작점을 분리한다. 회전교차로는
기존 road 추상화의 곡선을 보존하므로 Native 중심선 거리와 약간 다를 수 있다.

교통량·2m 위치 변화·Goal generation·Route UUID·BPP profile 변경 시
재평가한다. 같은 도로에서 차로만 바뀌면 도로 signature를 유지한다.
활성 Route 안의 허용 Lanelet들로 계산한 남은 Cost와 동일 기준으로 비교해
15% 이상 개선, 10초 간격 등의 조건을 만족해야 적용을 검토한다.
탐색 시간/상태 수 제한에 도달하면 SEARCH LIMIT으로 표시하고 불가능으로
단정하지 않는다. 기존 대체 도로 경로 quality filter도 공통 엔진에 유지한다.

실제 적용은 설치된 RouteHandler helper가 유효 RouteSegment와 대안 Lanelet을
만들며 Goal을 변경하지 않는다. helper가 없으면 최초 적용 검토 때만
`rviz_hover/route_segments.cpp`를 /tmp에 빌드·실행한다. 별도 RViz는 실행하지 않는다.
실제 수신 지도 Native 연결을 audit한 뒤 요청하고, 종점 corridor에 들어갔다
나와 재진입하는 설치 버전 RouteHandler 비정상 입력은 전송 전에 거부한다.
helper는 읽기 전용이며 소유 프로세스만 SIGINT로 정리한다.

주행 중 적용은 `reroute.allow_moving_reroute: false`가 기본이다.
opt-in 시에도 설치 Mission Planner의 allow_reroute_in_autonomous_mode,
fresh BPP is_reroute_available, 양쪽 RTC 비진행 상태, 실제 Coordinator DRIVE
소유권·epoch·정지 요청 없음 조건을 요구한다. STOP 경로는 기존 안정 정지
검사를 유지한다. 이 후보 구현의 주행 중 적용은 실제 주행 미검증이다.
API 성공만으로 APPLIED로 표시하지 않는다. 새 UUID·같은 Goal·유효 corridor와
Route 이후 stamp의 trajectory까지 확인한다. Goal/epoch 변경·거부·미완료 응답은
실제 활성 Route로 주장하지 않고, 미완료 요청을 중복 전송하지 않는다.

현재 세션 manifest는 변경하지 않았다. 새 Python/Qt 코드를 실제 메인 RViz에
반영하려면 기존 정상 종료 후 새 세션의 플러그인 빌드/로드 확인이 필요하다.
비주행 검증과 실제 GUI·주행 검증 범위는
`results/dijkstra_spatial_cost_20261109/`의 보고서를 따른다.
