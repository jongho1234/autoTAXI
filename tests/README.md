# 테스트

| 종류 | 명령 | 필요한 것 |
|---|---|---|
| 단위 테스트(Python) | `./scripts/test/run_unit_tests.sh` | Docker, Autoware 이미지. CARLA와 GPU 불필요 |
| C++ 테스트 | `./scripts/test/run_cpp_tests.sh` | 위와 같음. 임시 컨테이너에서 빌드(약 4분) |
| 통합 테스트 | `./scripts/test/run_integration_tests.sh [이름...]` | 실행 중인 세션(`START_READY`) |

단위 테스트는 처음 한 번 `shapely`를 `.cache/`에 내려받습니다. 이후에는 네트워크 없이 실행합니다. 호스트에 `jq`가 없으면 일부 테스트를 건너뜁니다.

`xfail`로 표시한 테스트 2개는 알려진 결함을 기록한 것입니다([validation.md](../docs/validation.md#테스트로-찾은-결함)).

## 통합 테스트

`integration/cases.json`의 이름을 지정해 일부만 실행할 수 있습니다. 이름을 생략하면 전부 실행합니다. 차량 소환은 새로 만들지 않고 RViz 패널이 쓰는 시나리오 요청을 그대로 보냅니다.

**주의:** 통합 테스트는 내 차의 위치를 옮기고 주행시킵니다.

### 검증 항목

| 항목 | 단위 | 통합 |
|---|---|---|
| CARLA, Autoware, RViz 시작과 필수 노드·토픽 | | `startup` |
| 지도 무결성 | `test_release_files.py` | `startup` |
| LiDAR, CenterPoint | | `startup`, `scenario_3_obstacles` |
| Dijkstra 경로 계산 | `test_dynamic_route*.py` 등 | 도로 차단 우회는 자동 시험 없음 |
| 다중 목적지 | `test_destination_order.py` | `multi_destination_taxi` |
| 정지 차량 회피, 원차선 복귀 | C++ 테스트(차선 변경 모듈) | `scenario_3`, `scenario_4`, `scenario_5` |
| 앞차 추종 | 제동 거리 계산 | `follow_slow_car` |
| 보행자 앞 정지 | | `pedestrian_on_route` |
| 승객 탑승·하차 | 호출 상태 전이, RViz 패널(C++) | `multi_destination_taxi`, `scenario_2` |
| 갓길 정차 | 갓길 구간·후보 계산 | `scenario_2`, `multi_destination_taxi` |
| 강우 대응, 재출발 | 날씨 판정, 재출발 조건 | `scenario_2_passenger_rain` |
| 회전교차로 | | `scenario_1_roundabout` |
| Route Ownership | 요청 잠금, 소유권 전이 | 모든 주행 시험 |

### 판정 기준

| 기준 | PASS 조건 |
|---|---|
| `spawned` | 시나리오의 차량이 모두 CARLA에 존재 |
| `max_collisions` | CARLA 충돌 센서 기록이 기준 이하(모든 시험에서 0회) |
| `avoided` | 내 차로 쪽 정지 차량을 기준 대수 이상 옆으로 지나감 |
| `lane_return` | 처음 차로를 벗어났다가 같은 차로로 복귀 |
| `detected_by_centerpoint` | 정지 차량 위치에서 CenterPoint 객체를 확인 |
| `follow` | 앞차와 속도 차이와 간격이 기준 안에 있던 시간 |
| `stopped_before_actor`, `resumed` | 보행자에 닿지 않고 정지, 사라진 뒤 다시 주행 |
| `rain_stop`, `rain_resume` | 비 때문에 정지, 그친 뒤 같은 목적지로 재출발. 갓길이 아닌 차로 정차도 포함하며 종류는 `scenario_evidence`에 남음 |
| `arrived` | 목적지 도착 또는 택시 호출 `COMPLETED` |
| `route_ownership` | 실제 Autoware 경로와 소유권 기록의 경로 ID가 일치 |

결과는 세 가지입니다.

- **PASS**: 모든 기준을 만족
- **FAIL**: 하나라도 어긋남
- **NOT_TESTED**: 상황을 만들지 못했거나 판정에 필요한 기록이 없음. PASS로 세지 않음

결과 JSON은 `results/integration/<시각>.json`에 저장되며 Git에 올리지 않습니다. 검토한 요약만 [validation/](../validation/)에 둡니다.
