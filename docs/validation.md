# 검증 결과

표기: **PASS** 기준 충족, **FAIL** 기준 미달, **NOT_TESTED** 시험하지 않았거나 판정할 기록이 없음. 판정 기준은 [tests/README.md](../tests/README.md)에 있습니다.

## 현재 버전

- 주행 코드: commit `4da28c8`, 2026-12-17, Town03 corrected_v4, RTX 5060 Laptop 8 GB
- 이후 호출 취소 표시등(`13e141f`)과 갓길 정차(`c0cbfff`) 수정이 추가됐습니다. 통합 테스트는 이 수정 전의 결과이며 다시 실행하지 않았습니다.
- 단위 테스트 604 통과, 2 예상된 실패(`c0cbfff` 기준). C++ 테스트 통과(차선 변경 14개, RViz 패널 검사 128개)
- 통합 테스트의 모든 시도는 [integration-4da28c8.json](../validation/integration-4da28c8.json)에 있습니다.

| 항목 | 시도별 결과 | 측정값 |
|---|---|---|
| `startup` | FAIL → PASS → PASS | LiDAR, CenterPoint, 객체 10 Hz, 위치 20 Hz |
| `scenario_1_roundabout` | PASS, PASS | 52~53초, 진입 전 2.5초 정지 |
| `scenario_2_passenger_rain` | PASS, PASS | 차량 40대, 152~155초, 강우 정차 약 33초 |
| `scenario_3_obstacles` | PASS, PASS | 4대 회피, 옆 간격(차량 중심 사이) 3.4~3.6 m, 66초 |
| `scenario_4_road56` | PASS, **FAIL** | 1차 34초. 2차는 3대를 지난 뒤 정지해 제한 시간 200초 초과 |
| `scenario_5_road9` | PASS, PASS | 5대 통과, 43초 |
| `follow_slow_car` | PASS, PASS | 추종 27.0초, 23.2초 |
| `pedestrian_on_route` | FAIL → NOT_TESTED → PASS → PASS | 7.6 m 앞에서 정지 |
| `multi_destination_taxi` | FAIL → PASS | 목적지 2곳, 297초 |

모든 시도에서 충돌은 0회였습니다.

**시나리오 4의 실패:** 세션을 다시 켠 뒤의 시도에서, 내 차가 (-2.0, 77.8)에 멈춰 약 170초 동안 움직이지 않았습니다. 경로와 궤적은 계속 발행됐습니다. 원인은 확인하지 못했으며, 이 배치의 회피는 안정적이라고 볼 수 없습니다.

그 밖의 초기 FAIL과 NOT_TESTED는 시험 도구의 문제였습니다.

- `startup`: 주행 전에는 발행되지 않는 제어 명령을 요구함
- `pedestrian_on_route`: 보행자를 정지 거리 안에 놓으려 해 배치가 거절됨
- `multi_destination_taxi`: 시작 위치 적용 직후 호출해 거절됨. 같은 상황에서 사용자도 다시 호출해야 함

시나리오 2는 두 번 모두 갓길이 아닌 **차로에 정차**(`weather_fallback_stop`)했습니다.

### 같은 버전의 수동 주행

| 항목 | 결과 |
|---|---|
| 도로 70 차단 후 Dijkstra 우회 | PASS, 경로 비용 789 → 835 |
| 목적지 도로 차단 | PASS, 경로 없음으로 처리 |
| 강우 정차와 재출발 3곳(도로 64, 76) | PASS, 정차까지 33~42초, 재출발까지 28~31초 |
| 승객에게 가는 중 호출 취소(수정 후) | PASS, 약 4초 뒤 정지하고 표시등이 빈차로 바뀜 |
| 새로 내려받은 저장소에서 설치와 주행 | PASS, 첫 시작 14.6분(빌드 포함) |

### 승객 탑승용 갓길 정차 전수 시험

126개 지점 중 84곳 성공, 4곳 실패, 38곳 NOT_TESTED, 충돌 0회입니다. 시험 도중 갓길 정차를 고쳤고, 그 수정은 commit `c0cbfff`부터 저장소에 들어 있습니다. 모든 지점을 최종 코드로 다시 시험한 것은 아닙니다. 실패 지점은 도로 3, 도로 30, 74/76 교차부, 28/60 교차부입니다. 도로 16, 17, 18, 66, 73과 회전교차로에는 지도에 갓길이 없습니다.

## 시험하지 않은 항목

| 항목 | 상태 |
|---|---|
| 긴급 제동(AEB) 단독 동작 | NOT_TESTED |
| 반복 주행 성공률 | NOT_TESTED |
| NDT 등 정답 위치를 쓰지 않는 주행 | NOT_TESTED |
| 다른 GPU와 다른 지도 | NOT_TESTED |
| 도로 차단 우회, 갓길 강우 정차의 자동 시험 | NOT_TESTED(수동 주행만 확인) |

## 이전 버전의 측정값

2026-12-16 이전 개발 빌드에서 대부분 1회 측정했습니다. 현재 버전의 성능이 아닙니다.

| 항목 | 측정값 |
|---|---|
| 회피 후 원차선 복귀 | 57.5 m, 10.6초 → 37.9 m, 6.6초 |
| 차량 인식 거리 | 40 m → 75 m |
| 앞차 추종 | 3 m/s 차량을 14.3 m 간격으로 추종 |
| 회전교차로 진입 | 12.5초 간격이면 진입, 8.4초 간격이면 대기 |
| 정지 차량 간격 35 m | 2회 중 1회 실패 |
| 같은 차로에 45 m 간격 4대 | 실패 |

## 테스트로 찾은 결함

주행 코드는 바꾸지 않았으므로 아래 결함은 남아 있습니다.

1. `scripts/run/interactive_persistent_demo.sh`: CARLA 컨테이너 설정이 이미 맞으면 메시지 없이 종료(예전 실행 스크립트, `xfail`)
2. `src/pull_over/weather_speed_profile.py`: 감속 단계 속도가 접근 속도와 같음(현재 쓰지 않는 함수, `xfail`)
3. `scripts/maps/select_town03_corrected_v4.py`: 이전 단계의 해시를 출력(지도 자체는 정상)
4. `maps/manifest.json`: 중간 단계 지도를 실행용 지도로 설명
5. `scripts/run/interactive_session_runtime.sh`: 무결성 목록에 `lane_return.py` 누락
