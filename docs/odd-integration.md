# 선택형 Town01 ODD / 시스템 상태 모니터

이 계층은 `origin/de_branch@710286f`에서 효과가 확인된 부분만 선택 통합한
시뮬레이션 실험 도구다. 공식 `baseline_demo.sh`와 RViz Interactive Driving을
대체하지 않는다. Autoware Planning/Control이나 CARLA Ego를 직접 제어하지
않으며, CARLA tick owner는 계속 단일 bridge다.

## 구조와 적용 범위

`config/odd.yaml`은 현재 검증된 Town01 short/corner 구간에만 적용되는 후보
정책이다. `src/odd_monitor/`의 수동 CARLA observer와 정책 엔진, ROS 입력
watchdog이 `scripts/run/odd_monitor.py`에서 합쳐져 `/project/odd/status`를
발행한다. `BASELINE_REQUIRE_ODD=1`로 실행한 공식 mission verifier는 이
상태의 publisher 수, 세션·시퀀스 진행, 수신 시각, profile 및 설정 해시를
확인한 뒤 출발하고 주행 중에도 계속 확인한다. 플래그를 생략하면 공식
baseline의 기존 판정 경로를 사용한다.

모니터는 camera, LiDAR, GNSS, IMU, odometry, velocity, trajectory 및
`/clock`의 수신·timestamp 진행과 기본 payload 유효성을 검사한다. 이는
센서 정확도나 인지 성능을 검증하는 검사가 아니다. 수신 watchdog은 monotonic
wall time을 쓰고, ROS header age는 ROS `/clock`과만 비교한다. CARLA simulation
time은 정지 유지시간 판단에 사용한다. 서로 다른 시간축을 직접 빼지 않는다.

`motion.target_speed_mps`(현재 5 m/s, 18 km/h)는 Autoware 속도 제한
요청값이고, `motion.maximum_speed_mps`(약 8.33 m/s, 30 km/h)는 ODD
상한이다. 두 값은 별도 검증한다. short/corner의 CARLA road/lane 및 영역
whitelist는 RViz에서 임의로 고른 Interactive route에 적용되지 않는다.
새 route에는 별도 profile 설계·검증이 필요하다.

## 실행

첫 터미널에서 공식 baseline을 시작한다.

```bash
BASELINE_ROUTE=short ./scripts/run/baseline_demo.sh start
bash scripts/run/odd_monitor.sh check
bash scripts/run/odd_monitor.sh monitor
```

`check`는 정상 입력이 일정 시간 유지되는지 확인한 뒤 종료한다. `monitor`는
전경에서 계속 동작하므로, 둘째 터미널에서 다음을 실행한다.

```bash
BASELINE_REQUIRE_ODD=1 ./scripts/run/baseline_demo.sh drive
```

정상 종료 후 첫 터미널의 monitor를 Ctrl-C로 종료하고
`./scripts/run/baseline_demo.sh stop`을 실행한다. corner는 시작 전
`BASELINE_ROUTE=corner`로 바꾼다. `Ctrl-C`는 비상정지 명령이 아니므로,
주행 중 모니터 종료 시에는 verifier가 heartbeat 소실을 감지하여 STOP을
요청하는 opt-in 경로를 유지해야 한다.

실험적으로 모니터 자체가 STOP API를 호출하게 하려면 `monitor` 대신
`enforce-stop`을 사용한다. 로그에는 STOP 요청, service 응답과 CARLA의 실제
정지 확인이 별도 event로 남는다. service 성공은 물리적 정지의 증거가 아니다.
중대 fault 후에는 latch가 유지되어 입력만 정상화되어도 자동으로 재출발하지
않는다. `/project/odd/reset`은 정상 입력과 정지 확인 조건을 요구하며,
reset 자체도 autonomous mode로 전환하지 않는다.

실행 로그는 기존 `logs/baseline-demo-YYYYMMDD-HHMMSS/`와 monitor의
`odd-*.jsonl`에 남으며 삭제하지 않는다. 로그 요약은 다음과 같이 확인한다.

```bash
python3 scripts/run/summarize_odd.py logs/baseline-demo-YYYYMMDD-HHMMSS/odd-enforce-stop-YYYYMMDD-HHMMSS.jsonl
bash scripts/run/odd_monitor.sh test
```

## 현재 검증 범위와 제한

2026-09-16 로컬 CARLA 0.9.15 / Autoware 1.9.0 / ROS 2 Jazzy에서
다음 결과를 확인했다. 원시 증거는 Git에서 제외되는 로컬 `logs/` 하위에
보존한다.

| 시험 | 결과 | 로컬 로그 디렉터리 |
| --- | --- | --- |
| ODD opt-in short | PASS, 30.915 m, ARRIVED → STOP | `logs/baseline-demo-20260916-182956/` |
| ODD opt-in corner | PASS, 106.673 m, 약 90.8° 회전 | `logs/baseline-demo-20260916-183336/` |
| 주행 중 강수 fault | 예상 FAIL; STOP 요청·service 성공·실제 정지 별도 기록; 날씨 복구 후 latch 유지 | `logs/baseline-demo-20260916-183739/` |
| 공식 baseline short, ODD off | PASS, 30.923 m | `logs/baseline-demo-20260916-184117/` |
| 공식 baseline corner, ODD off | PASS, 106.689 m | `logs/baseline-demo-20260916-184417/` |

강수 fault 시험의 monitor 로그에는 STOP 요청 3회, 성공 응답 3회,
정지 확인까지 약 2.2초가 기록됐다. verifier도 fault에 반응해 STOP을
요청했으므로 정지 원인을 monitor 하나에만 귀속할 수 없다.

stale stream과 profile mismatch의 거부 동작은 unit test에서 검증했지만,
실제 ROS stream 차단을 통한 fault injection은 아직 하지 않았다. 신호,
장애물, 보행자 회피, 임의 경로, Interactive route와 장시간 주행은 이
정책의 검증 범위 밖이다. 이 모니터는 safety certification이나 독립 MRM을
의미하지 않는다.
