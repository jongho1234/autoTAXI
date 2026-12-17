# 문제 해결

로그는 `logs/interactive-persistent-current/`에 있습니다. 먼저 상태를 확인하세요.

```bash
./scripts/run/interactive_persistent_demo_v4.sh status
./scripts/test/run_integration_tests.sh startup   # 노드, 토픽, 지도, LiDAR, CenterPoint 점검
```

## 설치와 시작

| 증상 | 원인 | 해결 |
|---|---|---|
| `carla.log`에 `Signal 11` | CARLA 서버가 시작 중에 종료됨 | `docker stop carla_0915`와 `aw_interactive_persistent_...` 컨테이너를 내리고 다시 시작 |
| `Map missing or checksum mismatch` | Git LFS 파일을 받지 않았거나 지도가 바뀜 | `git lfs pull` 후 README의 지도 복원 명령을 다시 실행 |
| CenterPoint 체크섬 오류 | TensorRT 엔진이 없거나 다른 GPU에서 만들어짐 | README 설치 3번(차량 인식 모델)을 다시 실행 |
| 첫 실행이 오래 걸림 | 수정한 Autoware 모듈과 RViz 패널을 빌드 | 정상입니다. 인터넷 연결이 필요하며 다음부터는 캐시를 씁니다 |
| `Town03 EKF library differs from the validated build` | `runtime-libs`의 파일이 바뀜 | `git checkout -- runtime-libs` 또는 `scripts/run/build_ekf_localizer.sh`로 다시 빌드 |
| 세션을 켠 뒤 명령이 모두 실패 | 실행 중에 코드나 설정을 고쳐 무결성 검사에 걸림 | `stop` → 수정 → `start` |
| `interactive_demo.sh start`가 메시지 없이 끝남 | 예전 실행 스크립트의 알려진 결함. CARLA 컨테이너 설정이 이미 맞으면 중단됨 | `interactive_persistent_demo_v4.sh`를 사용 |

## 주행과 호출

| 증상 | 원인 | 해결 |
|---|---|---|
| 호출이 `NPC_REQUIRES_FRESH_BRAKED_HOLD`로 거절됨 | 시작 위치를 적용한 직후라 차가 아직 안정되지 않음 | 몇 초 뒤 Call을 다시 누름 |
| `Another GUI action is running` | 앞선 버튼 명령이 처리 중 | 몇 초 뒤 다시 시도 |
| `Previous Passenger Planner profile has not been restored` | Planner 파라미터 복원이 끝나지 않음. Planner 노드가 멈춘 사례가 1회 있음 | 세션을 다시 시작 |
| `NO ROUTE` | 차단한 도로를 피할 길이 없음 | 도로 차단을 해제하거나 목적지를 바꿈 |
| 보행자나 차량이 배치되지 않음 | 내 차의 정지 거리 안이거나, 차선에서 벗어난 위치 | 더 먼 곳이나 차선 위를 클릭. 이유는 `interactive-pedestrian-tool.log`에 남음 |
| 시나리오 차량 일부가 늦게 나타남 | 내 차와 가까운 자리는 비워 두고 기다림 | 정상입니다. 자리가 비면 배치됩니다 |
| 비가 그쳤는데 출발하지 않음 | 정상 판정에는 강수뿐 아니라 노면 젖음, 구름도 포함됨 | `./scripts/run/weather_control.sh clear` |
| 교차로 안에서 비 때문에 멈춘 뒤 출발하지 못함 | 우회전 직전 강우의 알려진 한계 | 시작 위치를 다시 지정 |
| `stop`을 눌렀더니 전부 꺼짐 | `stop`은 세션 전체 종료 | 차만 세울 때는 `hold` |

## 테스트

| 증상 | 해결 |
|---|---|
| 일부 단위 테스트가 건너뛰어짐 | 호스트에 `jq`를 설치 (`sudo apt install jq`) |
| `No running Autoware container` | 통합 테스트 전에 세션을 시작 |
| 통합 테스트가 `NOT_TESTED` | 상황을 만들지 못해 시험하지 않았다는 뜻. 결과 JSON의 `reason` 확인 |
