# Scenario Manager

CARLA 테스트 시나리오 생성을 담당하는 모듈입니다.

## Baseline v0.1

현재 기능

- CARLA 연결
- Map 확인
- Spawn Point 확인

## 앞으로 추가할 기능

1. 정지 차량
2. 움직이는 선행 차량
3. 선행 차량 급정지
4. 보행자 횡단
5. 교통신호 시나리오

## 팀원이 수정하기 쉬운 부분

### config/scenario.yaml

다음 값을 변경해 실험할 수 있습니다.

- lead_vehicle.target_speed_kmh
- lead_vehicle.spawn_distance_m
- pedestrian.walking_speed_mps
- emergency_brake.trigger_after_sec

### scenario_manager.py

새로운 Scenario 실행 로직을 추가합니다.

### carla_connection.py

CARLA 연결 및 World 관련 공통 기능을 관리합니다.

## 원칙

Autoware 내부 코드는 여기서 직접 수정하지 않습니다.

CARLA Scenario 생성과 Autoware 자율주행 기능은 분리하여 관리합니다.
