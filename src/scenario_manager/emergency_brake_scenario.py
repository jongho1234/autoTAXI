import math
import time

import carla


class EmergencyBrakeScenario:
    """
    선행 차량 급정거 Scenario Baseline.

    순서:
    1. NPC 차량 Spawn
    2. Traffic Manager로 차선 주행
    3. 설정된 시간 후 Autopilot 해제
    4. 최대 Brake 입력
    5. 정지 상태 확인

    팀원 수정 후보:
    - 초기속도
    - 급정거 시점
    - Brake 강도
    - 거리 기반 Trigger
    - Ego 차량 접근 시 Trigger
    """

    def __init__(self, client, world, config):
        self.client = client
        self.world = world
        self.config = config

        self.vehicle = None
        self.traffic_manager = None
        self.brake_triggered = False

    def _get_blueprint(self):
        blueprint_id = self.config["lead_vehicle"].get(
            "blueprint",
            "vehicle.tesla.model3",
        )

        blueprint = self.world.get_blueprint_library().find(
            blueprint_id
        )

        if blueprint.has_attribute("role_name"):
            blueprint.set_attribute(
                "role_name",
                "scenario_emergency_brake_vehicle",
            )

        return blueprint

    def _spawn_vehicle(self):
        spawn_points = self.world.get_map().get_spawn_points()

        preferred_index = int(
            self.config["lead_vehicle"].get(
                "spawn_point_index",
                0,
            )
        )

        preferred_index %= len(spawn_points)

        blueprint = self._get_blueprint()

        for offset in range(min(20, len(spawn_points))):
            index = (
                preferred_index + offset
            ) % len(spawn_points)

            vehicle = self.world.try_spawn_actor(
                blueprint,
                spawn_points[index],
            )

            if vehicle is not None:
                self.vehicle = vehicle

                print("EMERGENCY VEHICLE SPAWN: PASS")
                print("ACTOR ID          =", vehicle.id)
                print("SPAWN POINT INDEX =", index)

                return

        raise RuntimeError(
            "No available spawn point for emergency brake vehicle."
        )

    def _enable_autopilot(self):
        tm_port = int(
            self.config.get(
                "traffic_manager",
                {},
            ).get(
                "port",
                8000,
            )
        )

        self.traffic_manager = self.client.get_trafficmanager(
            tm_port
        )

        self.vehicle.set_autopilot(
            True,
            tm_port,
        )

        target_speed = float(
            self.config["lead_vehicle"].get(
                "target_speed_kmh",
                20.0,
            )
        )

        self.traffic_manager.set_desired_speed(
            self.vehicle,
            target_speed,
        )

        print("AUTOPILOT          = ENABLED")
        print("TARGET SPEED       =", target_speed, "km/h")

    def _speed_kmh(self):
        velocity = self.vehicle.get_velocity()

        speed_mps = math.sqrt(
            velocity.x ** 2
            + velocity.y ** 2
            + velocity.z ** 2
        )

        return speed_mps * 3.6

    def _update_spectator(self):
        spectator_config = self.config.get(
            "spectator",
            {},
        )

        if not spectator_config.get(
            "enabled",
            True,
        ):
            return

        transform = self.vehicle.get_transform()
        forward = transform.get_forward_vector()

        distance = float(
            spectator_config.get(
                "distance_m",
                10.0,
            )
        )

        height = float(
            spectator_config.get(
                "height_m",
                6.0,
            )
        )

        pitch = float(
            spectator_config.get(
                "pitch_deg",
                -20.0,
            )
        )

        location = carla.Location(
            x=transform.location.x - forward.x * distance,
            y=transform.location.y - forward.y * distance,
            z=transform.location.z + height,
        )

        rotation = carla.Rotation(
            pitch=pitch,
            yaw=transform.rotation.yaw,
            roll=0.0,
        )

        self.world.get_spectator().set_transform(
            carla.Transform(
                location,
                rotation,
            )
        )

    def _trigger_emergency_brake(self):
        if self.brake_triggered:
            return

        brake_value = float(
            self.config["emergency_brake"].get(
                "brake",
                1.0,
            )
        )

        brake_value = max(
            0.0,
            min(
                1.0,
                brake_value,
            ),
        )

        # Traffic Manager 제어 해제
        self.vehicle.set_autopilot(False)

        # 강제 제동
        self.vehicle.apply_control(
            carla.VehicleControl(
                throttle=0.0,
                brake=brake_value,
                steer=0.0,
                hand_brake=False,
            )
        )

        self.brake_triggered = True

        print()
        print("=======================================")
        print(" EMERGENCY BRAKE TRIGGERED")
        print("=======================================")
        print("BRAKE =", brake_value)
        print()

    def run(self):
        hold_sec = float(
            self.config["scenario"].get(
                "hold_sec",
                15.0,
            )
        )

        trigger_sec = float(
            self.config["emergency_brake"].get(
                "trigger_after_sec",
                5.0,
            )
        )

        self._spawn_vehicle()
        self._enable_autopilot()

        print()
        print("=======================================")
        print(" EMERGENCY BRAKE SCENARIO RUNNING")
        print("=======================================")
        print("BRAKE TRIGGER AFTER =", trigger_sec, "sec")
        print()

        start = time.monotonic()
        last_second = -1

        while True:
            elapsed = time.monotonic() - start

            if elapsed >= hold_sec:
                break

            if (
                not self.brake_triggered
                and elapsed >= trigger_sec
            ):
                self._trigger_emergency_brake()

            # 제동 상태를 계속 유지
            if self.brake_triggered:
                brake_value = float(
                    self.config["emergency_brake"].get(
                        "brake",
                        1.0,
                    )
                )

                self.vehicle.apply_control(
                    carla.VehicleControl(
                        throttle=0.0,
                        brake=brake_value,
                    )
                )

            self._update_spectator()

            current_second = int(elapsed)

            if current_second != last_second:
                print(
                    f"TIME={elapsed:5.1f}s  "
                    f"SPEED={self._speed_kmh():5.1f} km/h  "
                    f"BRAKE={'ON' if self.brake_triggered else 'OFF'}"
                )

                last_second = current_second

            time.sleep(0.05)

    def cleanup(self):
        if self.vehicle is None:
            return

        actor_id = self.vehicle.id

        try:
            self.vehicle.set_autopilot(False)
        except RuntimeError:
            pass

        self.vehicle.destroy()

        print()
        print("EMERGENCY VEHICLE CLEANUP: PASS")
        print("DESTROYED ACTOR ID =", actor_id)

        self.vehicle = None
