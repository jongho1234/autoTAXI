import math
import time

import carla


class LeadVehicleScenario:
    """
    차선을 따라 움직이는 선행 차량 Baseline.

    CARLA Traffic Manager를 이용하여 NPC 차량이
    실제 도로 차선을 따라 주행한다.

    팀원 수정 후보:
    - 목표속도 변경
    - 차량 종류 변경
    - 시작 위치 변경
    - 급정거 조건 추가
    - 다른 차량과의 거리 조건 추가
    """

    def __init__(self, client, world, config):
        self.client = client
        self.world = world
        self.config = config

        self.vehicle = None
        self.traffic_manager = None

    def _get_blueprint(self):
        library = self.world.get_blueprint_library()

        preferred_id = self.config["lead_vehicle"].get(
            "blueprint",
            "vehicle.tesla.model3",
        )

        try:
            blueprint = library.find(preferred_id)

        except RuntimeError:
            candidates = list(library.filter("vehicle.*"))

            if not candidates:
                raise RuntimeError(
                    "No vehicle blueprint available."
                )

            blueprint = candidates[0]

            print(
                "WARNING: preferred blueprint unavailable."
            )

        if blueprint.has_attribute("role_name"):
            blueprint.set_attribute(
                "role_name",
                "scenario_lead_vehicle",
            )

        print("VEHICLE BLUEPRINT =", blueprint.id)

        return blueprint

    def _spawn_vehicle(self):
        spawn_points = self.world.get_map().get_spawn_points()

        preferred_index = int(
            self.config["lead_vehicle"].get(
                "spawn_point_index",
                0,
            )
        )

        if not spawn_points:
            raise RuntimeError("No spawn points available.")

        if preferred_index < 0:
            preferred_index = 0

        preferred_index %= len(spawn_points)

        blueprint = self._get_blueprint()

        # 설정한 위치가 사용 중일 경우 다음 Spawn Point들도 확인
        max_attempts = min(20, len(spawn_points))

        for offset in range(max_attempts):
            index = (
                preferred_index + offset
            ) % len(spawn_points)

            transform = spawn_points[index]

            vehicle = self.world.try_spawn_actor(
                blueprint,
                transform,
            )

            if vehicle is not None:
                self.vehicle = vehicle

                print("LEAD VEHICLE SPAWN: PASS")
                print("ACTOR ID          =", vehicle.id)
                print("SPAWN POINT INDEX =", index)

                location = transform.location

                print(
                    "LOCATION          =",
                    round(location.x, 2),
                    round(location.y, 2),
                    round(location.z, 2),
                )

                return vehicle

        raise RuntimeError(
            "Failed to find an available spawn point."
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

        self.traffic_manager = (
            self.client.get_trafficmanager(tm_port)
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

        # CARLA 0.9.15에서 지원되는 경우
        # Traffic Manager의 직접 목표속도 API 사용
        try:
            self.traffic_manager.set_desired_speed(
                self.vehicle,
                target_speed,
            )

            print(
                "TARGET SPEED       =",
                target_speed,
                "km/h",
            )

            print(
                "SPEED CONTROL      = set_desired_speed"
            )

        except (AttributeError, RuntimeError):
            # 혹시 해당 빌드에서 직접 속도설정 API가
            # 동작하지 않을 경우 기본 Traffic Manager 속도 사용
            self.traffic_manager.vehicle_percentage_speed_difference(
                self.vehicle,
                0.0,
            )

            print(
                "WARNING: direct target speed API unavailable."
            )

            print(
                "SPEED CONTROL      = Traffic Manager default"
            )

        print("AUTOPILOT          = ENABLED")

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

        camera_location = carla.Location(
            x=(
                transform.location.x
                - forward.x * distance
            ),
            y=(
                transform.location.y
                - forward.y * distance
            ),
            z=transform.location.z + height,
        )

        camera_rotation = carla.Rotation(
            pitch=pitch,
            yaw=transform.rotation.yaw,
            roll=0.0,
        )

        self.world.get_spectator().set_transform(
            carla.Transform(
                camera_location,
                camera_rotation,
            )
        )

    def run(self):
        hold_sec = float(
            self.config["scenario"].get(
                "hold_sec",
                20.0,
            )
        )

        self._spawn_vehicle()
        self._enable_autopilot()

        print()
        print("=======================================")
        print(" LEAD VEHICLE SCENARIO RUNNING")
        print("=======================================")
        print()

        start_time = time.monotonic()
        last_status_second = -1

        while True:
            elapsed = time.monotonic() - start_time

            if elapsed >= hold_sec:
                break

            self._update_spectator()

            second = int(elapsed)

            if second != last_status_second:
                speed = self._speed_kmh()

                print(
                    f"TIME={elapsed:5.1f}s  "
                    f"SPEED={speed:5.1f} km/h"
                )

                last_status_second = second

            time.sleep(0.05)

    def cleanup(self):
        if self.vehicle is not None:
            actor_id = self.vehicle.id

            try:
                self.vehicle.set_autopilot(False)

            except RuntimeError:
                pass

            try:
                self.vehicle.destroy()

                print("LEAD VEHICLE CLEANUP: PASS")
                print(
                    "DESTROYED ACTOR ID =",
                    actor_id,
                )

            finally:
                self.vehicle = None
