import time

import carla


class StaticVehicleScenario:
    """
    정지 차량 시나리오 Baseline.

    현재 기능:
    - 지정 Spawn Point에 차량 생성
    - 차량을 정지 상태로 유지
    - Spectator Camera 자동 이동
    - 실험 종료 후 차량 삭제

    팀원 개선 후보:
    - 다른 차량 Blueprint
    - Spawn 위치 변경
    - 여러 대 차량 생성
    - 차량 위치를 ego 기준 거리로 계산
    """

    def __init__(self, world, config):
        self.world = world
        self.config = config
        self.vehicle = None

    def _get_vehicle_blueprint(self):
        library = self.world.get_blueprint_library()

        preferred_id = self.config["static_vehicle"]["blueprint"]

        try:
            blueprint = library.find(preferred_id)
            print("VEHICLE BLUEPRINT =", preferred_id)
            return blueprint

        except RuntimeError:
            print(
                "WARNING: Preferred blueprint not found:",
                preferred_id,
            )

        candidates = []

        for blueprint in library.filter("vehicle.*"):
            if blueprint.has_attribute("number_of_wheels"):
                wheels = int(blueprint.get_attribute("number_of_wheels"))

                if wheels == 4:
                    candidates.append(blueprint)

        if not candidates:
            raise RuntimeError("No usable 4-wheel vehicle blueprint found.")

        blueprint = candidates[0]

        print("FALLBACK BLUEPRINT =", blueprint.id)

        return blueprint

    def _move_spectator(self):
        spectator_config = self.config.get("spectator", {})

        if not spectator_config.get("enabled", True):
            return

        transform = self.vehicle.get_transform()
        forward = transform.get_forward_vector()

        distance = float(
            spectator_config.get("distance_m", 10.0)
        )

        height = float(
            spectator_config.get("height_m", 6.0)
        )

        pitch = float(
            spectator_config.get("pitch_deg", -20.0)
        )

        camera_location = carla.Location(
            x=transform.location.x - forward.x * distance,
            y=transform.location.y - forward.y * distance,
            z=transform.location.z + height,
        )

        camera_rotation = carla.Rotation(
            pitch=pitch,
            yaw=transform.rotation.yaw,
            roll=0.0,
        )

        spectator = self.world.get_spectator()

        spectator.set_transform(
            carla.Transform(
                camera_location,
                camera_rotation,
            )
        )

        print("SPECTATOR CAMERA: MOVED")

    def spawn(self):
        spawn_points = self.world.get_map().get_spawn_points()

        spawn_index = int(
            self.config["static_vehicle"]["spawn_point_index"]
        )

        if spawn_index < 0 or spawn_index >= len(spawn_points):
            raise IndexError(
                f"Invalid spawn point index: {spawn_index}. "
                f"Available range: 0 ~ {len(spawn_points) - 1}"
            )

        transform = spawn_points[spawn_index]

        blueprint = self._get_vehicle_blueprint()

        if blueprint.has_attribute("role_name"):
            blueprint.set_attribute(
                "role_name",
                "scenario_static_vehicle",
            )

        self.vehicle = self.world.try_spawn_actor(
            blueprint,
            transform,
        )

        if self.vehicle is None:
            raise RuntimeError(
                f"Failed to spawn vehicle at point {spawn_index}. "
                "The spawn point may already be occupied."
            )

        use_physics = bool(
            self.config["static_vehicle"].get(
                "physics",
                False,
            )
        )

        self.vehicle.set_simulate_physics(use_physics)

        print("STATIC VEHICLE SPAWN: PASS")
        print("ACTOR ID            =", self.vehicle.id)
        print("BLUEPRINT           =", self.vehicle.type_id)
        print("SPAWN POINT INDEX   =", spawn_index)
        print(
            "LOCATION            =",
            round(transform.location.x, 2),
            round(transform.location.y, 2),
            round(transform.location.z, 2),
        )
        print("PHYSICS             =", use_physics)

        self._move_spectator()

        return self.vehicle

    def run(self):
        hold_sec = float(
            self.config["scenario"].get(
                "hold_sec",
                20.0,
            )
        )

        self.spawn()

        print()
        print("=======================================")
        print(" STATIC VEHICLE SCENARIO RUNNING")
        print("=======================================")
        print(f"Vehicle will remain for {hold_sec:.1f} seconds.")
        print("CARLA 화면에서 차량을 확인하세요.")
        print()

        time.sleep(hold_sec)

    def cleanup(self):
        if self.vehicle is not None:
            actor_id = self.vehicle.id

            try:
                self.vehicle.destroy()
                print("STATIC VEHICLE CLEANUP: PASS")
                print("DESTROYED ACTOR ID =", actor_id)

            finally:
                self.vehicle = None
