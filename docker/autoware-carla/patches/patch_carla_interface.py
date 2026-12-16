from pathlib import Path

BASE = Path(
    "/opt/autoware/autoware_carla_interface/"
    "lib/python3.12/site-packages/autoware_carla_interface"
)

AUTO = BASE / "carla_autoware.py"
PROVIDER = BASE / "modules/carla_data_provider.py"


# ============================================================
# 1. CARLA world readiness patch
# ============================================================

text = AUTO.read_text()

old = '''        # Wait for the world to be fully loaded
        # This is critical for non-default maps that need time to load
        time.sleep(2.0)

        self.world = client.get_world()

        # Verify world is ready by attempting to tick it
        # This ensures the world is fully initialized before accessing settings
        try:
            self.world.tick()
        except RuntimeError:
            # If synchronous mode is not enabled yet, tick() may fail
            # In this case, just wait a bit more
            time.sleep(1.0)

        settings = self.world.get_settings()
'''

new = '''        # Wait until the requested CARLA world is actually ready.
        #
        # load_world_if_different() may return before all map actors are
        # available. Enabling synchronous mode too early can leave the bridge
        # trying to spawn the ego vehicle against an incompletely loaded world.
        readiness_timeout = 30.0
        readiness_start = time.time()
        ready_count = 0

        while True:
            self.world = client.get_world()

            map_name = self.world.get_map().name
            actor_count = len(self.world.get_actors())
            spawn_count = len(self.world.get_map().get_spawn_points())

            print(
                f"[CARLA READY] map={map_name} "
                f"actors={actor_count} "
                f"spawn_points={spawn_count}",
                flush=True,
            )

            map_ready = map_name.endswith(self.carla_map)
            world_ready = actor_count > 0 and spawn_count > 0

            if map_ready and world_ready:
                ready_count += 1
            else:
                ready_count = 0

            # Require several consecutive healthy observations so that the
            # world is not merely in a transient map-loading state.
            if ready_count >= 3:
                print("[CARLA READY] WORLD READY: PASS", flush=True)
                break

            if time.time() - readiness_start > readiness_timeout:
                raise RuntimeError(
                    "CARLA world readiness timeout: "
                    f"map={map_name}, actors={actor_count}, "
                    f"spawn_points={spawn_count}"
                )

            try:
                self.world.wait_for_tick(1.0)
            except RuntimeError:
                pass

            time.sleep(0.25)

        settings = self.world.get_settings()
'''

if old not in text:
    raise RuntimeError("carla_autoware.py target block not found")

text = text.replace(old, new, 1)
AUTO.write_text(text)

print("PATCH 1: world readiness PASS")


# ============================================================
# 2. Bounded ego spawn attempts
# ============================================================

text = PROVIDER.read_text()

old = '''        if random_location:
            actor = None
            while not actor:
                spawn_point = CarlaDataProvider._rng.choice(CarlaDataProvider._spawn_points)
                actor = CarlaDataProvider._world.try_spawn_actor(blueprint, spawn_point)
'''

new = '''        if random_location:
            actor = None
            max_spawn_attempts = 100

            for attempt in range(1, max_spawn_attempts + 1):
                spawn_point = CarlaDataProvider._rng.choice(
                    CarlaDataProvider._spawn_points
                )

                actor = CarlaDataProvider._world.try_spawn_actor(
                    blueprint, spawn_point
                )

                if actor is not None:
                    print(
                        f"[EGO SPAWN] PASS attempt={attempt} "
                        f"actor_id={actor.id}",
                        flush=True,
                    )
                    break

                if attempt == 1 or attempt % 10 == 0:
                    print(
                        f"[EGO SPAWN] retry {attempt}/{max_spawn_attempts}",
                        flush=True,
                    )

            if actor is None:
                raise RuntimeError(
                    "Failed to spawn CARLA actor "
                    f"{model} after {max_spawn_attempts} attempts"
                )
'''

if old not in text:
    raise RuntimeError("carla_data_provider.py target block not found")

text = text.replace(old, new, 1)
PROVIDER.write_text(text)

print("PATCH 2: bounded ego spawn PASS")

print("AUTOWARE CARLA PATCH: PASS")
