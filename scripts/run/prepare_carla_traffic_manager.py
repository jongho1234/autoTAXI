#!/usr/bin/env python3
"""Load the requested CARLA world before Traffic Manager owns map state."""

import argparse
import json
import time

import carla
from carla_runtime_profile import render_mode


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", required=True)
    parser.add_argument("--timeout", type=float, default=45.0)
    args = parser.parse_args()
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(10.0)
    world = client.get_world()
    settings = world.get_settings()
    if settings.synchronous_mode:
        settings.synchronous_mode = False
        settings.fixed_delta_seconds = None
        world.apply_settings(settings)
    client.load_world_if_different(args.map)
    # World loads reset settings. Apply the render option before Bridge/Ego
    # startup; the bridge remains the sole subsequent synchronous tick owner.
    world = client.get_world()
    settings = world.get_settings()
    settings.no_rendering_mode = render_mode() == 'no-rendering'
    world.apply_settings(settings)
    deadline = time.monotonic() + args.timeout
    stable = 0
    while time.monotonic() < deadline:
        world = client.get_world()
        world.wait_for_tick(5.0)
        map_name = world.get_map().name
        actors = len(world.get_actors())
        spawn_points = len(world.get_map().get_spawn_points())
        stable = stable + 1 if map_name.endswith("/" + args.map) and actors and spawn_points else 0
        if stable >= 3:
            print(json.dumps({
                "event": "traffic_manager_world_ready", "result": "PASS",
                "map": map_name, "world_id": world.id, "actors": actors,
                "spawn_points": spawn_points, "synchronous_mode": False,
                "no_rendering_mode": world.get_settings().no_rendering_mode,
            }), flush=True)
            return
    raise RuntimeError("CARLA world did not become ready before Traffic Manager startup")


if __name__ == "__main__":
    main()
