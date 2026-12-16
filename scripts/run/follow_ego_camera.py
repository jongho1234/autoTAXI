#!/usr/bin/env python3
"""Keep the CARLA spectator behind the Baseline Ego.

The bridge remains the only tick owner. This process waits for frames passively
and changes only the spectator transform; it never changes the Ego, actors,
weather, world settings, or vehicle controls.
"""

import argparse
import json
import math
import signal
import time

import carla


running = True


def stop_requested(_signum, _frame):
    global running
    running = False


def find_ego(world: carla.World):
    egos = [
        actor
        for actor in world.get_actors().filter("vehicle.*")
        if actor.attributes.get("role_name") == "ego_vehicle"
    ]
    if len(egos) != 1:
        raise RuntimeError(f"Expected exactly one Ego, got {len(egos)}")
    return egos[0]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--distance", type=float, default=8.0)
    parser.add_argument("--height", type=float, default=4.0)
    parser.add_argument("--pitch", type=float, default=-15.0)
    parser.add_argument("--timeout", type=float, default=5.0)
    args = parser.parse_args()

    signal.signal(signal.SIGINT, stop_requested)
    signal.signal(signal.SIGTERM, stop_requested)

    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(args.timeout)
    world = client.get_world()
    world.wait_for_tick(args.timeout)
    ego = find_ego(world)
    spectator = world.get_spectator()
    updates = 0
    consecutive_timeouts = 0

    while running:
        try:
            world.wait_for_tick(args.timeout)
            consecutive_timeouts = 0
        except RuntimeError:
            consecutive_timeouts += 1
            if consecutive_timeouts >= 3:
                raise
            continue

        if not ego.is_alive:
            world = client.get_world()
            ego = find_ego(world)
            spectator = world.get_spectator()

        transform = ego.get_transform()
        forward = transform.get_forward_vector()
        camera_location = carla.Location(
            x=transform.location.x - forward.x * args.distance,
            y=transform.location.y - forward.y * args.distance,
            z=transform.location.z + args.height,
        )
        camera_rotation = carla.Rotation(
            pitch=args.pitch,
            yaw=transform.rotation.yaw,
            roll=0.0,
        )
        spectator.set_transform(carla.Transform(camera_location, camera_rotation))
        updates += 1

        if updates == 1 or updates % 40 == 0:
            speed = ego.get_velocity()
            print(
                json.dumps(
                    {
                        "event": "spectator_follow",
                        "result": "PASS",
                        "frame": world.get_snapshot().frame,
                        "ego_id": ego.id,
                        "ego_x": transform.location.x,
                        "ego_y": transform.location.y,
                        "ego_speed_mps": math.sqrt(
                            speed.x**2 + speed.y**2 + speed.z**2
                        ),
                        "camera_x": camera_location.x,
                        "camera_y": camera_location.y,
                        "camera_z": camera_location.z,
                        "distance_m": args.distance,
                        "height_m": args.height,
                        "pitch_deg": args.pitch,
                        "updates": updates,
                    }
                ),
                flush=True,
            )

    print(
        json.dumps(
            {"event": "spectator_follow", "result": "STOPPED", "updates": updates}
        ),
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
