#!/usr/bin/env python3
"""CARLA readiness/status checks for the normal baseline demo.

This helper never ticks the world, spawns actors, moves the Ego, or controls it.
The only mutation is selecting the already-verified ClearNoon weather in
``prepare`` mode, after the bridge has loaded Town01 and spawned its actors.
"""

import argparse
import json
import math
import sys
import time

import carla
from carla_runtime_profile import camera_required, render_mode


DEFAULT_START_X = 229.78167724609375
DEFAULT_START_Y = 2.0201120376586914
EXPECTED_SENSORS = {
    "sensor.camera.rgb",
    "sensor.lidar.ray_cast",
    "sensor.other.gnss",
    "sensor.other.imu",
}
if not camera_required():
    EXPECTED_SENSORS.remove('sensor.camera.rgb')


def call_before_deadline(client, deadline, operation, *args):
    remaining = deadline - time.monotonic()
    if remaining <= 0:
        raise TimeoutError('CARLA RPC readiness deadline expired')
    client.set_timeout(min(5.0, remaining))
    return operation(*args)


def connect(timeout: float, deadline=None) -> tuple[carla.Client, carla.World]:
    deadline = time.monotonic() + timeout if deadline is None else deadline
    last_error = None
    while time.monotonic() < deadline:
        try:
            client = carla.Client("127.0.0.1", 2000)
            world = call_before_deadline(client, deadline, client.get_world)
            for operation in (world.get_map, world.get_snapshot, world.get_actors):
                call_before_deadline(client, deadline, operation)
            return client, world
        except (RuntimeError, OSError) as error:
            last_error = error
            time.sleep(min(1.0, max(0.0, deadline-time.monotonic())))
    raise RuntimeError(f"CARLA RPC did not become ready: {last_error}")


def world_record(world: carla.World, read=lambda operation: operation()) -> dict:
    actors = read(world.get_actors)
    egos = [
        actor
        for actor in actors.filter("vehicle.*")
        if actor.attributes.get("role_name") == "ego_vehicle"
    ]
    sensors = []
    for sensor in actors.filter("sensor.*"):
        parent = sensor.parent
        sensors.append(
            {
                "id": sensor.id,
                "type": sensor.type_id,
                "parent_id": parent.id if parent else None,
                "alive": sensor.is_alive,
            }
        )
    snapshot = read(world.get_snapshot)
    settings = read(world.get_settings)
    record = {
        "map": read(world.get_map).name,
        "world_id": world.id,
        "frame": snapshot.frame,
        "elapsed_seconds": snapshot.timestamp.elapsed_seconds,
        "synchronous_mode": settings.synchronous_mode,
        "no_rendering_mode": settings.no_rendering_mode,
        "actor_count": len(actors),
        "ego_count": len(egos),
        "sensor_count": len(sensors),
        "sensors": sensors,
    }
    if egos:
        ego = egos[0]
        transform = read(ego.get_transform)
        velocity = read(ego.get_velocity)
        record["ego"] = {
            "id": ego.id,
            "type": ego.type_id,
            "alive": ego.is_alive,
            "x": transform.location.x,
            "y": transform.location.y,
            "z": transform.location.z,
            "yaw": transform.rotation.yaw,
            "speed_mps": math.sqrt(
                velocity.x**2 + velocity.y**2 + velocity.z**2
            ),
        }
    return record


def readiness(args: argparse.Namespace) -> int:
    if args.timeout <= 0 or args.samples < 1:
        raise ValueError('positive timeout and at least one sample are required')
    deadline = time.monotonic() + args.timeout
    client, world = connect(args.timeout, deadline)
    previous_frame = None
    for sample in range(1, args.samples + 1):
        # Reacquire the World proxy so a concurrent bridge map load cannot leave
        # this read-only client reporting an old world instance.
        world = call_before_deadline(client, deadline, client.get_world)
        remaining = deadline-time.monotonic()
        call_before_deadline(client, deadline, world.wait_for_tick, min(5.0, max(.001, remaining)))
        record = world_record(world, lambda operation: call_before_deadline(client, deadline, operation))
        record.update(event="carla_rpc_sample", sample=sample)
        print(json.dumps(record), flush=True)
        if record['frame'] <= 0 or (previous_frame is not None and record['frame'] <= previous_frame):
            raise RuntimeError("CARLA frame did not advance during readiness")
        previous_frame = record["frame"]
        if sample < args.samples:
            time.sleep(min(0.2, max(0.0, deadline-time.monotonic())))
    print(json.dumps({"event": "carla_rpc_readiness", "result": "PASS"}), flush=True)
    return 0


def prepare(args: argparse.Namespace) -> int:
    _, world = connect(args.timeout)
    # Passive wait only. The bridge remains the sole synchronous tick owner.
    world.wait_for_tick(5.0)
    if not world.get_map().name.endswith(args.expected_map_suffix):
        raise RuntimeError(
            f"Expected CARLA map suffix {args.expected_map_suffix!r}, "
            f"got {world.get_map().name}"
        )
    world.set_weather(carla.WeatherParameters.ClearNoon)
    time.sleep(0.25)
    record = world_record(world)
    if record['no_rendering_mode'] != (render_mode() == 'no-rendering'):
        raise RuntimeError('CARLA render settings differ from session profile')
    if record["ego_count"] != 1:
        raise RuntimeError(f"Expected exactly one Ego, got {record['ego_count']}")
    ego = record["ego"]
    start_error = math.hypot(ego["x"] - args.start_x, ego["y"] - args.start_y)
    if start_error > args.start_tolerance:
        raise RuntimeError(
            f"Ego is {start_error:.3f} m from verified start; run stop then start"
        )
    attached_types = {
        sensor["type"]
        for sensor in record["sensors"]
        if sensor["parent_id"] == ego["id"] and sensor["alive"]
    }
    # A reused Ego may still carry the drive attempt's collision observer.
    bridge_types = attached_types - {"sensor.other.collision"}
    if bridge_types != EXPECTED_SENSORS:
        raise RuntimeError(
            f"Expected attached sensors {sorted(EXPECTED_SENSORS)}, "
            f"got {sorted(attached_types)}"
        )
    weather = world.get_weather()
    if weather.precipitation != 0 or weather.sun_altitude_angle <= 0:
        raise RuntimeError("ClearNoon verification failed")
    record.update(
        event="baseline_world_prepare",
        weather="ClearNoon",
        start_error_m=start_error,
        result="PASS",
    )
    print(json.dumps(record), flush=True)
    return 0


def status(args: argparse.Namespace) -> int:
    _, world = connect(args.timeout)
    # A fresh client connected to the bridge-owned synchronous world initially
    # has frame 0 and an empty actor cache. Wait passively for the next frame.
    world.wait_for_tick(5.0)
    record = world_record(world)
    record.update(event="carla_status")
    print(json.dumps(record, indent=2), flush=True)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=("readiness", "prepare", "status"))
    parser.add_argument("--timeout", type=float, default=120.0)
    parser.add_argument("--samples", type=int, default=20)
    parser.add_argument("--start-tolerance", type=float, default=3.0)
    parser.add_argument("--start-x", type=float, default=DEFAULT_START_X)
    parser.add_argument("--start-y", type=float, default=DEFAULT_START_Y)
    parser.add_argument("--expected-map-suffix", default="/Town01")
    args = parser.parse_args()
    return {"readiness": readiness, "prepare": prepare, "status": status}[args.mode](args)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as error:  # Preserve a short, machine-readable failure.
        print(
            json.dumps(
                {
                    "event": "baseline_carla_check",
                    "result": "FAIL",
                    "error_type": type(error).__name__,
                    "message": str(error),
                }
            ),
            file=sys.stderr,
            flush=True,
        )
        raise
