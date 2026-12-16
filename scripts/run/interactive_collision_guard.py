#!/usr/bin/env python3
"""Observe one persistent-interactive drive for CARLA collision events.

The guard attaches only CARLA's collision sensor.  It never ticks the world,
moves an actor, or sends vehicle control.
"""

from __future__ import annotations

import argparse
import json
import math
import signal
import time

import carla


running = True


def request_stop(_signum, _frame):
    global running
    running = False


def emit(event: str, **fields):
    print(json.dumps({"event": event, "wall_time": time.time(), **fields}), flush=True)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--iteration", type=int, required=True)
    parser.add_argument("--goal-generation", type=int, required=True)
    parser.add_argument("--timeout", type=float, default=math.inf)
    args = parser.parse_args()
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(5.0)
    deadline = time.monotonic() + 15.0
    egos = []
    while time.monotonic() < deadline:
        # A fresh client connected to a synchronous world can initially expose
        # an empty actor cache.  Wait passively for the bridge-owned next tick.
        world = client.get_world()
        world.wait_for_tick(2.0)
        egos = [
            actor
            for actor in world.get_actors().filter("vehicle.*")
            if actor.attributes.get("role_name") == "ego_vehicle"
        ]
        if len(egos) == 1:
            break
    if len(egos) != 1:
        raise RuntimeError(f"Expected exactly one Ego, got {len(egos)}")
    ego = egos[0]
    collisions = []
    sensor = world.spawn_actor(
        world.get_blueprint_library().find("sensor.other.collision"),
        carla.Transform(),
        attach_to=ego,
    )

    def on_collision(event):
        record = {
            "frame": event.frame,
            "other_actor_id": event.other_actor.id,
            "other_actor_type": event.other_actor.type_id,
            "impulse": {
                "x": event.normal_impulse.x,
                "y": event.normal_impulse.y,
                "z": event.normal_impulse.z,
            },
        }
        collisions.append(record)
        emit("collision", iteration=args.iteration, goal_generation=args.goal_generation, ego_id=ego.id, **record)

    sensor.listen(on_collision)
    emit(
        "collision_guard_ready",
        iteration=args.iteration,
        goal_generation=args.goal_generation,
        ego_id=ego.id,
        sensor_id=sensor.id,
        result="PASS",
    )
    deadline = time.monotonic() + args.timeout
    overlapped = set()
    try:
        while running and time.monotonic() < deadline:
            # Passive synchronization only; the bridge remains the sole tick owner.
            snapshot = world.wait_for_tick(2.0)
            # CARLA can miss walker contacts, so also test the Ego footprint.
            for walker in world.get_actors().filter("walker.pedestrian.*"):
                state = snapshot.find(walker.id)
                ego_state = snapshot.find(ego.id)
                if state is None or ego_state is None or walker.id in overlapped:
                    continue
                delta = state.get_transform().location - ego_state.get_transform().location
                yaw = math.radians(ego_state.get_transform().rotation.yaw)
                box, radius = ego.bounding_box, walker.bounding_box.extent.x
                ahead = delta.x * math.cos(yaw) + delta.y * math.sin(yaw) - box.location.x
                side = -delta.x * math.sin(yaw) + delta.y * math.cos(yaw) - box.location.y
                # Actor origins are mid-height for walkers and ground level for the Ego.
                near = abs(delta.z) < 2.0
                if near and abs(ahead) < box.extent.x + radius and abs(side) < box.extent.y + radius:
                    overlapped.add(walker.id)
                    record = {"frame": snapshot.frame, "other_actor_id": walker.id,
                              "other_actor_type": walker.type_id, "detection": "footprint_overlap"}
                    collisions.append(record)
                    emit("collision", iteration=args.iteration,
                         goal_generation=args.goal_generation, ego_id=ego.id, **record)
    finally:
        sensor.stop()
        sensor.destroy()
    result = "PASS" if not collisions else "FAIL"
    emit(
        "collision_guard_result",
        iteration=args.iteration,
        goal_generation=args.goal_generation,
        ego_id=ego.id,
        collision_count=len(collisions),
        collisions=collisions,
        result=result,
    )
    return 0 if not collisions else 1


if __name__ == "__main__":
    raise SystemExit(main())
