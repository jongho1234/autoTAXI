#!/usr/bin/env python3
"""Spawn/remove one static perception-test pedestrian without ticking CARLA."""

import argparse
import json
import math
import os
import time

import carla
import rclpy
import yaml
from autoware_adapi_v1_msgs.msg import OperationModeState
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

CONFIG_PATH = "/project/config/experimental_perception.yaml"


def log(event, **fields):
    """Print one machine-readable line for the RViz dispatcher and session log."""
    print(json.dumps({"event": event, "time": time.time(), **fields}), flush=True)


def require_stop_mode(timeout_sec=5.0, removing=False):
    """Require a fresh Autoware STOP state; removal is also allowed in a drive."""
    rclpy.init()
    node = Node("experimental_pedestrian_spawn_guard")
    latest = {"state": None}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(
        OperationModeState,
        "/api/operation_mode/state",
        lambda message: latest.update(state=message),
        qos,
    )
    deadline = time.monotonic() + timeout_sec
    try:
        while time.monotonic() < deadline and latest["state"] is None:
            rclpy.spin_once(node, timeout_sec=0.2)
        state = latest["state"]
        if state is None:
            raise RuntimeError("No Autoware operation-mode state received")
        allowed = (OperationModeState.STOP,) + ((OperationModeState.AUTONOMOUS,) if removing else ())
        if state.mode not in allowed or state.is_in_transition:
            raise RuntimeError("Pedestrian test actor changes require Autoware STOP mode")
        return state.mode
    finally:
        node.destroy_node()
        rclpy.shutdown()


def connect_carla():
    """Connect to the existing CARLA server on a supported interactive map."""
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(5.0)
    world = client.get_world()
    if not world.get_map().name.endswith(("/Town01", "/Town03_Opt", "/Town10HD_Opt")):
        raise RuntimeError(f"Unsupported interactive CARLA map: {world.get_map().name}")
    return client, world


def find_stopped_ego(client, speed_limit, timeout_sec=10.0):
    """Wait for one stable bridge-owned Ego and ensure it is physically stopped."""
    deadline = time.monotonic() + timeout_sec
    previous_ego_id = None
    stable_samples = 0
    last_count = 0
    while time.monotonic() < deadline:
        # Re-fetch World while the bridge may just have completed an actor respawn.
        world = client.get_world()
        # Passive snapshot refresh: new CARLA clients otherwise may see an empty
        # actor cache in synchronous mode. The bridge remains the only tick owner.
        world.wait_for_tick(2.0)
        egos = [
            actor for actor in world.get_actors().filter("vehicle.*")
            if actor.attributes.get("role_name") == "ego_vehicle"
        ]
        last_count = len(egos)
        if len(egos) == 1:
            ego = egos[0]
            velocity = ego.get_velocity()
            speed = math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)
            if speed >= speed_limit:
                raise RuntimeError(f"Ego is moving ({speed:.3f} m/s); stop before spawning")
            if ego.id == previous_ego_id:
                stable_samples += 1
            else:
                previous_ego_id = ego.id
                stable_samples = 1
            if stable_samples >= 3:
                return world, ego, speed
        else:
            previous_ego_id = None
            stable_samples = 0
        time.sleep(0.25)
    raise RuntimeError(
        f"Could not observe exactly one stable Ego within {timeout_sec:.0f}s "
        f"(last observed {last_count}); verify CARLA bridge and applied Start"
    )


def actor_registry_path(log_dir):
    """Return the per-session registry used to remove only our spawned actor."""
    folder = os.path.join(log_dir, "experimental-perception")
    os.makedirs(folder, exist_ok=True)
    return os.path.join(folder, "spawned-pedestrians.json")


def spawn_one(world, ego, registry, settings):
    """Put one static walker on an available mapped sidewalk ahead of stopped Ego."""
    if os.path.exists(registry):
        with open(registry, encoding="utf-8") as actor_file:
            recorded = json.load(actor_file)
        if any((world.get_actor(actor_id) is not None) for actor_id in recorded.get("actor_ids", [])):
            raise RuntimeError("A test pedestrian is already spawned; remove it before adding another")

    ego_transform = ego.get_transform()
    world_map = world.get_map()
    blueprints = sorted(world.get_blueprint_library().filter("walker.pedestrian.*"),
                        key=lambda blueprint: blueprint.id)
    if not blueprints:
        raise RuntimeError("CARLA has no walker.pedestrian blueprints")
    blueprint = next(
        (item for item in blueprints if item.id.endswith(".0001")), blueprints[0]
    )
    if blueprint.has_attribute("is_invincible"):
        blueprint.set_attribute("is_invincible", "true")
    if blueprint.has_attribute("role_name"):
        blueprint.set_attribute("role_name", "experimental_pedestrian_test")
    actor = None
    chosen_distance = None
    location = None
    for distance in settings["ahead_distance_candidates_m"]:
        ahead = ego_transform.location + ego_transform.get_forward_vector() * distance
        driving_waypoint = world_map.get_waypoint(
            ahead, project_to_road=True, lane_type=carla.LaneType.Driving
        )
        if driving_waypoint is None:
            continue
        side = driving_waypoint.transform.get_right_vector()
        sidewalk_hint = driving_waypoint.transform.location + side * (
            driving_waypoint.lane_width / 2.0 + settings["lane_edge_clearance_m"]
        )
        sidewalk_waypoint = world_map.get_waypoint(
            sidewalk_hint,
            project_to_road=True,
            lane_type=carla.LaneType.Sidewalk,
        )
        if sidewalk_waypoint is None:
            continue
        location = sidewalk_waypoint.transform.location
        transform = carla.Transform(
            carla.Location(x=location.x, y=location.y, z=location.z + 0.1),
            carla.Rotation(yaw=sidewalk_waypoint.transform.rotation.yaw),
        )
        actor = world.try_spawn_actor(blueprint, transform)
        if actor is not None:
            chosen_distance = distance
            break
    if actor is None:
        raise RuntimeError(
            "CARLA rejected all mapped sidewalk spawn locations "
            f"({settings['ahead_distance_candidates_m']} m ahead); no actor was added"
        )
    with open(registry, "w", encoding="utf-8") as actor_file:
        json.dump({"actor_ids": [actor.id], "blueprint": blueprint.id}, actor_file, indent=2)
        actor_file.write("\n")
    log(
        "pedestrian_spawn", result="PASS", actor_id=actor.id, blueprint=blueprint.id,
        x=location.x, y=location.y, z=location.z, ego_id=ego.id,
        placement="mapped_sidewalk_ahead", ahead_distance_m=chosen_distance,
        static=True, tick_owner="CARLA bridge",
    )


def remove_spawned(world, registry):
    """Remove only actor IDs recorded by this tool; never touch other walkers."""
    if not os.path.exists(registry):
        log("pedestrian_remove", result="PASS", removed=0)
        return
    with open(registry, encoding="utf-8") as actor_file:
        actor_ids = json.load(actor_file).get("actor_ids", [])
    removed = 0
    for actor_id in actor_ids:
        actor = world.get_actor(actor_id)
        if actor is not None and actor.is_alive:
            actor.destroy()
            removed += 1
    os.unlink(registry)
    log("pedestrian_remove", result="PASS", removed=removed, actor_ids=actor_ids)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=("spawn", "remove"))
    parser.add_argument("--log-dir", required=True)
    args = parser.parse_args()
    with open(CONFIG_PATH, encoding="utf-8") as config_file:
        settings = yaml.safe_load(config_file)["pedestrian_test_spawn"]
    require_stop_mode(removing=args.action == "remove")
    client, world = connect_carla()
    world, ego, speed = find_stopped_ego(client, settings["ego_speed_limit_mps"])
    registry = actor_registry_path(args.log_dir)
    if args.action == "spawn":
        spawn_one(world, ego, registry, settings)
    else:
        remove_spawned(world, registry)
        status = os.path.join(args.log_dir, "pedestrian-tool-status.json")
        temporary = status + f".tmp.{os.getpid()}"
        with open(temporary, "w", encoding="utf-8") as stream:
            json.dump({"event": "pedestrian_remove", "result": "PASS", "time": time.time()}, stream)
            stream.write("\n")
        os.replace(temporary, status)
    log("pedestrian_test_action", result="PASS", action=args.action,
        ego_speed_mps=speed)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        log("pedestrian_test_action", result="FAIL", error=str(error))
        raise SystemExit(1)
