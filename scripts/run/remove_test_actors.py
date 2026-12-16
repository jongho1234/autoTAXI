#!/usr/bin/env python3
"""Remove only CARLA actors registered by the interactive scenario tools."""

import argparse
import json
from pathlib import Path

from spawn_test_pedestrian import connect_carla, require_stop_mode


def remove_registry(world, registry, traffic_manager_port=None, *, role_name=None):
    if not registry.exists():
        return []
    actor_ids = json.loads(registry.read_text(encoding="utf-8")).get("actor_ids", [])
    removed = []
    retry_ids = []
    for actor_id in actor_ids:
        actor = world.get_actor(actor_id)
        if actor is not None and actor.is_alive:
            if role_name is not None and actor.attributes.get("role_name") != role_name:
                continue
            if traffic_manager_port is not None:
                actor.set_autopilot(False, traffic_manager_port)
            if actor.destroy():
                removed.append(actor_id)
            else:
                retry_ids.append(actor_id)
    if retry_ids:
        registry.write_text(json.dumps({"actor_ids": retry_ids}) + "\n", encoding="utf-8")
        raise RuntimeError(f"CARLA did not remove actors {retry_ids}")
    registry.unlink()
    return removed


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--log-dir", required=True, type=Path)
    args = parser.parse_args()
    require_stop_mode(removing=True)
    _, world = connect_carla()
    world.wait_for_tick(2.0)  # Refresh the actor cache before clearing ownership records.
    folder = args.log_dir / "experimental-perception"
    pedestrians = remove_registry(world, folder / "spawned-pedestrians.json")
    vehicles = remove_registry(
        world, folder / "spawned-vehicles.json", 8000, role_name="interactive_scenario_vehicle",
    )
    record = {
        "event": "scenario_actor_remove", "result": "PASS",
        "removed_pedestrian_ids": pedestrians, "removed_vehicle_ids": vehicles,
    }
    target = args.log_dir / "scenario-actor-tool-status.json"
    target.write_text(json.dumps(record) + "\n", encoding="utf-8")
    print(json.dumps(record), flush=True)


if __name__ == "__main__":
    main()
