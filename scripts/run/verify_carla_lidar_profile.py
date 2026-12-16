#!/usr/bin/env python3
"""Read-only verification of the LiDAR attached to the active CARLA Ego."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import carla
import yaml


CHECKED_ATTRIBUTES = (
    "range", "channels", "points_per_second", "upper_fov", "lower_fov",
    "rotation_frequency", "noise_stddev", "dropoff_general_rate",
)


def numeric(value: str) -> float | None:
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def compare_attribute(expected: object, actual: str) -> bool:
    expected_number, actual_number = numeric(str(expected)), numeric(actual)
    if expected_number is not None and actual_number is not None:
        return math.isclose(expected_number, actual_number, rel_tol=1e-6, abs_tol=1e-6)
    return str(expected) == actual


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mapping", required=True)
    parser.add_argument("--expected-map-suffix", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--timeout", type=float, default=5.0)
    args = parser.parse_args()

    mapping_path = Path(args.mapping)
    mapping = yaml.safe_load(mapping_path.read_text())
    sensor_mapping = mapping["sensor_mappings"]["velodyne_top_base_link"]
    expected = sensor_mapping.get("parameters", {})

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    world = client.get_world()
    # Fresh snapshots are read-only; this never ticks or commands the vehicle.
    snapshots = [world.wait_for_tick(args.timeout) for _ in range(3)]
    actors = world.get_actors()
    ego_candidates = [
        actor for actor in actors.filter("vehicle.*")
        if actor.attributes.get("role_name") == "ego_vehicle"
    ]
    result = {
        "schema": "carla_lidar_runtime_profile/v1",
        "world_id": str(world.id),
        "map": world.get_map().name,
        "map_suffix_expected": args.expected_map_suffix,
        "mapping_path": str(mapping_path),
        "mapping_sha256": __import__("hashlib").sha256(mapping_path.read_bytes()).hexdigest(),
        "fresh_snapshots": [snapshot.frame for snapshot in snapshots],
        "ego_count": len(ego_candidates),
        "result": "FAIL",
    }
    failures = []
    if not world.get_map().name.endswith(args.expected_map_suffix):
        failures.append("CARLA map suffix mismatch")
    if len(ego_candidates) != 1:
        failures.append(f"expected one role_name=ego_vehicle actor, found {len(ego_candidates)}")
    if len(ego_candidates) == 1:
        ego = ego_candidates[0]
        attached = [
            actor for actor in actors
            if actor.type_id == sensor_mapping["carla_type"]
            and actor.parent is not None and actor.parent.id == ego.id
        ]
        result["ego"] = {
            "id": ego.id,
            "type": ego.type_id,
            "speed_mps": ego.get_velocity().length(),
        }
        result["attached_lidar_count"] = len(attached)
        if len(attached) != 1:
            failures.append(f"expected one attached LiDAR, found {len(attached)}")
        else:
            lidar = attached[0]
            attrs = dict(lidar.attributes)
            result["lidar"] = {
                "id": lidar.id,
                "parent_id": lidar.parent.id,
                "type": lidar.type_id,
                "attributes": attrs,
            }
            for key in CHECKED_ATTRIBUTES:
                if key not in expected:
                    continue
                if key not in attrs:
                    failures.append(f"active LiDAR does not expose attribute {key}")
                elif not compare_attribute(expected[key], attrs[key]):
                    failures.append(
                        f"{key} mismatch: expected {expected[key]!r}, actual {attrs[key]!r}"
                    )
    result["failures"] = failures
    if not failures:
        result["result"] = "PASS"
    output = Path(args.output)
    output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
    return 0 if not failures else 2


if __name__ == "__main__":
    raise SystemExit(main())
