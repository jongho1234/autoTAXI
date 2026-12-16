#!/usr/bin/env python3
"""Apply, inspect or restore the 1.5x engine torque curve of a stopped CARLA Ego."""

import argparse
import csv
import fcntl
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time


FACTOR = 1.5
STOP_SPEED_MPS = 0.01
STOP_DRIFT_M = 0.01
STOP_SIM_SECONDS = 1.0


def curve(physics):
    points = [(float(point.x), float(point.y)) for point in physics.torque_curve]
    if not points or any(not all(map(math.isfinite, point)) for point in points):
        raise RuntimeError("CARLA returned an invalid torque curve")
    return points


def matching(first, second):
    return len(first) == len(second) and all(
        rpm == target_rpm and math.isclose(torque, target_torque, rel_tol=1e-6, abs_tol=1e-5)
        for (rpm, torque), (target_rpm, target_torque) in zip(first, second)
    )


def single_ego(world):
    deadline = time.monotonic() + 3.0
    while True:
        egos = [actor for actor in world.get_actors().filter("vehicle.*")
                if actor.attributes.get("role_name") == "ego_vehicle"]
        if len(egos) == 1:
            return egos[0]
        remaining = deadline - time.monotonic()
        if len(egos) > 1 or remaining <= 0:
            raise RuntimeError(f"Expected exactly one ego_vehicle, found {len(egos)}")
        try:
            world.wait_for_tick(min(remaining, 0.5))
        except RuntimeError as error:
            if "timeout" not in str(error).lower() and "time-out" not in str(error).lower():
                raise


def wait_for_standstill(world, ego_id, *, wait_for_settle=False):
    deadline = time.monotonic() + 8.0
    first_sim = origin = previous_frame = None
    while (remaining := deadline - time.monotonic()) > 0:
        snapshot = world.wait_for_tick(min(remaining, 1.0))
        actor = snapshot.find(ego_id) if snapshot is not None else None
        if actor is None:
            raise RuntimeError("Ego unavailable in the current CARLA frame")
        if previous_frame is not None and snapshot.frame <= previous_frame:
            raise RuntimeError("CARLA frames are not advancing")
        previous_frame = snapshot.frame
        position = actor.get_transform().location
        sim = snapshot.timestamp.elapsed_seconds
        moving = actor.get_velocity().length() >= STOP_SPEED_MPS
        drifted = origin is not None and math.dist(
            (origin.x, origin.y, origin.z), (position.x, position.y, position.z)
        ) >= STOP_DRIFT_M
        if moving or drifted:
            if not wait_for_settle:
                raise RuntimeError("Ego is moving or drifting; stop it before changing torque")
            first_sim = origin = None
            continue
        if origin is None:
            first_sim, origin = sim, position
        if sim - first_sim >= STOP_SIM_SECONDS:
            return
    raise RuntimeError("Could not verify one simulated second of standstill")


def verify_readback(world, ego, target, backup, *, changed):
    deadline = time.monotonic() + 3.0
    while True:
        current = curve(ego.get_physics_control())
        if matching(current, target):
            return current
        remaining = deadline - time.monotonic()
        if not changed or remaining <= 0:
            raise RuntimeError(f"Torque readback does not match requested curve; backup retained at {backup}")
        # CARLA can expose the pre-update physics until the bridge's next frame.
        snapshot = world.wait_for_tick(min(remaining, 1.0))
        if snapshot is None or snapshot.find(ego.id) is None:
            raise RuntimeError(f"Ego unavailable during torque readback; backup retained at {backup}")


def save_original(path, identity, original):
    # Commit the recovery data before changing physics. Keep the first baseline.
    with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as stream:
        tmp = Path(stream.name)
        try:
            json.dump({"ego": identity, "original_curve": original}, stream, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
            os.replace(tmp, path)
            directory = os.open(path.parent, os.O_DIRECTORY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)
        finally:
            tmp.unlink(missing_ok=True)


def run(args, carla):
    client = carla.Client(args.host, args.port)
    client.set_timeout(3.0)
    world = client.get_world()
    ego = single_ego(world)
    identity = {"world_id": world.id, "actor_id": ego.id, "type_id": ego.type_id,
                "map": world.get_map().name, "port": args.port}
    path = args.state_dir / f"world-{world.id}-ego-{ego.id}.json"
    if args.action != "status":
        path.parent.mkdir(parents=True, exist_ok=True)
    if not path.parent.is_dir():
        return {"action": "status", "ego": identity, "state": "NO_BACKUP",
                "backup": str(path), "curve": curve(ego.get_physics_control())}

    # Directory lock also serializes the first invocation, before a backup exists.
    directory = os.open(path.parent, os.O_DIRECTORY)
    try:
        fcntl.flock(directory, fcntl.LOCK_SH if args.action == "status" else fcntl.LOCK_EX)
        if client.get_world().id != world.id or single_ego(world).id != ego.id:
            raise RuntimeError("CARLA World or Ego changed")
        original = None
        if path.exists():
            saved = json.loads(path.read_text())
            if saved["ego"] != identity:
                raise RuntimeError("Torque backup does not match the current CARLA World and Ego")
            original = saved["original_curve"]
            if not original or any(not all(map(math.isfinite, point)) for point in original):
                raise RuntimeError("Torque backup contains an invalid curve")

        if args.action != "status":
            if args.action == "restore" and original is None:
                raise RuntimeError("No original torque curve saved for this Ego")
            wait_for_standstill(world, ego.id, wait_for_settle=args.wait_for_settle)
            if client.get_world().id != world.id or single_ego(world).id != ego.id:
                raise RuntimeError("CARLA World or Ego changed during standstill verification")

        physics = ego.get_physics_control()
        current = curve(physics)
        if args.action == "apply" and original is None:
            original = current
            save_original(path, identity, original)
        scaled = [(rpm, torque * FACTOR) for rpm, torque in original] if original else None

        changed = False
        if args.action != "status":
            if not (matching(current, original) or matching(current, scaled)):
                raise RuntimeError("Current torque curve differs from both saved curves; inspect status")
            target = scaled if args.action == "apply" else original
            if not matching(current, target):
                if ego.get_velocity().length() >= STOP_SPEED_MPS:
                    raise RuntimeError("Ego moved before the physics update")
                physics.torque_curve = [carla.Vector2D(x=rpm, y=torque) for rpm, torque in target]
                ego.apply_physics_control(physics)
                changed = True
            current = verify_readback(world, ego, target, path, changed=changed)

        state = "NO_BACKUP"
        if original is not None:
            state = ("ORIGINAL" if matching(current, original) else
                     "SCALED_1_5" if matching(current, scaled) else "UNRECOGNIZED")
        return {"action": args.action, "ego": identity, "state": state, "changed": changed,
                "backup": str(path), "original_curve": original, "curve": current}
    finally:
        os.close(directory)


def export_comparison(paths, output):
    writer = csv.writer(output)
    writer.writerow(("trial", "frame", "sim_s", "carla_x", "carla_y", "carla_z",
                     "trajectory_target_mps", "controller_target_mps",
                     "actual_signed_mps", "throttle", "brake", "gear"))
    for label, path in zip(("baseline", "torque_1_5"), paths):
        written = 0
        with path.open() as stream:
            for line in stream:
                row = json.loads(line)
                ego = (row.get("carla") or {}).get("ego")
                if row.get("kind") != "sample" or ego is None:
                    continue
                target = row.get("trajectory_near_ego") or {}
                follower = (row.get("control") or {}).get("trajectory_follower") or {}
                command = follower.get("value") or {}
                writer.writerow((label, ego["kinematics_frame"], row["carla"]["sim_time_s"],
                                 *ego["position"], target.get("speed_mps"),
                                 command.get("target_speed_mps"), ego["signed_speed_mps"],
                                 ego["throttle"], ego["brake"], ego["gear"]))
                written += 1
        if not written:
            raise RuntimeError(f"No CARLA Ego samples in {path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("apply", "status", "restore", "compare"))
    parser.add_argument("traces", type=Path, nargs="*", help="baseline and 1.5x V4 Drive traces")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--state-dir", type=Path, default=Path("/interactive_logs/ego-torque"))
    parser.add_argument("--wait-for-settle", action="store_true",
                        help="allow the newly spawned Ego to settle before the standstill check")
    args = parser.parse_args()
    if args.wait_for_settle and args.action != "apply":
        parser.error("--wait-for-settle requires apply")
    if len(args.traces) != (2 if args.action == "compare" else 0):
        parser.error("compare requires exactly two traces, baseline first")
    try:
        if args.action == "compare":
            export_comparison(args.traces, sys.stdout)
        else:
            import carla
            print(json.dumps(run(args, carla), indent=2))
    except (RuntimeError, OSError, ValueError, KeyError, TypeError, ImportError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
