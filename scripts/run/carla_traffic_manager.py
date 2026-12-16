#!/usr/bin/env python3
"""Own one CARLA Traffic Manager and configure interactive scenario vehicles."""

import argparse
import json
import os
from pathlib import Path
import signal
import time

import carla


def emit(event, **fields):
    print(json.dumps({"event": event, "time": time.time(), **fields}), flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--command-file", type=Path, required=True)
    parser.add_argument("--leading-distance", type=float, default=3.0)
    args = parser.parse_args()

    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(5.0)
    world = client.get_world()
    traffic_manager = client.get_trafficmanager(args.port)
    traffic_manager.set_random_device_seed(42)
    traffic_manager.set_global_distance_to_leading_vehicle(args.leading_distance)
    args.command_file.parent.mkdir(parents=True, exist_ok=True)
    args.command_file.unlink(missing_ok=True)
    args.command_file.touch()
    offset = 0
    current_world_id = None
    running = True

    def stop(_signum, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    emit("traffic_manager_ready", result="PASS", port=args.port,
         leading_distance_m=args.leading_distance)
    # The Autoware bridge is the sole synchronous world tick owner. CARLA
    # 0.9.15's TM stalls when its synchronous barrier is owned by another
    # process, so TM consumes those world frames asynchronously.
    traffic_manager.set_synchronous_mode(False)
    emit("traffic_manager_mode", synchronous_mode=False,
         world_tick_owner="Autoware CARLA bridge")

    while running:
        try:
            world = client.get_world()
            if world.id != current_world_id:
                current_world_id = world.id
                emit("traffic_manager_world", world_id=world.id, map=world.get_map().name)

            with args.command_file.open(encoding="utf-8") as stream:
                stream.seek(offset)
                lines = stream.readlines()
                offset = stream.tell()
            for line in lines:
                command = json.loads(line)
                actor = world.get_actor(int(command["actor_id"]))
                if actor is None:
                    emit("traffic_manager_config_failed", reason="actor_missing", **command)
                    continue
                traffic_manager.set_desired_speed(actor, float(command["speed_kmh"]))
                traffic_manager.distance_to_leading_vehicle(
                    actor, float(command.get("leading_distance_m", args.leading_distance))
                )
                traffic_manager.auto_lane_change(actor, True)
                traffic_manager.ignore_lights_percentage(actor, 0.0)
                traffic_manager.ignore_signs_percentage(actor, 0.0)
                if command.get("activate_autopilot") is True:
                    actor.apply_control(carla.VehicleControl())
                    actor.set_autopilot(True, args.port)
                emit("traffic_manager_vehicle_configured", result="PASS", **command)
        except Exception as error:
            emit("traffic_manager_error", error=repr(error))
        time.sleep(0.1)

    try:
        traffic_manager.set_synchronous_mode(False)
    except RuntimeError:
        pass
    emit("traffic_manager_stopped", result="PASS")


if __name__ == "__main__":
    main()
