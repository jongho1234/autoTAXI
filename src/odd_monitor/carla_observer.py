"""Passive CARLA observer. No tick, actor mutation, weather setting, or control.

Blocking RPC calls are isolated from the ROS watchdog in a daemon thread. A stuck
observer becomes stale; it must never keep the policy loop from requesting STOP.
"""
from __future__ import annotations

import math
import queue
import threading
import time


def sample_world(world, carla_map, role: str, carla_module) -> dict:
    snapshot = world.get_snapshot()
    actors = world.get_actors()
    egos = [a for a in actors.filter("vehicle.*") if a.attributes.get("role_name") == role]
    if len(egos) != 1 or snapshot.frame == 0:
        raise RuntimeError(f"Need advancing world and one Ego; frame={snapshot.frame}, egos={len(egos)}")
    ego = egos[0]
    actor_snapshot = snapshot.find(ego.id)
    if actor_snapshot is None or not ego.is_alive:
        raise RuntimeError("Ego missing from current snapshot")
    transform = actor_snapshot.get_transform()
    location = transform.location
    velocity = actor_snapshot.get_velocity()
    # Do NOT project an off-road vehicle to the nearest valid lane.
    waypoint = carla_map.get_waypoint(location, project_to_road=False,
                                      lane_type=carla_module.LaneType.Driving)
    lateral, heading = 0.0, 0.0
    if waypoint is not None:
        lane_tf = waypoint.transform
        yaw = math.radians(lane_tf.rotation.yaw)
        lateral = -(location.x-lane_tf.location.x)*math.sin(yaw) + (location.y-lane_tf.location.y)*math.cos(yaw)
        heading = (transform.rotation.yaw-lane_tf.rotation.yaw+180.0) % 360.0 - 180.0
    weather = world.get_weather()
    settings = world.get_settings()
    # Accessing unset fixed_delta_seconds in asynchronous mode can raise an error.
    # Never read fixed_delta_seconds unless synchronous mode is enabled.
    fixed_delta = settings.fixed_delta_seconds if settings.synchronous_mode else 0.0
    return dict(world_id=world.id, ego_id=ego.id, ego_count=len(egos), frame=snapshot.frame,
                sim_time=snapshot.timestamp.elapsed_seconds, map_name=carla_map.name,
                x=location.x, y=location.y,
                speed_mps=math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2),
                on_driving_lane=waypoint is not None,
                road_id=waypoint.road_id if waypoint is not None else -1,
                lane_id=waypoint.lane_id if waypoint is not None else 0,
                is_junction=waypoint.is_junction if waypoint is not None else False,
                lateral_error_m=lateral, heading_error_deg=heading,
                sun_altitude_deg=weather.sun_altitude_angle, cloudiness=weather.cloudiness,
                precipitation=weather.precipitation, wetness=weather.wetness,
                fog_density=weather.fog_density,
                other_vehicles=len(list(actors.filter("vehicle.*")))-len(egos),
                walkers=len(list(actors.filter("walker.pedestrian.*"))),
                synchronous_mode=settings.synchronous_mode, fixed_delta_seconds=fixed_delta)


class CarlaObserver(threading.Thread):
    def __init__(self, config: dict):
        super().__init__(name="odd_passive_carla_observer", daemon=True)
        self.config = config
        self.samples: queue.Queue = queue.Queue(maxsize=1)
        self.shutdown_event = threading.Event()

    def run(self):
        import carla  # Imported only at runtime; core/test suite do not require it.
        client, cached_id, carla_map = None, None, None
        while not self.shutdown_event.is_set():
            started = time.monotonic()
            try:
                if client is None:
                    client = carla.Client(self.config["host"], self.config["port"])
                    client.set_timeout(self.config["rpc_timeout_s"])
                world = client.get_world()
                if world.id != cached_id:
                    carla_map = world.get_map()
                    cached_id = world.id
                    world.wait_for_tick(self.config["rpc_timeout_s"]) # passive wait only
                record = sample_world(world, carla_map, self.config["ego_role"], carla)
            except Exception as exc:
                record = {"error": f"{type(exc).__name__}: {exc}"}
                client, cached_id = None, None
            # Age is measured from beginning of sampling, not after slow RPCs.
            try:
                self.samples.get_nowait()
            except queue.Empty:
                pass
            self.samples.put_nowait((record, started))
            self.shutdown_event.wait(max(0.0, self.config["poll_period_s"] - (time.monotonic()-started)))
