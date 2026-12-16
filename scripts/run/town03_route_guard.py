#!/usr/bin/env python3
"""Reject the Town03 fork that repeatedly sends Ego into a different lane.

This is a pre-drive safety gate, not a routing or control replacement. It reads
the Autoware route and CARLA state and never advances the simulator clock.
"""

import argparse
import json
import time

import carla
import rclpy
from autoware_planning_msgs.msg import LaneletRoute
from rclpy.qos import DurabilityPolicy, QoSProfile


UNVERIFIED_FORK = (2346, 11640)


def has_unverified_fork(lanelet_ids):
    """Find the branch where two live drives entered 11532, not routed 11640."""
    return any(pair == UNVERIFIED_FORK for pair in zip(lanelet_ids, lanelet_ids[1:]))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout", type=float, default=8.0)
    args = parser.parse_args()

    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(5.0)
    world = client.get_world()
    if not world.get_map().name.endswith("/Town03_Opt"):
        raise RuntimeError("Town03 route guard called on a different CARLA map")

    rclpy.init()
    node = rclpy.create_node("town03_route_guard")
    latest = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscription = node.create_subscription(
        LaneletRoute,
        "/planning/mission_planning/route",
        latest.append,
        qos,
    )
    try:
        deadline = time.monotonic() + args.timeout
        while not latest and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not latest:
            raise RuntimeError("Autoware mission route was not received")

        route = latest[-1]
        lanelet_ids = [segment.preferred_primitive.id for segment in route.segments]
        if not lanelet_ids:
            raise RuntimeError("Town03 route is empty; choose a new Goal before driving")
        ego_actors = [
            actor for actor in world.get_actors().filter("vehicle.*")
            if actor.attributes.get("role_name") == "ego_vehicle"
        ]
        if len(ego_actors) != 1:
            raise RuntimeError(f"Expected exactly one CARLA Ego, found {len(ego_actors)}")
        ego_location = ego_actors[0].get_location()
        ego_waypoint = world.get_map().get_waypoint(ego_location)
        # CARLA get_waypoint() can return either connector road at this fork,
        # so use a conservative physical region when the route starts inside it.
        starts_inside_fork = (
            bool(lanelet_ids) and lanelet_ids[0] == 11640
            and -21.0 <= ego_location.x <= -4.0
            and -31.0 <= ego_location.y <= -10.0
        )
        unsafe = has_unverified_fork(lanelet_ids) or starts_inside_fork
        record = {
            "event": "town03_route_guard",
            "result": "FAIL" if unsafe else "PASS",
            "route_lanelets": lanelet_ids,
            "ego_road_id": ego_waypoint.road_id,
            "ego_lane_id": ego_waypoint.lane_id,
            "ego_x": ego_location.x,
            "ego_y": ego_location.y,
        }
        if unsafe:
            record["reason"] = (
                "Town03 fork 2346->11640 is unverified: actual Ego repeatedly "
                "entered lanelet 11532 and stopped. Do not engage; select a "
                "start beyond this fork or a different connected route."
            )
        print(json.dumps(record), flush=True)
        return 1 if unsafe else 0
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
