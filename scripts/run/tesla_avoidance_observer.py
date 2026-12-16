#!/usr/bin/env python3
"""Read-only CARLA evidence and guarded handoff conditions for the Tesla trial."""

import argparse
import json
import math
import time

import carla
import rclpy
from autoware_adapi_v1_msgs.msg import MrmState
from autoware_perception_msgs.msg import PredictedObjects
from rclpy.qos import qos_profile_sensor_data


def bumper_gaps(ego, obstacle, heading):
    """Return front approach and fully-passed clearances along the road."""
    yaw = math.radians(heading)

    def extents(actor):
        values = [
            point.x * math.cos(yaw) + point.y * math.sin(yaw)
            for point in actor.bounding_box.get_world_vertices(actor.get_transform())
        ]
        return min(values), max(values)

    rear, front = extents(ego)
    obstacle_rear, obstacle_front = extents(obstacle)
    return obstacle_rear - front, rear - obstacle_front


def actor_match(objects, obstacle):
    position = obstacle.get_location()
    box = obstacle.bounding_box.extent
    for obj in objects:
        p = obj.kinematics.initial_pose_with_covariance.pose.position
        shape = obj.shape.dimensions
        if (
            math.hypot(p.x - position.x, p.y + position.y) < 1.0
            and abs(shape.x - 2.0 * box.x) < 0.5
            and abs(shape.y - 2.0 * box.y) < 0.5
        ):
            return bytes(obj.object_id.uuid).hex()
    return None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("phase", choices=("approach", "detect", "brake", "pass", "return", "cruise"))
    parser.add_argument("--timeout", type=float, default=100.0)
    args = parser.parse_args()
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(4.0)
    world = client.get_world()
    road_map = world.get_map()
    rclpy.init()
    node = rclpy.create_node("tesla_avoidance_trial_observer")
    observations = {}

    def observe_objects(message):
        stamp = message.header.stamp
        observations["objects"] = (stamp.sec + stamp.nanosec / 1e9, message.objects)

    def observe_mrm(message):
        observations["mrm"] = message.state

    node.create_subscription(
        PredictedObjects, "/perception/object_recognition/objects",
        observe_objects, qos_profile_sensor_data,
    )
    node.create_subscription(
        MrmState, "/system/fail_safe/mrm_state", observe_mrm, qos_profile_sensor_data,
    )
    end = time.monotonic() + args.timeout
    target_since = None
    left_seen = False
    detected = None
    try:
        while time.monotonic() < end:
            for _ in range(8):
                rclpy.spin_once(node, timeout_sec=0)
            snapshot = world.wait_for_tick(3.0)
            sim = snapshot.timestamp.elapsed_seconds
            actors = world.get_actors()
            cars = actors.filter("vehicle.*")
            ego = next((a for a in cars if a.attributes.get("role_name") == "ego_vehicle"), None)
            if ego is None:
                continue
            others = [actor for actor in cars if actor.id != ego.id]
            targets = [
                actor for actor in others if actor.type_id == "vehicle.tesla.model3"
                and math.hypot(actor.get_location().x - 247.789, actor.get_location().y + 87.152) < 1.0
            ]
            if len(others) != len(targets) or list(actors.filter("walker.pedestrian.*")):
                raise RuntimeError("Unexpected vehicle or pedestrian")
            if observations.get("mrm", MrmState.NORMAL) != MrmState.NORMAL:
                raise RuntimeError("MRM active")
            location = ego.get_location()
            lane = road_map.get_waypoint(location)
            speed = ego.get_velocity().length()
            control = ego.get_control()
            if speed > 62.0 / 3.6:
                raise RuntimeError("Actual speed exceeded trial watchdog")
            approach, passed, object_id = None, None, None
            if targets:
                tesla = targets[0]
                if tesla.get_velocity().length() >= .05:
                    raise RuntimeError("Tesla fixture is moving")
                heading = road_map.get_waypoint(tesla.get_location()).transform.rotation.yaw
                approach, passed = bumper_gaps(ego, tesla, heading)
                stamp, objects = observations.get("objects", (0.0, []))
                if -.05 <= sim - stamp <= .35:
                    object_id = actor_match(objects, tesla)
            print(json.dumps(dict(event="sample", phase=args.phase, sim=sim, x=location.x,
                                  y=-location.y, road=lane.road_id, lane=lane.lane_id,
                                  speed_mps=speed, approach_m=approach, rear_clearance_m=passed,
                                  object_id=object_id, throttle=control.throttle, brake=control.brake)),
                  flush=True)
            if args.phase == "approach" and speed >= 60 / 3.6:
                break
            if args.phase == "detect" and approach is not None:
                if approach < 55 and object_id is None:
                    raise RuntimeError("Detection not confirmed within measured stopping reserve")
                if object_id is not None:
                    break
            if args.phase == "brake" and approach is not None:
                if object_id and detected is None:
                    detected = sim
                    print(json.dumps(dict(event="tesla_confirmed", sim=sim, speed_mps=speed,
                                          approach_m=approach, object_id=object_id)), flush=True)
                if approach <= 65 or (object_id is not None and speed >= 60 / 3.6):
                    break
            if args.phase == "pass":
                if lane.road_id == 65 and lane.lane_id == 2:
                    left_seen = True
                if passed is not None and passed >= 8 and left_seen and lane.lane_id == 2:
                    break
            if args.phase == "return" and lane.road_id == 65 and lane.lane_id == 3:
                if passed is not None and passed >= 8:
                    # The center must be well inside the original lane.
                    if location.distance(lane.transform.location) < .65:
                        target_since = sim if target_since is None else target_since
                        if sim - target_since >= .5:
                            break
                    else:
                        target_since = None
            if args.phase == "cruise":
                if 58 / 3.6 <= speed <= 62 / 3.6:
                    target_since = sim if target_since is None else target_since
                    if sim - target_since >= 3:
                        break
                else:
                    target_since = None
        else:
            raise RuntimeError(f"Timed out in phase {args.phase}")
        print(json.dumps(dict(event="phase_complete", phase=args.phase, sim=sim,
                              speed_mps=speed, approach_m=approach, rear_clearance_m=passed,
                              object_id=object_id, road=lane.road_id, lane=lane.lane_id)), flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
