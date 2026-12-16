#!/usr/bin/env python3
"""Read-only ROS graph/topic audit for the opt-in front-vehicle adapter.

This node creates subscriptions only. It never publishes, calls services, or
changes operation mode, Route, Planner settings, or vehicle controls.
Run inside the Autoware container after sourcing ROS and Autoware setup.
"""
import argparse
from datetime import datetime, timezone
import json
import os
import time
import uuid


def _enum_name(value):
    return getattr(value, "name", str(value))


def _stamp_seconds(stamp):
    if stamp is None or not hasattr(stamp, "sec") or not hasattr(stamp, "nanosec"):
        return None
    return int(stamp.sec) + int(stamp.nanosec) * 1e-9


def source_stamp(message):
    """Return the message's own timestamp and field path, without guessing."""
    for path in (("header", "stamp"), ("path", "header", "stamp"), ("stamp",)):
        value = message
        try:
            for part in path:
                value = getattr(value, part)
        except AttributeError:
            continue
        seconds = _stamp_seconds(value)
        if seconds is not None:
            return {"field": ".".join(path), "seconds": seconds}
    return None


def _qos_dict(qos):
    return {
        "history": _enum_name(qos.history),
        "depth": int(qos.depth),
        "reliability": _enum_name(qos.reliability),
        "durability": _enum_name(qos.durability),
        "liveliness": _enum_name(qos.liveliness),
        "deadline_ns": int(qos.deadline.nanoseconds),
        "lifespan_ns": int(qos.lifespan.nanoseconds),
    }


def _message_summary(message):
    summary = {}
    for field, label in (("objects", "object_count"),
                         ("traffic_light_groups", "traffic_light_count"),
                         ("factors", "planning_factor_count"),
                         ("points", "path_point_count"),
                         ("statuses", "rtc_status_count"),
                         ("segments", "route_segment_count")):
        value = getattr(message, field, None)
        if value is not None:
            summary[label] = len(value)
    route_uuid = getattr(message, "uuid", None)
    if route_uuid is not None and hasattr(route_uuid, "uuid"):
        summary["route_uuid"] = bytes(route_uuid.uuid).hex()
    goal = getattr(message, "goal_pose", None)
    pose = getattr(goal, "pose", goal)
    position = getattr(pose, "position", None)
    if position is not None:
        summary["goal_position"] = {
            "x": float(position.x), "y": float(position.y), "z": float(position.z)}
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=12.0)
    parser.add_argument("--output", help="optional JSON output path outside the source tree")
    parser.add_argument("--clock-stale-after", type=float, default=1.0)
    args = parser.parse_args()
    if args.duration <= 0 or args.clock_stale_after <= 0:
        parser.error("duration and clock-stale-after must be positive")

    import rclpy
    from rclpy.clock import ClockType
    from rclpy.parameter import Parameter
    from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                           HistoryPolicy, qos_profile_sensor_data,
                           qos_check_compatible)
    from rosgraph_msgs.msg import Clock as ClockMsg
    from autoware_planning_msgs.msg import LaneletRoute, Path as AutowarePath
    from autoware_internal_planning_msgs.msg import PathWithLaneId, PlanningFactorArray
    from autoware_perception_msgs.msg import PredictedObjects, TrafficLightGroupArray
    from autoware_planning_validator.msg import PlanningValidatorStatus
    from tier4_rtc_msgs.msg import CooperateStatusArray

    route_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL)
    specs = [
        ("route", "/planning/mission_planning/route", LaneletRoute, route_qos),
        ("objects", "/perception/object_recognition/objects", PredictedObjects,
         qos_profile_sensor_data),
        ("signals", "/perception/traffic_light_recognition/traffic_signals",
         TrafficLightGroupArray, qos_profile_sensor_data),
        ("traffic_factor", "/planning/planning_factors/traffic_light",
         PlanningFactorArray, qos_profile_sensor_data),
        ("stop_factor", "/planning/planning_factors/stop_line",
         PlanningFactorArray, qos_profile_sensor_data),
        ("behavior_path", "/planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id",
         PathWithLaneId, qos_profile_sensor_data),
        ("candidate_left", "/planning/path_candidate/lane_change_left",
         AutowarePath, qos_profile_sensor_data),
        ("candidate_right", "/planning/path_candidate/lane_change_right",
         AutowarePath, qos_profile_sensor_data),
        ("rtc_left", "/planning/cooperate_status/lane_change_left",
         CooperateStatusArray, qos_profile_sensor_data),
        ("rtc_right", "/planning/cooperate_status/lane_change_right",
         CooperateStatusArray, qos_profile_sensor_data),
        ("validator", "/planning/planning_validator/validation_status",
         PlanningValidatorStatus, qos_profile_sensor_data),
    ]

    rclpy.init(args=None)
    node = rclpy.create_node(
        "front_vehicle_topic_audit_" + uuid.uuid4().hex[:8],
        parameter_overrides=[Parameter("use_sim_time", value=True)])
    start_steady = time.monotonic()
    clock_state = {"seconds": None, "received_steady": None, "count": 0}

    def on_clock(msg):
        clock_state["seconds"] = _stamp_seconds(msg.clock)
        clock_state["received_steady"] = time.monotonic()
        clock_state["count"] += 1

    clock_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=10,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE)
    subscriptions = [node.create_subscription(ClockMsg, "/clock", on_clock, clock_qos)]
    rows = {}
    for key, topic, msg_type, requested_qos in specs:
        row = {
            "topic": topic,
            "expected_type": (
                msg_type.__module__.split(".msg.", 1)[0]
                + "/msg/" + msg_type.__name__),
            "requested_subscription_qos": _qos_dict(requested_qos),
            "publishers": [],
            "received_count": 0,
            "last_message": None,
        }
        rows[key] = row

        def callback(message, row=row):
            now_steady = time.monotonic()
            stamp = source_stamp(message)
            sim_now = clock_state["seconds"]
            row["received_count"] += 1
            row["last_message"] = {
                "receipt_wall_utc": datetime.now(timezone.utc).isoformat(),
                "receipt_monotonic_s": now_steady,
                "receipt_ros_sim_s": sim_now,
                "source_stamp": stamp,
                "source_minus_sim_clock_s": (
                    stamp["seconds"] - sim_now
                    if stamp is not None and sim_now is not None else None),
                "frame_id": getattr(getattr(message, "header", None), "frame_id", None),
                "summary": _message_summary(message),
            }

        subscriptions.append(node.create_subscription(msg_type, topic, callback, requested_qos))

    try:
        while rclpy.ok() and time.monotonic() - start_steady < args.duration:
            rclpy.spin_once(node, timeout_sec=0.1)
            for row in rows.values():
                publishers = node.get_publishers_info_by_topic(row["topic"])
                observed = []
                for endpoint in publishers:
                    offered = endpoint.qos_profile
                    compatibility, reason = qos_check_compatible(
                        offered, next(q for k, t, _, q in specs if t == row["topic"]))
                    observed.append({
                        "node": endpoint.node_name,
                        "namespace": endpoint.node_namespace,
                        "type": endpoint.topic_type,
                        "type_matches_expected": endpoint.topic_type == row["expected_type"],
                        "offered_qos": _qos_dict(offered),
                        "subscription_compatibility": _enum_name(compatibility),
                        "compatibility_reason": reason,
                    })
                row["publishers"] = observed
    finally:
        rclpy.shutdown()

    now_steady = time.monotonic()
    clock_age = (now_steady - clock_state["received_steady"]
                 if clock_state["received_steady"] is not None else None)
    result = {
        "created_at_utc": datetime.now(timezone.utc).isoformat(),
        "duration_s": round(now_steady - start_steady, 3),
        "ros_domain_id": os.environ.get("ROS_DOMAIN_ID", "0(default)"),
        "rmw_implementation": os.environ.get("RMW_IMPLEMENTATION", "default"),
        "clock": {
            "topic": "/clock", "received_count": clock_state["count"],
            "last_sim_time_s": clock_state["seconds"],
            "last_receipt_age_steady_s": clock_age,
            "fresh": clock_age is not None and clock_age <= args.clock_stale_after,
        },
        "topics": rows,
        "read_only_contract": {
            "publishers_created": 0, "service_clients_created": 0,
            "mode_route_planner_or_vehicle_commands_sent": 0,
        },
    }
    for row in rows.values():
        last = row["last_message"]
        row["last_receipt_age_steady_s"] = (
            round(now_steady - last["receipt_monotonic_s"], 6) if last else None)
        if not row["publishers"]:
            row["status"] = "NO_PUBLISHER"
        elif any(not endpoint["type_matches_expected"] for endpoint in row["publishers"]):
            row["status"] = "TYPE_MISMATCH"
        elif any("ERROR" in endpoint["subscription_compatibility"]
                 for endpoint in row["publishers"]):
            row["status"] = "QOS_INCOMPATIBLE"
        elif row["received_count"] == 0:
            row["status"] = "DISCOVERED_NO_SAMPLE"
        else:
            row["status"] = "RECEIVED"
    rendered = json.dumps(result, indent=2, sort_keys=True)
    print(rendered)
    if args.output:
        with open(args.output, "w", encoding="utf-8") as stream:
            stream.write(rendered + "\n")


if __name__ == "__main__":
    main()
