#!/usr/bin/env python3
"""Read-only ROS readiness/status checks for the normal baseline demo."""

import argparse
import json
import time

import rclpy
from autoware_adapi_v1_msgs.msg import (
    LocalizationInitializationState,
    OperationModeState,
    RouteState,
)
from autoware_planning_msgs.msg import Trajectory
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock


def compact(name, message):
    if name == "localization":
        return {"state": message.state}
    if name == "route":
        return {"state": message.state}
    if name == "mode":
        return {
            "mode": message.mode,
            "autoware_control": message.is_autoware_control_enabled,
            "autonomous_available": message.is_autonomous_mode_available,
        }
    if name == "odom":
        return {
            "x": message.pose.pose.position.x,
            "y": message.pose.pose.position.y,
            "speed_mps": message.twist.twist.linear.x,
        }
    if name == "trajectory":
        return {"points": len(message.points)}
    if name == "clock":
        return {"sec": message.clock.sec, "nanosec": message.clock.nanosec}
    return {}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=("status", "wait-localization", "wait-drive-ready"))
    parser.add_argument("--timeout", type=float, default=180.0)
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node("baseline_demo_ros_check")
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    latest = {}
    subscriptions = []

    def callback(name, message):
        latest[name] = (message, time.monotonic())

    specifications = [
        (
            "localization",
            "/api/localization/initialization_state",
            LocalizationInitializationState,
            latched,
        ),
        ("mode", "/api/operation_mode/state", OperationModeState, latched),
        ("route", "/api/routing/state", RouteState, latched),
        ("odom", "/localization/kinematic_state", Odometry, qos_profile_sensor_data),
        ("trajectory", "/planning/trajectory", Trajectory, qos_profile_sensor_data),
        ("clock", "/clock", Clock, qos_profile_sensor_data),
    ]
    for name, topic, message_type, qos in specifications:
        subscriptions.append(
            node.create_subscription(
                message_type,
                topic,
                lambda message, name=name: callback(name, message),
                qos,
            )
        )

    deadline = time.monotonic() + args.timeout
    result = False
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        now = time.monotonic()
        if args.mode == "status":
            if {"localization", "mode", "route", "odom", "clock"} <= latest.keys():
                result = True
                break
        elif args.mode == "wait-localization":
            result = (
                "localization" in latest
                and latest["localization"][0].state
                == LocalizationInitializationState.INITIALIZED
                and "odom" in latest
                and now - latest["odom"][1] < 2.0
                and "clock" in latest
                and now - latest["clock"][1] < 2.0
            )
            if result:
                break
        else:
            result = (
                "localization" in latest
                and latest["localization"][0].state
                == LocalizationInitializationState.INITIALIZED
                and "route" in latest
                and latest["route"][0].state == RouteState.SET
                and "mode" in latest
                and latest["mode"][0].is_autonomous_mode_available
                and "trajectory" in latest
                and bool(latest["trajectory"][0].points)
                and "odom" in latest
                and now - latest["odom"][1] < 2.0
            )
            if result:
                break

    now = time.monotonic()
    for name, _, _, _ in specifications:
        if name in latest:
            message, received = latest[name]
            print(
                json.dumps(
                    {
                        "topic": name,
                        **compact(name, message),
                        "receive_age_sec": now - received,
                    }
                ),
                flush=True,
            )
        else:
            print(json.dumps({"topic": name, "status": "MISSING"}), flush=True)
    print(
        json.dumps(
            {"event": args.mode, "result": "PASS" if result else "FAIL"}
        ),
        flush=True,
    )
    node.destroy_node()
    rclpy.shutdown()
    return 0 if result else 1


if __name__ == "__main__":
    raise SystemExit(main())
