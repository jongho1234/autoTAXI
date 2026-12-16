#!/usr/bin/env python3
"""Read-only ROS state checks for the Town01 interactive mode."""

import argparse
import json
import math
import os
import time

import carla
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


def _trace_event(path, event, **fields):
    """Best-effort lifecycle evidence; never affects the wait/safety result."""
    if not path:
        return
    row = {'event': event, 'wall_time_unix': time.time(),
           'monotonic': time.monotonic(), **fields}
    try:
        with open(path, 'a', encoding='utf-8') as stream:
            stream.write(json.dumps(row) + '\n')
    except OSError:
        pass


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "mode",
        choices=("status", "wait-localization", "wait-drive-ready", "wait-autonomous", "wait-arrived"),
    )
    parser.add_argument("--timeout", type=float, default=180.0)
    parser.add_argument("--no-timeout", action="store_true", help="Observe arrival until completion or STOP")
    parser.add_argument("--ticket", type=int, help="Cancel an arrival observer superseded by STOP")
    parser.add_argument("--trace-event-file", help="Optional append-only GUI trace event file")
    args = parser.parse_args()
    if args.no_timeout and (args.mode != "wait-arrived" or args.ticket is None):
        parser.error("--no-timeout requires wait-arrived with a cancellation ticket")
    timeout = None if args.no_timeout else args.timeout

    rclpy.init()
    node = rclpy.create_node("interactive_demo_ros_check_" + str(os.getpid()))
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    latest = {}

    def save(name, message):
        latest[name] = (message, time.monotonic())

    specs = (
        ("localization", "/api/localization/initialization_state", LocalizationInitializationState, latched),
        ("route", "/api/routing/state", RouteState, latched),
        ("mode", "/api/operation_mode/state", OperationModeState, latched),
        ("trajectory", "/planning/trajectory", Trajectory, qos_profile_sensor_data),
        ("odom", "/localization/kinematic_state", Odometry, qos_profile_sensor_data),
        ("clock", "/clock", Clock, qos_profile_sensor_data),
    )
    subscriptions = [
        node.create_subscription(cls, topic, lambda msg, name=name: save(name, msg), qos)
        for name, topic, cls, qos in specs
    ]

    started_monotonic = time.monotonic()
    deadline = None if timeout is None else started_monotonic + timeout
    _trace_event(args.trace_event_file, 'arrival_observer_started',
                 timeout_sec=timeout, ticket=args.ticket)
    passed = False
    carla_sample = None
    carla_world = None
    if args.mode == "wait-arrived":
        client = carla.Client("127.0.0.1", 2000)
        client.set_timeout(3.0)
        carla_world = client.get_world()
    while deadline is None or time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if args.mode == "wait-arrived" and args.ticket is not None:
            from drive_stop_coordinator import Coordinator
            state = Coordinator('/interactive_logs').snapshot()
            arrived = 'route' in latest and latest['route'][0].state == RouteState.ARRIVED
            if state['epoch'] != args.ticket and not arrived:
                _trace_event(args.trace_event_file, 'arrival_observer_cancelled',
                             reason='STOP or new mission superseded Drive',
                             elapsed_sec=time.monotonic()-started_monotonic)
                print(json.dumps({'event': 'wait-arrived', 'result': 'CANCELLED',
                                  'reason': 'STOP or new mission superseded Drive'}), flush=True)
                node.destroy_node(); rclpy.shutdown()
                return 2
        now = time.monotonic()
        fresh_odom = "odom" in latest and now - latest["odom"][1] < 2.0
        fresh_clock = "clock" in latest and now - latest["clock"][1] < 2.0
        localized = (
            "localization" in latest
            and latest["localization"][0].state == LocalizationInitializationState.INITIALIZED
        )
        drive_ready = (
            localized
            and "route" in latest
            and latest["route"][0].state == RouteState.SET
            and "mode" in latest
            and latest["mode"][0].is_autonomous_mode_available
            and "trajectory" in latest
            and bool(latest["trajectory"][0].points)
            and fresh_odom
        )
        if args.mode == "status":
            passed = {"localization", "route", "mode", "odom", "clock"} <= latest.keys()
        elif args.mode == "wait-localization":
            passed = localized and fresh_odom and fresh_clock
        elif args.mode == "wait-drive-ready":
            passed = drive_ready
        elif args.mode == "wait-autonomous":
            passed = (
                drive_ready
                and latest["mode"][0].mode == OperationModeState.AUTONOMOUS
                and latest["mode"][0].is_autoware_control_enabled
            )
        else:
            egos = [
                actor
                for actor in carla_world.get_actors().filter("vehicle.*")
                if actor.attributes.get("role_name") == "ego_vehicle"
            ]
            if len(egos) == 1:
                velocity = egos[0].get_velocity()
                actual_speed = math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)
                transform = egos[0].get_transform()
                carla_sample = {
                    "ego_count": 1,
                    "ego_id": egos[0].id,
                    "x": transform.location.x,
                    "y": transform.location.y,
                    "speed_mps": actual_speed,
                    "frame": carla_world.get_snapshot().frame,
                }
                passed = (
                    "route" in latest
                    and latest["route"][0].state == RouteState.ARRIVED
                    and "mode" in latest
                    and latest["mode"][0].mode == OperationModeState.STOP
                    and not latest["mode"][0].is_in_transition
                    and fresh_odom
                    and actual_speed < 0.1
                )
        if passed:
            break

    now = time.monotonic()
    for name, _, _, _ in specs:
        if name not in latest:
            record = {"topic": name, "status": "MISSING"}
        else:
            msg, received = latest[name]
            record = {"topic": name, "receive_age_sec": now - received}
            if name in ("localization", "route"):
                record["state"] = msg.state
            elif name == "mode":
                record.update(
                    mode=msg.mode,
                    autoware_control=msg.is_autoware_control_enabled,
                    autonomous_available=msg.is_autonomous_mode_available,
                )
            elif name == "trajectory":
                record["points"] = len(msg.points)
            elif name == "odom":
                record.update(
                    x=msg.pose.pose.position.x,
                    y=msg.pose.pose.position.y,
                    speed_mps=msg.twist.twist.linear.x,
                )
            else:
                record.update(sec=msg.clock.sec, nanosec=msg.clock.nanosec)
        print(json.dumps(record), flush=True)
    if carla_sample is not None:
        print(json.dumps({"topic": "carla_ego", **carla_sample}), flush=True)
    _trace_event(args.trace_event_file, 'arrival_observer_finished',
                 result='PASS' if passed else 'TIMEOUT', timeout_sec=timeout,
                 elapsed_sec=time.monotonic()-started_monotonic,
                 deadline_reached=deadline is not None and time.monotonic() >= deadline)
    print(json.dumps({"event": args.mode, "result": "PASS" if passed else "FAIL"}), flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
