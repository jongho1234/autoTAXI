#!/usr/bin/env python3
"""Simulation-only ODD monitor for the existing CARLA/Autoware Docker runtime.

Observe-only by default. --enforce-stop requests the existing Autoware STOP API;
this is NOT an independent emergency controller or a proven minimal-risk maneuver.
"""
from __future__ import annotations

import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import queue
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from odd_monitor.policy import ODDPolicy, finite
from carla_runtime_profile import camera_required
from odd_monitor.carla_observer import CarlaObserver

TOPICS = {
    "clock": ("/clock", "rosgraph_msgs/msg/Clock"),
    "camera": ("/sensing/camera/CAM_FRONT/image_raw", "sensor_msgs/msg/Image"),
    "lidar": ("/sensing/lidar/top/pointcloud_before_sync", "sensor_msgs/msg/PointCloud2"),
    "gnss": ("/sensing/gnss/pose_with_covariance", "geometry_msgs/msg/PoseWithCovarianceStamped"),
    "imu": ("/sensing/imu/tamagawa/imu_raw", "sensor_msgs/msg/Imu"),
    "odom": ("/localization/kinematic_state", "nav_msgs/msg/Odometry"),
    "velocity": ("/vehicle/status/velocity_status", "autoware_vehicle_msgs/msg/VelocityReport"),
    "trajectory": ("/planning/trajectory", "autoware_planning_msgs/msg/Trajectory"),
}
STATUS_TOPIC = "/project/odd/status"
STOP_API = "/api/operation_mode/change_to_stop"


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def payload_valid(name, msg):
    if name in ("camera", "lidar"):
        return bool(msg.data) and msg.width > 0 and msg.height > 0
    if name == "trajectory":
        return bool(msg.points) and all(finite(p.longitudinal_velocity_mps) for p in msg.points)
    if name == "velocity":
        return finite(msg.longitudinal_velocity) and finite(msg.lateral_velocity)
    if name in ("gnss", "odom"):
        pose = msg.pose.pose
        q = pose.orientation
        return all(finite(v) for v in (pose.position.x, pose.position.y, pose.position.z,
                   q.x, q.y, q.z, q.w, *msg.pose.covariance)) and (name == "gnss" or sum(v*v for v in (q.x,q.y,q.z,q.w)) > 0.5)
    if name == "imu":
        return all(finite(v) for v in (msg.angular_velocity.x, msg.angular_velocity.y,
                   msg.angular_velocity.z, msg.linear_acceleration.x,
                   msg.linear_acceleration.y, msg.linear_acceleration.z))
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "config/odd.yaml")
    parser.add_argument("--profile", choices=("short", "corner"), default="short")
    parser.add_argument("--enforce-stop", action="store_true", help="SIMULATION ONLY: allow Autoware STOP requests")
    parser.add_argument("--check", action="store_true", help="Read-only readiness probe, exit after NORMAL")
    parser.add_argument("--timeout", type=float, default=30.0)
    args = parser.parse_args()
    if not finite(args.timeout) or args.timeout <= 0 or (args.check and args.enforce_stop):
        parser.error("Use a positive timeout; --check cannot enforce STOP")
    try:
        import yaml
        import carla  # Fail before starting ROS if the observer dependency is missing.
        import rclpy
        from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
        from rosidl_runtime_py.utilities import get_message
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from autoware_adapi_v1_msgs.msg import OperationModeState, LocalizationInitializationState
        from autoware_adapi_v1_msgs.srv import ChangeOperationMode
    except ImportError as exc:
        raise SystemExit(f"Run inside the existing sourced Autoware container. Missing dependency: {exc}")
    config = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    policy = ODDPolicy(config, args.profile, time.monotonic(), camera_required=camera_required())
    health = policy.config["health"]
    # One publisher per ROS domain per container. The baseline gate also checks
    # publisher count, covering accidental duplicates in OTHER containers.
    lock_path = Path("/tmp") / ("self_driving_odd_" + str(int(os.environ.get("ROS_DOMAIN_ID", "0"))) + ".lock")
    lock = lock_path.open("a")
    if not args.check:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit("An ODD monitor is already running in this container/domain")
    rclpy.init()
    node = rclpy.create_node("project_odd_check" if args.check else "project_odd_monitor")
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = None if args.check else node.create_publisher(String, STATUS_TOPIC, 10)
    stop_client = node.create_client(ChangeOperationMode, STOP_API) if args.enforce_stop else None
    observer = CarlaObserver(policy.config["carla"])
    subscriptions = []
    session_id = str(uuid.uuid4())
    pending, requested_at, last_attempt, acknowledgement = None, 0.0, -math.inf, None
    sequence = 0

    def emit(record):
        print(json.dumps(record, ensure_ascii=False, allow_nan=False), flush=True)

    def receive(name, msg):
        now = time.monotonic()
        try:
            stamp = msg.clock if name == "clock" else msg.header.stamp
            t = seconds(stamp)
            policy.feed(name, t, now, ros_stamp=None if name == "clock" else t,
                        valid=payload_valid(name, msg))
        except (AttributeError, ValueError, TypeError) as exc:
            old = policy.streams.get(name)
            policy.feed(name, old.token if old else 0.0, now, valid=False, detail=str(exc))

    for name, (topic, typename) in TOPICS.items():
        if name == "camera" and not camera_required():
            continue
        subscriptions.append(node.create_subscription(get_message(typename), topic,
                              lambda msg, name=name: receive(name, msg), qos_profile_sensor_data))

    def mode_callback(msg):
        if msg.mode == OperationModeState.UNKNOWN:
            policy.mode = None
        else:
            policy.mode = dict(autonomous=msg.mode == OperationModeState.AUTONOMOUS,
                               stopped=msg.mode == OperationModeState.STOP,
                               transition=msg.is_in_transition,
                               control_enabled=msg.is_autoware_control_enabled)
    subscriptions.append(node.create_subscription(OperationModeState, "/api/operation_mode/state", mode_callback, latched))
    subscriptions.append(node.create_subscription(LocalizationInitializationState,
        "/api/localization/initialization_state",
        lambda msg: setattr(policy, "localized", msg.state == LocalizationInitializationState.INITIALIZED), latched))

    def reset_callback(request, response):
        nonlocal acknowledgement
        response.success, response.message = policy.reset(time.monotonic())
        if response.success:
            acknowledgement = None
        emit(dict(event="odd_reset", success=response.success, message=response.message))
        return response
    reset_service = None if args.check else node.create_service(Trigger, "/project/odd/reset", reset_callback)
    emit(dict(event="odd_start", session_id=session_id, profile=args.profile,
              policy_id=policy.config["policy_id"], config_sha256=policy.config_hash,
              stop_actuation_enabled=args.enforce_stop, readiness_check=args.check,
              provenance="origin/de_branch@710286f (selective integration)", target="simulation_only"))
    observer.start()
    start = time.monotonic()
    last_publish = -math.inf
    result = 0
    try:
        while rclpy.ok():
            # Deliberately a wall-time loop, not a use_sim_time-dependent timer.
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            try:
                sample, sampled_at = observer.samples.get_nowait()
                policy.set_world(sample, sampled_at)
            except queue.Empty:
                pass
            if now-last_publish < health["status_period_wall_s"]:
                continue
            last_publish = now
            status = policy.evaluate(now)
            if pending is not None:
                if pending.done():
                    try:
                        response = pending.result()
                        acknowledgement = bool(response and response.status.success)
                        emit(dict(event="odd_stop_response", success=acknowledgement, response=str(response)))
                    except Exception as exc:
                        acknowledgement = False
                        emit(dict(event="odd_stop_response", success=False, error=str(exc)))
                    pending = None
                elif now-requested_at >= health["service_timeout_wall_s"]:
                    pending.cancel()
                    stop_client.remove_pending_request(pending)
                    pending = None
                    acknowledgement = False
                    emit(dict(event="odd_stop_timeout", result="NOT_CONFIRMED"))
            if stop_client and status["stop_required"] and not status["stop_confirmed"] and pending is None and now-last_attempt >= health["stop_retry_wall_s"]:
                last_attempt = now
                if stop_client.service_is_ready():
                    try:
                        pending = stop_client.call_async(ChangeOperationMode.Request())
                        requested_at = now
                        emit(dict(event="odd_stop_request", reasons=status["latched_reasons"]))
                    except Exception as exc:
                        acknowledgement = False
                        pending = None
                        emit(dict(event="odd_stop_send_failed", error=str(exc), result="STOP_NOT_CONFIRMED"))
                else:
                    acknowledgement = False
                    emit(dict(event="odd_stop_service_unavailable", result="STOP_NOT_CONFIRMED"))
            sequence += 1
            status.update(event="odd_status", session_id=session_id, sequence=sequence, elapsed_wall_s=now-start,
                          stop_actuation_enabled=args.enforce_stop, stop_service_ack=acknowledgement)
            if publisher:
                publisher.publish(String(data=json.dumps(status, allow_nan=False)))
            emit(status)
            if args.check and status["admission_allowed"]:
                emit(dict(event="odd_check", result="PASS", note="Current checked conditions only; not route-safety proof"))
                break
            if args.check and now-start >= args.timeout:
                emit(dict(event="odd_check", result="FAIL", reasons=status["reasons"]))
                result = 1
                break
    except KeyboardInterrupt:
        emit(dict(event="odd_monitor_exit", reason="operator_interrupt",
                  warning="Monitor termination does not itself stop a vehicle. Keep baseline --require-odd enabled."))
    finally:
        observer.shutdown_event.set()
        observer.join(timeout=1.5)
        node.destroy_node()
        rclpy.shutdown()
        lock.close()
    return result


if __name__ == "__main__":
    raise SystemExit(main())
