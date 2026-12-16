#!/usr/bin/env python3
"""Safe state transitions for persistent RViz Interactive Driving.

The CARLA bridge remains the sole tick owner and vehicle control publisher.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import time

import carla
import rclpy
from autoware_adapi_v1_msgs.msg import (
    LocalizationInitializationState,
    OperationModeState,
    RouteState,
)
from autoware_adapi_v1_msgs.srv import (
    ChangeOperationMode,
    ClearRoute,
    InitializeLocalization,
)
from autoware_vehicle_msgs.msg import VelocityReport
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Imu, PointCloud2

from interactive_pose_manager import LaneletIndex
from mode_command import GuardedClient
from drive_stop_coordinator import Coordinator


def stamp_seconds(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) / 1e9


def quaternion_yaw(orientation) -> float:
    return math.atan2(
        2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
        1.0 - 2.0 * (orientation.y**2 + orientation.z**2),
    )


def angle_error(a: float, b: float) -> float:
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


class ResetCoordinator:
    def __init__(self, args):
        self.args = args
        self.node = rclpy.create_node("interactive_persistent_reset")
        self.latest = {}
        self.progress = {}
        self.stream_records = {}
        self.created_at = time.monotonic()
        self.client = carla.Client("127.0.0.1", 2000)
        self.client.set_timeout(3.0)
        self.world = self.client.get_world()
        self.lanelets = LaneletIndex(args.lanelet_map) if args.lanelet_map else None
        self.latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        specs = (
            ("localization", "/api/localization/initialization_state", LocalizationInitializationState, self.latched),
            ("route", "/api/routing/state", RouteState, self.latched),
            ("mode", "/api/operation_mode/state", OperationModeState, self.latched),
            ("odom", "/localization/kinematic_state", Odometry, qos_profile_sensor_data),
            ("clock", "/clock", Clock, qos_profile_sensor_data),
            ("camera", "/sensing/camera/CAM_FRONT/image_raw", Image, qos_profile_sensor_data),
            ("lidar", "/sensing/lidar/top/pointcloud_before_sync", PointCloud2, qos_profile_sensor_data),
            ("gnss", "/sensing/gnss/pose_with_covariance", PoseWithCovarianceStamped, qos_profile_sensor_data),
            ("imu", "/sensing/imu/tamagawa/imu_raw", Imu, qos_profile_sensor_data),
            ("velocity", "/vehicle/status/velocity_status", VelocityReport, qos_profile_sensor_data),
        )
        if args.require_post_initialize_odom:
            specs += (("ground_truth", "/localization/pose_estimator/pose_with_covariance",
                       PoseWithCovarianceStamped, qos_profile_sensor_data),)
        self.subscriptions = [
            self.node.create_subscription(cls, topic, lambda msg, key=key: self.save(key, msg), qos)
            for key, topic, cls, qos in specs
        ]

    def emit(self, event, **fields):
        print(json.dumps({"event": event, "wall_time": time.time(), **fields}), flush=True)

    def save(self, key, msg):
        now = time.monotonic()
        if key == "clock":
            token = stamp_seconds(msg.clock)
        elif hasattr(msg, "header"):
            token = stamp_seconds(msg.header.stamp)
        else:
            token = now
        if key in {"clock", "camera", "lidar", "gnss", "imu", "velocity"}:
            record = self.stream_records.setdefault(key, dict(count=0, first=now, stamps=set(), nonempty=0))
            record["count"] += 1
            record["stamps"].add(token)
            record["nonempty"] += int(len(msg.data) > 0) if hasattr(msg, "data") else 1
        previous = self.latest.get(key)
        self.latest[key] = (msg, now, token)
        if previous is None or token > previous[2]:
            self.progress[key] = now

    def spin_until(self, predicate, timeout, description):
        began = time.monotonic()
        deadline = began + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if predicate():
                self.emit("wait_completed", stage=description, elapsed_s=time.monotonic()-began)
                return
        raise RuntimeError(f"Timeout waiting for {description}")

    def call(self, srv_type, name, request, timeout=20.0):
        client = self.node.create_client(srv_type, name)
        if srv_type is ChangeOperationMode:
            if name!='/api/operation_mode/change_to_stop':raise RuntimeError('reset may only request STOP')
            client=GuardedClient(client,Coordinator('/interactive_logs'),'stop')
        began = time.monotonic()
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"Service unavailable: {name}")
        self.emit("service_discovered", service=name, elapsed_s=time.monotonic()-began)
        dispatched = time.monotonic()
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not future.done():
            rclpy.spin_once(self.node, timeout_sec=0.1)
        if not future.done():
            raise RuntimeError(f"Service timeout: {name}")
        response = future.result()
        status = response.status
        self.emit("service_response", service=name, success=status.success, code=status.code, message=status.message, elapsed_s=time.monotonic()-dispatched)
        if not status.success:
            raise RuntimeError(f"{name} failed: {status.code} {status.message}")
        return response

    def ego_sample(self):
        actors = [
            actor
            for actor in self.world.get_actors().filter("vehicle.*")
            if actor.attributes.get("role_name") == "ego_vehicle"
        ]
        if len(actors) != 1:
            return None
        ego = actors[0]
        velocity = ego.get_velocity()
        transform = ego.get_transform()
        return {
            "id": ego.id,
            "frame": self.world.get_snapshot().frame,
            "sim_time": self.world.get_snapshot().timestamp.elapsed_seconds,
            "x": transform.location.x,
            "y": transform.location.y,
            "yaw": transform.rotation.yaw,
            "speed_mps": math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2),
        }

    def wait_stopped(self, hold_sim_s=1.0, require_streams=False):
        stationary_since = None
        previous_frame = None

        def stopped():
            nonlocal stationary_since, previous_frame
            sample = self.ego_sample()
            mode = self.latest.get("mode", (None,))[0]
            if (
                sample is None
                or mode is None
                or mode.mode != OperationModeState.STOP
                or mode.is_in_transition
                or sample["speed_mps"] >= self.args.stopped_speed
            ):
                stationary_since = None
                previous_frame = None
                return False
            if sample["frame"] != previous_frame:
                previous_frame = sample["frame"]
                if stationary_since is None:
                    stationary_since = sample["sim_time"]
            physical_ready = sample["sim_time"] - stationary_since >= hold_sim_s
            return physical_ready and (not require_streams or self.streams_verified())

        self.spin_until(stopped, self.args.timeout, "STOP mode and advancing physical standstill")
        sample = self.ego_sample()
        self.emit("physical_stop_confirmed", **sample)
        return sample

    def prepare(self):
        self.call(ChangeOperationMode, "/api/operation_mode/change_to_stop", ChangeOperationMode.Request())
        sample = self.wait_stopped()
        # Route clearing is not idempotent in every Autoware 1.9 runtime state:
        # after a failed planner request the route can already be UNSET while the
        # API clear service is unavailable or wedged.  Only call it when a route
        # actually exists; always confirm UNSET below before repositioning Ego.
        route = self.latest.get("route")
        if route is None:
            self.spin_until(lambda: "route" in self.latest, 10.0, "route state")
            route = self.latest.get("route")
        if route[0].state != RouteState.UNSET:
            self.call(ClearRoute, "/api/routing/clear_route", ClearRoute.Request())
        self.spin_until(
            lambda: "route" in self.latest and self.latest["route"][0].state == RouteState.UNSET,
            20.0,
            "route UNSET",
        )
        self.spin_until(lambda: "clock" in self.latest, 5.0, "ROS clock")
        clock = self.latest["clock"][2]
        self.emit("reset_ready", route_state="UNSET", ros_clock=clock, ego=sample, result="PASS")

    @staticmethod
    def load_pose(path: Path):
        data = json.loads(path.read_text(encoding="utf-8"))
        if data.get("valid") is not True:
            raise RuntimeError("Selected start is not valid")
        return data

    def streams_fresh_and_advancing(self):
        from carla_runtime_profile import camera_required
        now = time.monotonic()
        names = ("clock", "lidar", "gnss", "imu", "velocity") + (("camera",) if camera_required() else ())
        if not all(name in self.latest and name in self.progress for name in names):
            return False
        if not all(now - self.latest[name][1] < 0.75 and now - self.progress[name] < 0.75 for name in names):
            return False
        lidar = self.latest["lidar"][0]
        if camera_required():
            image = self.latest["camera"][0]
            if not (image.data and image.width > 0 and image.height > 0):
                return False
        return bool(lidar.data)

    def streams_verified(self):
        """Preserve --fast verifier's 3s/10 distinct valid samples, plus freshness.

        Observe concurrently with physical standstill, not in a separate ROS process.
        """
        from carla_runtime_profile import camera_required
        if not self.streams_fresh_and_advancing():
            return False
        names = ("clock", "lidar", "gnss", "imu", "velocity") + (("camera",) if camera_required() else ())
        now = time.monotonic()
        return all(name in self.stream_records and
                   self.stream_records[name]["count"] >= 10 and
                   len(self.stream_records[name]["stamps"]) >= 10 and
                   self.stream_records[name]["nonempty"] == self.stream_records[name]["count"] and
                   now-self.stream_records[name]["first"] >= 3.0 for name in names)

    def reposition(self):
        selection = self.load_pose(self.args.pose_json.parent / "converted-carla-spawn.json")
        if selection["selection_id"] != self.args.selection_id:
            raise RuntimeError("Start selection changed before Ego reposition")
        x, y, z, roll, pitch, yaw = map(float, selection["converted_carla_spawn"]["spawn_point"].split(","))
        if not all(math.isfinite(v) for v in (x, y, z, roll, pitch, yaw)):
            raise RuntimeError("Invalid Start transform")
        # Use the same clearance as the normal CARLA spawn provider.
        target = carla.Transform(carla.Location(x=x, y=y, z=z + 0.2),
                                 carla.Rotation(roll=roll, pitch=pitch, yaw=yaw))
        sample = self.wait_stopped()
        self.spin_until(lambda: "route" in self.latest, 5.0, "current Route state")
        with Coordinator("/interactive_logs").locked() as journal:
            current = self.ego_sample()
            mode = self.latest["mode"][0]
            if (
                current is None or current["id"] != sample["id"]
                or current["speed_mps"] >= self.args.stopped_speed
                or mode.mode != OperationModeState.STOP or mode.is_in_transition
                or self.latest["route"][0].state != RouteState.UNSET
                or journal.get("state") not in ("STOPPING", "HOLD")
                or not journal.get("last_stop_ok") or journal.get("pending")
            ):
                raise RuntimeError("Ego reposition requires stopped Ego, STOP acknowledgement and UNSET Route")
            ego = self.world.get_actor(current["id"])
            if ego is None or ego.type_id != "vehicle.ford.crown":
                raise RuntimeError("Expected the existing Ford Crown Ego")
            extent = ego.bounding_box.extent
            radius = math.hypot(extent.x, extent.y)
            center = target.transform(ego.bounding_box.location)
            for actor in self.world.get_actors():
                if actor.id == ego.id or not actor.type_id.startswith(("vehicle.", "walker.", "static.")):
                    continue
                box = actor.bounding_box
                other = actor.get_transform().transform(box.location)
                if (abs(other.z - center.z) <= extent.z + box.extent.z
                        and math.hypot(other.x - center.x, other.y - center.y)
                        <= radius + math.hypot(box.extent.x, box.extent.y)):
                    raise RuntimeError(f"Start location is too close to actor {actor.id}")
            if ego.get_velocity().length() >= self.args.stopped_speed:
                raise RuntimeError("Ego moved before Start reposition")
            before = self.world.get_snapshot()
            ego.set_transform(target)

        def at_new_pose():
            pose = self.ego_sample()
            return (pose is not None and pose["id"] == ego.id and pose["frame"] > before.frame
                    and math.hypot(pose["x"] - x, pose["y"] - y) <= self.args.spawn_tolerance
                    and angle_error(math.radians(pose["yaw"]), math.radians(yaw)) <= math.radians(5))

        self.spin_until(at_new_pose, self.args.timeout, "same Ego at selected Start in a new CARLA frame")
        pose = self.ego_sample()
        self.emit("ego_repositioned", **pose, previous_frame=before.frame,
                  localization_stamp_floor=pose["sim_time"])

    def initialize(self):
        data = self.load_pose(self.args.pose_json)
        ros = dict(data["selected_start"])
        converted = json.loads((self.args.pose_json.parent / "converted-carla-spawn.json").read_text(encoding="utf-8"))
        carla_pose = converted["converted_carla_spawn"]
        self.emit("initialization_observer_ready", setup_elapsed_s=time.monotonic()-self.created_at)
        sample = self.wait_stopped(hold_sim_s=3.2, require_streams=True)
        self.emit("bridge_streams_verified", minimum_samples=10, minimum_observation_s=3.0,
                  observed_during_physical_stop=True)
        spawn_error = math.hypot(sample["x"] - carla_pose["x"], sample["y"] - carla_pose["y"])
        if spawn_error > self.args.spawn_tolerance:
            raise RuntimeError(f"CARLA Ego is {spawn_error:.3f} m from selected spawn")
        # Start selects the actor spawn; localization consumes rear-axle
        # base_link. Preserve the settled pitch/roll for native NDT alignment.
        # This seeds localization only and never changes the CARLA transform.
        actor = self.world.get_actor(sample["id"])
        crown_seed = actor is not None and actor.type_id == "vehicle.ford.crown"
        if crown_seed:
            from autoware_carla_interface.modules.carla_utils import carla_rotation_to_ros_quaternion
            transform = actor.get_transform()
            rear = transform.transform(carla.Location(x=-1.14294))
            orientation = carla_rotation_to_ros_quaternion(transform.rotation)
            ros.update(x=rear.x, y=-rear.y, z=rear.z,
                       quaternion={k: getattr(orientation, k) for k in ("x", "y", "z", "w")})
            self.emit("rear_axle_localization_seed", actor_id=actor.id,
                      x=ros["x"], y=ros["y"], z=ros["z"],
                      quaternion=ros["quaternion"], measured_offset_m=1.14294)
        clock_before = self.latest["clock"][2]
        if self.args.previous_clock is not None and clock_before <= self.args.previous_clock:
            raise RuntimeError(
                f"ROS clock did not remain monotonic across bridge reset: {clock_before} <= {self.args.previous_clock}"
            )
        q = ros["quaternion"]
        expected_yaw = math.atan2(
            2.0 * (q["w"] * q["z"] + q["x"] * q["y"]),
            1.0 - 2.0 * (q["y"] ** 2 + q["z"] ** 2),
        )
        last_error = None
        selected_lanelet = self.lanelets.nearest(ros["x"], ros["y"])[0] if self.lanelets else None
        last_odom_lanelet = None
        for attempt in range(1, self.args.initialize_attempts + 1):
            request = InitializeLocalization.Request()
            pose = PoseWithCovarianceStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = (
                self.latest["clock"][0].clock if self.args.require_post_initialize_odom
                else self.node.get_clock().now().to_msg()
            )
            pose.pose.pose.position.x = ros["x"]
            pose.pose.pose.position.y = ros["y"]
            pose.pose.pose.position.z = ros["z"]
            pose.pose.pose.orientation.x = q["x"]
            pose.pose.pose.orientation.y = q["y"]
            pose.pose.pose.orientation.z = q["z"]
            pose.pose.pose.orientation.w = q["w"]
            pose.pose.covariance[0] = 1.0
            pose.pose.covariance[7] = 1.0
            pose.pose.covariance[14] = 1.0
            pose.pose.covariance[21] = 0.1
            pose.pose.covariance[28] = 0.1
            pose.pose.covariance[35] = math.radians(15.0) ** 2
            if crown_seed:
                for index in (0, 7, 14):
                    pose.pose.covariance[index] = 0.25
                for index in (21, 28, 35):
                    pose.pose.covariance[index] = 0.05
            request.pose = [pose]
            self.emit("localization_initialize_attempt", attempt=attempt)
            initialize_stamp = self.latest["clock"][2]
            self.call(InitializeLocalization, "/api/localization/initialize", request, timeout=60.0)
            service_done = time.monotonic()
            stable_since = None

            def localized_at_new_pose():
                nonlocal stable_since, last_error, last_odom_lanelet
                if "localization" not in self.latest or "odom" not in self.latest:
                    stable_since = None
                    return False
                if self.latest["localization"][0].state != LocalizationInitializationState.INITIALIZED:
                    stable_since = None
                    return False
                if (self.latest["odom"][1] < service_done or
                        time.monotonic()-self.latest["odom"][1] >= 0.75 or
                        time.monotonic()-self.progress.get("odom", 0.) >= 0.75):
                    stable_since = None
                    return False
                if self.args.require_post_initialize_odom and (
                    self.latest["odom"][2] <= max(initialize_stamp, self.args.previous_clock or 0.)
                    or "ground_truth" not in self.latest
                    or self.latest["ground_truth"][2] <= initialize_stamp
                    or not -0.1 <= self.latest["clock"][2] - self.latest["ground_truth"][2] <= 0.5
                    or time.monotonic() - self.progress.get("ground_truth", 0.) > 0.5
                ):
                    stable_since = None
                    return False
                odom_pose = self.latest["odom"][0].pose.pose
                position_error = math.hypot(odom_pose.position.x - ros["x"], odom_pose.position.y - ros["y"])
                yaw_error = angle_error(quaternion_yaw(odom_pose.orientation), expected_yaw)
                last_error = (position_error, yaw_error)
                if self.lanelets:
                    last_odom_lanelet = self.lanelets.nearest(odom_pose.position.x, odom_pose.position.y)[0]
                lanelet_matches = (
                    not self.lanelets
                    or self.lanelets.same_or_longitudinal_neighbor(selected_lanelet, last_odom_lanelet)
                )
                if (
                    position_error > self.args.localization_tolerance
                    or yaw_error > math.radians(self.args.yaw_tolerance_deg)
                    or not lanelet_matches
                ):
                    stable_since = None
                    return False
                if stable_since is None:
                    stable_since = time.monotonic()
                return time.monotonic() - stable_since >= self.args.localization_stable_seconds

            try:
                self.spin_until(
                    localized_at_new_pose,
                    self.args.initialize_attempt_timeout,
                    "stable new-pose localization",
                )
                break
            except RuntimeError:
                position_error, yaw_error = last_error or (None, None)
                self.emit(
                    "localization_initialize_unstable",
                    attempt=attempt,
                    position_error_m=position_error,
                    yaw_error_deg=math.degrees(yaw_error) if yaw_error is not None else None,
                    selected_lanelet=selected_lanelet,
                    odom_lanelet=last_odom_lanelet,
                )
                if attempt == self.args.initialize_attempts:
                    raise
        if "route" not in self.latest or self.latest["route"][0].state != RouteState.UNSET:
            raise RuntimeError("Route must remain UNSET during localization reset")
        odom_pose = self.latest["odom"][0].pose.pose
        lanelet_relation = "not_checked"
        if self.lanelets:
            lanelet_relation = "same" if selected_lanelet == last_odom_lanelet else "direct_longitudinal_neighbor"
        self.emit(
            "localization_reinitialized",
            result="PASS",
            ego=sample,
            spawn_error_m=spawn_error,
            odom={"x": odom_pose.position.x, "y": odom_pose.position.y},
            localization_error_m=math.hypot(odom_pose.position.x - ros["x"], odom_pose.position.y - ros["y"]),
            localization_yaw_error_deg=math.degrees(
                angle_error(quaternion_yaw(odom_pose.orientation), expected_yaw)
            ),
            ros_clock=clock_before,
            odom_stamp=self.latest["odom"][2],
            ground_truth_stamp=self.latest["ground_truth"][2] if self.args.require_post_initialize_odom else None,
            route_state="UNSET",
            selected_lanelet=selected_lanelet,
            odom_lanelet=last_odom_lanelet,
            lanelet_relation=lanelet_relation,
        )

    def close(self):
        self.node.destroy_node()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=("prepare", "initialize", "reposition"))
    parser.add_argument("--require-post-initialize-odom", action="store_true")
    parser.add_argument("--pose-json", type=Path)
    parser.add_argument("--previous-clock", type=float)
    parser.add_argument("--selection-id")
    parser.add_argument("--timeout", type=float, default=120.0)
    parser.add_argument("--stopped-speed", type=float, default=0.1)
    parser.add_argument("--spawn-tolerance", type=float, default=0.5)
    parser.add_argument("--localization-tolerance", type=float, default=3.0)
    parser.add_argument("--lanelet-map", type=Path)
    parser.add_argument("--yaw-tolerance-deg", type=float, default=30.0)
    parser.add_argument("--localization-stable-seconds", type=float, default=5.0)
    parser.add_argument("--initialize-attempts", type=int, default=5)
    parser.add_argument("--initialize-attempt-timeout", type=float, default=25.0)
    args = parser.parse_args()
    if args.action == "initialize" and args.pose_json is None:
        parser.error("initialize requires --pose-json")
    if args.action == "reposition" and (args.pose_json is None or not args.selection_id):
        parser.error("reposition requires --pose-json and --selection-id")
    rclpy.init()
    coordinator = ResetCoordinator(args)
    try:
        if args.action == "prepare":
            coordinator.prepare()
        elif args.action == "reposition":
            coordinator.reposition()
        else:
            coordinator.initialize()
    finally:
        coordinator.close()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
