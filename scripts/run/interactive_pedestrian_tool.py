#!/usr/bin/env python3
"""Turn RViz dummy pedestrian/car clicks into real CARLA scenario actors.

Only the existing bridge advances CARLA time. This node never controls Ego.
"""

import argparse
import json
import math
import os
from pathlib import Path
import time

import carla
import rclpy
import yaml
from autoware_adapi_v1_msgs.msg import OperationModeState
from autoware_perception_msgs.msg import ObjectClassification
from autoware_simulation_msgs.msg import SimulatedObject
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from remove_test_actors import remove_registry
from spawn_test_pedestrian import actor_registry_path, connect_carla, find_stopped_ego


def selected_speed(message):
    """Read the RViz tool's Velocity property, expressed in m/s."""
    twist = message.initial_state.twist_covariance.twist.linear
    # RViz publishes its Velocity property in the initial twist. max_velocity
    # is a separate simulator limit (default 33.3 m/s), not the requested speed.
    return math.hypot(twist.x, twist.y)


def carla_placement(message, world_map, settings):
    """Validate a map-frame click and convert ROS x/y/heading to CARLA."""
    if message.header.frame_id not in ("map", "/map"):
        raise ValueError("Pedestrian pose must use the RViz map frame")
    if message.action != SimulatedObject.ADD or message.classification.label != ObjectClassification.PEDESTRIAN:
        raise ValueError("Select RViz's 2D Dummy Pedestrian tool, not a different object tool")
    pose = message.initial_state.pose_covariance.pose
    speed = selected_speed(message)
    values = (pose.position.x, pose.position.y, pose.orientation.z, pose.orientation.w, speed)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("Pedestrian pose or speed is not finite")
    if speed < 0 or speed > settings["max_walk_speed_mps"]:
        raise ValueError(f"Pedestrian speed must be 0–{settings['max_walk_speed_mps']} m/s")
    quaternion = pose.orientation
    yaw_ros = math.atan2(
        2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1 - 2 * (quaternion.y ** 2 + quaternion.z ** 2),
    )
    x, y = float(pose.position.x), -float(pose.position.y)
    waypoint = world_map.get_waypoint(
        carla.Location(x=x, y=y, z=0.5), project_to_road=True, lane_type=carla.LaneType.Any,
    )
    if waypoint is None:
        raise ValueError("No CARLA road or sidewalk near the selected position")
    lane_location = waypoint.transform.location
    distance = math.hypot(x - lane_location.x, y - lane_location.y)
    if distance > settings["max_spawn_lane_distance_m"]:
        raise ValueError(f"Clicked position is {distance:.2f} m from CARLA road/sidewalk")
    yaw_carla = -yaw_ros
    transform = carla.Transform(
        carla.Location(x=x, y=y, z=lane_location.z + 0.2),
        carla.Rotation(yaw=math.degrees(yaw_carla)),
    )
    direction = carla.Vector3D(x=math.cos(yaw_carla), y=math.sin(yaw_carla), z=0.0)
    return transform, direction, speed, distance


def vehicle_placement(message, world_map, settings):
    """Keep driving placement; allow stationary cars on the clicked shoulder."""
    if message.header.frame_id not in ("map", "/map"):
        raise ValueError("Vehicle pose must use the RViz map frame")
    if message.action != SimulatedObject.ADD or message.classification.label != ObjectClassification.CAR:
        raise ValueError("Select RViz's 2D Dummy Car tool")
    pose = message.initial_state.pose_covariance.pose
    speed = selected_speed(message)
    values = (pose.position.x, pose.position.y, pose.orientation.z, pose.orientation.w, speed)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("Vehicle pose or speed is not finite")
    if speed < 0 or speed > settings["max_vehicle_speed_mps"]:
        raise ValueError(f"Vehicle speed must be 0–{settings['max_vehicle_speed_mps']} m/s")
    quaternion = pose.orientation
    yaw_ros = math.atan2(
        2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1 - 2 * (quaternion.y ** 2 + quaternion.z ** 2),
    )
    x, y = float(pose.position.x), -float(pose.position.y)
    location = carla.Location(x=x, y=y, z=0.5)
    # A non-projecting query identifies the actual clicked parking/shoulder
    # surface. Never snap a shoulder request onto the nearest driving lane.
    waypoint = world_map.get_waypoint(location, project_to_road=False,
        lane_type=carla.LaneType.Shoulder | carla.LaneType.Parking)
    shoulder = waypoint is not None
    if shoulder:
        if speed > 0:
            raise ValueError("Shoulder/Parking vehicles must use Velocity = 0 m/s")
    else:
        waypoint = world_map.get_waypoint(location, project_to_road=True,
                                         lane_type=carla.LaneType.Driving)
    if waypoint is None:
        raise ValueError("No CARLA driving lane near the selected position")
    lane_location = waypoint.transform.location
    distance = math.hypot(x - lane_location.x, y - lane_location.y)
    if distance > settings["max_spawn_lane_distance_m"]:
        surface = "shoulder/parking lane" if shoulder else "driving lane"
        raise ValueError(f"Clicked position is {distance:.2f} m from a CARLA {surface}")
    selected_yaw_carla = math.degrees(-yaw_ros)
    lane_yaw_carla = waypoint.transform.rotation.yaw
    heading_error = abs((selected_yaw_carla - lane_yaw_carla + 180.0) % 360.0 - 180.0)
    if not shoulder and heading_error > 90.0:
        raise ValueError("Selected vehicle heading opposes the nearest CARLA lane")
    yaw_carla = math.radians(selected_yaw_carla)
    transform = carla.Transform(
        carla.Location(x=x, y=y, z=lane_location.z + 0.3),
        carla.Rotation(yaw=selected_yaw_carla,
                       pitch=waypoint.transform.rotation.pitch if shoulder else 0.0,
                       roll=waypoint.transform.rotation.roll if shoulder else 0.0),
    )
    direction = carla.Vector3D(x=math.cos(yaw_carla), y=math.sin(yaw_carla), z=0.0)
    return transform, direction, speed, distance, waypoint, heading_error


class PedestrianToolBridge(Node):
    """Own selected walkers and bounded Traffic Manager vehicles."""

    def __init__(self, log_dir):
        super().__init__("interactive_pedestrian_tool_bridge")
        self.log_dir = Path(log_dir)
        self.registry = actor_registry_path(str(self.log_dir))
        config = yaml.safe_load(Path("/project/config/experimental_perception.yaml").read_text())
        self.settings = config["pedestrian_test_spawn"]
        self.vehicle_settings = config["vehicle_test_spawn"]
        self.vehicle_registry = self.log_dir / "experimental-perception" / "spawned-vehicles.json"
        self.client, world = connect_carla()
        self.map_name = world.get_map().name
        self.mode = None
        self.active_walkers = {}
        self.tm_command_file = self.log_dir / "traffic-manager-commands.jsonl"
        mode_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OperationModeState, "/api/operation_mode/state", self.on_mode, mode_qos)
        self.create_subscription(SimulatedObject, "/interactive/pedestrian/placement", self.on_placement, 10)
        self.create_subscription(SimulatedObject, "/interactive/vehicle/placement", self.on_vehicle, 10)
        self.create_subscription(
            SimulatedObject, "/simulation/dummy_perception_publisher/object_info",
            self.on_delete_objects, 10,
        )
        self.create_timer(0.25, self.stop_after_distance)
        self.blocked_since = None
        self.create_timer(0.25, self.clear_blocking_pedestrians)
        self.report("scenario_actor_tool_ready", result="PASS", map=self.map_name,
                    topics=["/interactive/pedestrian/placement", "/interactive/vehicle/placement"])

    def report(self, event, **fields):
        record = {"event": event, "time": time.time(), **fields}
        print(json.dumps(record), flush=True)
        if event in ("pedestrian_spawn", "pedestrian_spawn_failed", "pedestrian_walk_stopped",
                     "pedestrian_cleared", "vehicle_spawn", "vehicle_spawn_failed", "vehicle_drive_stopped",
                     "vehicle_remove", "vehicle_remove_failed"):
            target = self.log_dir / "scenario-actor-tool-status.json"
            temporary = target.with_name(target.name + f".tmp.{os.getpid()}")
            temporary.write_text(json.dumps(record) + "\n", encoding="utf-8")
            temporary.replace(target)
            if event.startswith("pedestrian_"):
                pedestrian_target = self.log_dir / "pedestrian-tool-status.json"
                temporary = pedestrian_target.with_name(pedestrian_target.name + f".tmp.{os.getpid()}")
                temporary.write_text(json.dumps(record) + "\n", encoding="utf-8")
                temporary.replace(pedestrian_target)

    def on_mode(self, message):
        self.mode = message

    def on_placement(self, message):
        actor = None
        registered = False
        try:
            world, ego, ego_speed = self.placement_ego_snapshot(self.settings)
            if world.get_map().name != self.map_name:
                raise RuntimeError("CARLA map changed; restart the interactive session")
            transform, direction, speed, lane_distance = carla_placement(
                message, world.get_map(), self.settings,
            )
            if not math.isfinite(ego_speed):
                raise RuntimeError("CARLA did not provide a finite Ego speed")
            gap = 3.0
            if self.mode.mode == OperationModeState.AUTONOMOUS:
                # Use the vehicle fixture's nominal stop reserve and allow for
                # a walker closing the gap throughout the nominal stopping time.
                gap = (self.vehicle_settings["min_ego_distance_m"] +
                       ego_speed ** 2 / 2.0 + 2.0 * ego_speed + speed * (ego_speed + 3.0))
            if ego.get_location().distance(transform.location) < gap:
                raise RuntimeError(f"Selected pedestrian position requires {gap:.1f} m from Ego")
            recorded = {"actor_ids": []}
            if os.path.exists(self.registry):
                recorded = json.loads(Path(self.registry).read_text(encoding="utf-8"))
            active_ids = [actor_id for actor_id in recorded.get("actor_ids", [])
                          if world.get_actor(actor_id) is not None]
            blueprints = sorted(world.get_blueprint_library().filter("walker.pedestrian.*"),
                                key=lambda blueprint: blueprint.id)
            if not blueprints:
                raise RuntimeError("CARLA has no pedestrian blueprint")
            blueprint = next((item for item in blueprints if item.id.endswith(".0001")), blueprints[0])
            if blueprint.has_attribute("role_name"):
                blueprint.set_attribute("role_name", "interactive_pedestrian")
            # CARLA's collision mesh may reject an otherwise valid clicked point.
            # Try only small, logged adjustments; never silently move across lanes.
            adjustment = self.settings["max_spawn_adjustment_m"]
            forward = (direction.x, direction.y)
            side = (-direction.y, direction.x)
            offsets = ((0.0, 0.0), (forward[0], forward[1]),
                       (-forward[0], -forward[1]), side, (-side[0], -side[1]))
            used_adjustment = 0.0
            for offset_x, offset_y in offsets:
                candidate = carla.Transform(
                    carla.Location(x=transform.location.x + adjustment * offset_x,
                                   y=transform.location.y + adjustment * offset_y,
                                   z=transform.location.z),
                    transform.rotation,
                )
                if ego.get_location().distance(candidate.location) < gap:
                    continue
                actor = world.try_spawn_actor(blueprint, candidate)
                if actor is not None:
                    transform = candidate
                    used_adjustment = adjustment * math.hypot(offset_x, offset_y)
                    break
            if actor is None:
                raise RuntimeError("CARLA rejected this walker spawn within 0.35 m of the click")
            actor.apply_control(carla.WalkerControl(direction=direction, speed=speed))
            Path(self.registry).write_text(json.dumps({"actor_ids": active_ids + [actor.id], "blueprint": blueprint.id,
                                                       "speed_mps": speed}) + "\n", encoding="utf-8")
            registered = True
            if speed > 0:
                self.active_walkers[actor.id] = transform.location
            self.report("pedestrian_spawn", result="PASS", actor_id=actor.id, map=self.map_name,
                        x=transform.location.x, y=transform.location.y, speed_mps=speed,
                        lane_distance_m=lane_distance, spawn_adjustment_m=used_adjustment,
                        tick_owner="CARLA bridge")
        except Exception as error:
            if actor is not None and not registered:
                actor.destroy()
            self.report("pedestrian_spawn_failed", result="FAIL", reason=str(error))

    def on_delete_objects(self, message):
        if message.action != SimulatedObject.DELETE_ALL:
            return
        try:
            if (self.mode is None or self.mode.mode != OperationModeState.STOP or
                    self.mode.is_in_transition):
                raise RuntimeError("Stop Autoware before deleting CARLA test actors")
            world, _, _ = find_stopped_ego(
                self.client, self.vehicle_settings["ego_speed_limit_mps"],
            )
            if world.get_map().name != self.map_name:
                raise RuntimeError("CARLA map changed; test actor registries cannot be used")
            world.wait_for_tick(2.0)
            pedestrians = remove_registry(world, Path(self.registry))
            for actor_id in pedestrians:
                self.active_walkers.pop(actor_id, None)
            self.report("pedestrian_remove", result="PASS", actor_ids=pedestrians)
            removed = remove_registry(
                world, self.vehicle_registry, self.vehicle_settings["traffic_manager_port"],
                role_name="interactive_scenario_vehicle",
            )
            self.report("vehicle_remove", result="PASS", actor_ids=removed)
        except Exception as error:
            self.report("vehicle_remove_failed", result="FAIL", reason=str(error))

    def placement_ego_snapshot(self, settings):
        if self.mode is None or self.mode.is_in_transition:
            raise RuntimeError("Actor placement requires stable STOP or AUTONOMOUS mode")
        if self.mode.mode == OperationModeState.STOP:
            world, ego, _ = find_stopped_ego(self.client, settings["ego_speed_limit_mps"])
            return world, ego, 0.0
        if self.mode.mode != OperationModeState.AUTONOMOUS or not self.mode.is_autoware_control_enabled:
            raise RuntimeError("Actor placement requires stable STOP or AUTONOMOUS mode")
        state = json.loads((self.log_dir / "mode-coordinator.json").read_text())
        ownership = state.get("route_ownership", {}).get("lease") or {}
        if state.get("state") != "DRIVING" or ownership.get("phase") != "ACTIVE":
            raise RuntimeError("Actor placement during Drive requires active Route Ownership")
        world = self.client.get_world()
        snapshot = world.wait_for_tick(2.0)
        egos = [actor for actor in world.get_actors().filter("vehicle.*")
                if actor.attributes.get("role_name") == "ego_vehicle"]
        if len(egos) != 1 or snapshot.find(egos[0].id) is None:
            raise RuntimeError("Could not confirm Ego in a fresh CARLA frame")
        ego = egos[0]
        return world, ego, snapshot.find(ego.id).get_velocity().length()

    def on_vehicle(self, message):
        actor = None
        registered = False
        try:
            world, ego, ego_speed = self.placement_ego_snapshot(self.vehicle_settings)
            if world.get_map().name != self.map_name:
                raise RuntimeError("CARLA map changed; restart the interactive session")
            transform, direction, speed, lane_distance, waypoint, heading_error = vehicle_placement(
                message, world.get_map(), self.vehicle_settings,
            )
            # Nominal 1 m/s² braking with a symmetric 0.5 m/s³ jerk ramp adds
            # roughly one second of travel. Reserve another second for detection
            # and command delivery, and retain the configured stand-off.
            if not math.isfinite(ego_speed):
                raise RuntimeError("CARLA did not provide a finite Ego speed")
            stop_reserve = ego_speed * ego_speed / 2.0 + 2.0 * ego_speed
            minimum_spacing = self.vehicle_settings["min_ego_distance_m"]
            gap = minimum_spacing + stop_reserve
            if ego.get_location().distance(transform.location) < gap:
                raise RuntimeError(f"Selected vehicle position requires {gap:.1f} m from Ego")
            for other in world.get_actors().filter("vehicle.*"):
                if (other.id != ego.id and
                        other.get_location().distance(transform.location) < minimum_spacing):
                    raise RuntimeError(f"Selected vehicle position is too close to actor {other.id}")
            recorded = {"actor_ids": []}
            if self.vehicle_registry.exists():
                recorded = json.loads(self.vehicle_registry.read_text(encoding="utf-8"))
            active_ids = [actor_id for actor_id in recorded.get("actor_ids", [])
                          if world.get_actor(actor_id) is not None]
            if len(active_ids) >= self.vehicle_settings["max_vehicles"]:
                raise RuntimeError("Maximum interactive vehicle count reached")
            blueprint = world.get_blueprint_library().find(self.vehicle_settings["blueprint"])
            if blueprint.has_attribute("role_name"):
                blueprint.set_attribute("role_name", "interactive_scenario_vehicle")
            actor = world.try_spawn_actor(blueprint, transform)
            if actor is None:
                raise RuntimeError(
                    "CARLA rejected the selected vehicle spawn; "
                    f"lane_type={waypoint.lane_type}, x={transform.location.x:.3f}, "
                    f"y={transform.location.y:.3f}, z={transform.location.z:.3f}, "
                    f"yaw={transform.rotation.yaw:.2f}; no alternate lane spawn attempted")
            if speed > 0:
                actor.set_autopilot(True, self.vehicle_settings["traffic_manager_port"])
                command = {
                    "actor_id": actor.id,
                    "speed_kmh": speed * 3.6,
                    "leading_distance_m": self.vehicle_settings["leading_distance_m"],
                }
                with self.tm_command_file.open("a", encoding="utf-8") as stream:
                    stream.write(json.dumps(command) + "\n")
                    stream.flush()
                    os.fsync(stream.fileno())
            else:
                actor.apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
                actor.set_target_velocity(carla.Vector3D())
            self.vehicle_registry.parent.mkdir(parents=True, exist_ok=True)
            self.vehicle_registry.write_text(json.dumps({
                "actor_ids": active_ids + [actor.id], "blueprint": blueprint.id,
            }) + "\n", encoding="utf-8")
            registered = True
            self.report("vehicle_spawn", result="PASS", actor_id=actor.id, map=self.map_name,
                        x=transform.location.x, y=transform.location.y, speed_mps=speed,
                        road_id=waypoint.road_id, lane_id=waypoint.lane_id,
                        lane_type=str(waypoint.lane_type), z=transform.location.z,
                        yaw_deg=transform.rotation.yaw,
                        lane_distance_m=lane_distance, heading_error_deg=heading_error,
                        ego_speed_mps=ego_speed, ego_clearance_required_m=gap,
                        operation_mode=int(self.mode.mode),
                        ego_control="Autoware", scenario_actor_control=(
                            "CARLA Traffic Manager" if speed > 0 else "parked obstacle"
                        ), traffic_manager_port=self.vehicle_settings["traffic_manager_port"],
                        obey_traffic_lights=speed > 0, obey_lane_rules=speed > 0)
        except Exception as error:
            if actor is not None and not registered:
                actor.destroy()
            self.report("vehicle_spawn_failed", result="FAIL", reason=str(error))

    def clear_blocking_pedestrians(self):
        """Remove placed people once the Ego has stood still in front of them."""
        delay = self.settings.get("clear_after_ego_stop_s", 0.0)
        registry = Path(self.registry)
        if (delay <= 0 or not registry.exists() or self.mode is None or
                self.mode.mode != OperationModeState.AUTONOMOUS):
            self.blocked_since = None
            return
        try:
            world = self.client.get_world()
            snapshot = world.wait_for_tick(2.0)
            recorded = json.loads(registry.read_text(encoding="utf-8"))
            egos = [actor for actor in world.get_actors().filter("vehicle.*")
                    if actor.attributes.get("role_name") == "ego_vehicle"]
            state = snapshot.find(egos[0].id) if len(egos) == 1 else None
            if state is None or state.get_velocity().length() >= 0.1:
                self.blocked_since = None
                return
            origin = state.get_transform()
            yaw = math.radians(origin.rotation.yaw)
            blocking = []
            for actor_id in recorded.get("actor_ids", []):
                walker = snapshot.find(actor_id)
                if walker is None:
                    continue
                delta = walker.get_transform().location - origin.location
                ahead = delta.x * math.cos(yaw) + delta.y * math.sin(yaw)
                side = -delta.x * math.sin(yaw) + delta.y * math.cos(yaw)
                if (0.0 < ahead - egos[0].bounding_box.extent.x < self.settings["clear_ahead_distance_m"] and
                        abs(side) < self.settings["clear_lateral_distance_m"]):
                    blocking.append(actor_id)
            if not blocking:
                self.blocked_since = None
                return
            if self.blocked_since is None:
                self.blocked_since = time.monotonic()
            if time.monotonic() - self.blocked_since < delay:
                return
            for actor_id in blocking:
                actor = world.get_actor(actor_id)
                if actor is not None:
                    actor.destroy()
                self.active_walkers.pop(actor_id, None)
            recorded["actor_ids"] = [actor_id for actor_id in recorded["actor_ids"] if actor_id not in blocking]
            registry.write_text(json.dumps(recorded) + "\n", encoding="utf-8")
            self.blocked_since = None
            self.report("pedestrian_cleared", result="PASS", actor_ids=blocking, ego_stopped_s=delay)
        except Exception as error:
            self.report("pedestrian_clear_failed", result="FAIL", reason=str(error))

    def stop_after_distance(self):
        if not self.active_walkers:
            return
        try:
            world = self.client.get_world()
            world.wait_for_tick(2.0)  # passive refresh; never world.tick()
        except Exception as error:
            self.report("pedestrian_walk_stopped", result="FAIL", reason=str(error))
            return
        for actor_id, origin in list(self.active_walkers.items()):
            try:
                actor = world.get_actor(actor_id)
                if actor is None:
                    self.active_walkers.pop(actor_id, None)
                    continue
                current = actor.get_location()
                distance = math.hypot(current.x - origin.x, current.y - origin.y)
                if distance >= self.settings["max_walk_distance_m"]:
                    actor.apply_control(carla.WalkerControl(speed=0.0))
                    world.wait_for_tick(2.0)
                    velocity = actor.get_velocity()
                    if math.hypot(velocity.x, velocity.y) < 0.1:
                        self.report("pedestrian_walk_stopped", result="PASS", actor_id=actor.id,
                                    distance_m=distance)
                        self.active_walkers.pop(actor_id, None)
            except Exception as error:
                # Keep this actor tracked so the next timer retries its stop.
                self.report("pedestrian_walk_stopped", result="FAIL", actor_id=actor_id, reason=str(error))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--log-dir", required=True)
    args = parser.parse_args()
    rclpy.init()
    node = PedestrianToolBridge(args.log_dir)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
