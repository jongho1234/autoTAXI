#!/usr/bin/env python3
"""Validate RViz poses and connect interactive goals to the Autoware Route API.

This node is intentionally not a simulator controller.  It never ticks the CARLA
world, moves an actor, enables autopilot, or publishes VehicleControl.
"""

from __future__ import annotations

import argparse
import itertools
from copy import deepcopy
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
import re
from pathlib import Path
import subprocess
import time
import xml.etree.ElementTree as ET

import carla
import sys
# Support both standalone execution and existing importlib-based tests.
sys.path.insert(0, str(Path(__file__).resolve().parent))
# Standalone launch does not export /project/src; preserve script precedence.
_project_src = str(Path(__file__).resolve().parents[2] / 'src')
if _project_src not in sys.path:sys.path.append(_project_src)
from mode_command import GuardedClient
from coordinator_deployment import attest_manager, shutdown_session_verified, verify_permit
from mode_observation import mode_confirmed
from autoware_operation_mode_transition_manager.msg import OperationModeTransitionManagerDebug
from drive_stop_coordinator import Coordinator
import rclpy
from rclpy.clock import Clock, ClockType
from autoware_adapi_v1_msgs.msg import (
    LocalizationInitializationState,
    OperationModeState,
    RouteState,
)
from autoware_adapi_v1_msgs.srv import ChangeOperationMode, ClearRoute, SetRoutePoints, SetRoute
from autoware_adapi_v1_msgs.msg import RouteSegment, RoutePrimitive
from autoware_planning_msgs.srv import SetLaneletRoute
from autoware_planning_msgs.msg import Trajectory, LaneletRoute, PoseWithUuidStamped
from tier4_system_msgs.srv import OperateMrm
from tier4_planning_msgs.msg import LateralOffset
from autoware_internal_planning_msgs.msg import PathWithLaneId, VelocityLimit, VelocityLimitClearCommand
from geometry_msgs.msg import Pose, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray
from unique_identifier_msgs.msg import UUID
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data


def normalize_degrees(value: float) -> float:
    return (value + 180.0) % 360.0 - 180.0


def quaternion_yaw(q) -> float:
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if not math.isfinite(norm) or norm < 0.5:
        raise ValueError("orientation quaternion is invalid")
    x, y, z, w = q.x / norm, q.y / norm, q.z / norm, q.w / norm
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def goal_input_record(message):
    """Diagnostic-only raw click, before validation or footprint fitting."""
    try:
        p, q = message.pose.position, message.pose.orientation
        return {"frame_id": message.header.frame_id,
                "position": {k: float(getattr(p, k)) for k in ("x", "y", "z")},
                "orientation": {k: float(getattr(q, k)) for k in ("x", "y", "z", "w")}}
    except AttributeError:
        return None


def goal_error_record(error, message, selection_id):
    record = {"type": "goal", "reason": str(error), "selection_id": selection_id,
              "wall": time.time(), "requested_goal": goal_input_record(message)}
    diagnostics = getattr(error, "validation_diagnostics", None)
    if diagnostics is not None:
        record["validation_diagnostics"] = diagnostics
        rejected = diagnostics.get("rejected", [])
        reasons = sorted({r.get("reason", "UNKNOWN") for r in rejected})
        record["reason"] += "; " + (", ".join(reasons) if reasons else "NO_CONTAINING_LANELET")
    return record


def project_zero_height_rviz_goal(message, error, *, allow_parking=False):
    """Resolve a 2D tool's absent height from its already verified CARLA lane.

    Does not change X/Y/yaw, accept a different direction, widen the Native
    surface tolerance, or replace an explicitly supplied nonzero height.
    The caller must repeat full validation and correlate the selected lane.
    """
    diagnostics = getattr(error, "validation_diagnostics", {})
    reference = getattr(error, "carla_surface_reference", None)
    mismatches = [r for r in diagnostics.get("rejected", [])
                  if r.get("reason") == "GOAL_SURFACE_MISMATCH"]
    if (message.header.frame_id != "map" or message.pose.position.z != 0.0
            or not reference or not mismatches):
        return None
    lane_type = reference.get("lane_type")
    if lane_type == "Parking" and allow_parking:
        if len(mismatches) != 1 or diagnostics.get("candidates"):
            return None
        native = mismatches[0]
        z = float(native["surface_z_m"])
        source = "LANELET_PARKING_SURFACE"
    elif lane_type == "Driving":
        native = reference.get("verified_sparse_native_surface")
        z = float(native["z"] if native is not None else reference["z"])
        source = "CARLA_VERIFIED_SPARSE_NATIVE_SURFACE" if native is not None else "CARLA_VERIFIED_LANE_SURFACE"
    else:
        return None
    if (not all(math.isfinite(v) for v in (z, reference["distance_m"], reference["heading_error_deg"]))
            or reference["distance_m"] > reference["max_distance_m"]
            or reference["heading_error_deg"] > reference["max_heading_error_deg"]):
        return None
    candidate = deepcopy(message)
    candidate.pose.position.z = z
    return candidate, {"source": source, "requested_z_m": 0.0,
                       "resolved_z_m": z, "carla_road_id": reference["road_id"],
                       "carla_lane_id": reference["lane_id"],
                       **({"carla_surface_z_m": reference["z"], "native_evidence": native}
                          if native is not None else {})}


def point_segment_distance(px, py, ax, ay, bx, by) -> float:
    dx, dy = bx - ax, by - ay
    if dx == 0.0 and dy == 0.0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def point_in_polygon(x: float, y: float, polygon: list[tuple[float, float]]) -> bool:
    inside = False
    j = len(polygon) - 1
    for i, (xi, yi) in enumerate(polygon):
        xj, yj = polygon[j]
        if (yi > y) != (yj > y):
            crossing_x = (xj - xi) * (y - yi) / (yj - yi) + xi
            if x < crossing_x:
                inside = not inside
        j = i
    return inside


class LaneletIndex:
    def __init__(self, osm_path: Path):
        root = ET.parse(osm_path).getroot()
        nodes = {}
        for node in root.findall("node"):
            tags = {tag.get("k"): tag.get("v") for tag in node.findall("tag")}
            if "local_x" in tags and "local_y" in tags:
                nodes[node.get("id")] = (float(tags["local_x"]), float(tags["local_y"]))
        way_nodes = {
            way.get("id"): [nd.get("ref") for nd in way.findall("nd") if nd.get("ref") in nodes]
            for way in root.findall("way")
        }
        ways = {way_id: [nodes[node_id] for node_id in refs] for way_id, refs in way_nodes.items()}
        self.lanelets = []
        self.connected_parking = set()
        endpoints = {}
        for relation in root.findall("relation"):
            tags = {tag.get("k"): tag.get("v") for tag in relation.findall("tag")}
            if (tags.get("type") == "lanelet" and tags.get("subtype") == "road_shoulder" and
                    tags.get("adjacent_road_boundary") not in (None, "none")):
                self.connected_parking.add((int(tags["carla_road_id"]),
                                            int(tags["carla_section_index"]),
                                            int(tags["carla_lane_id"])))
            if tags.get("type") != "lanelet" or tags.get("subtype") != "road":
                continue
            members = {m.get("role"): m.get("ref") for m in relation.findall("member") if m.get("type") == "way"}
            left, right = ways.get(members.get("left"), []), ways.get(members.get("right"), [])
            if len(left) >= 2 and len(right) >= 2:
                lanelet_id = relation.get("id")
                self.lanelets.append((lanelet_id, left + list(reversed(right))))
                left_refs = way_nodes[members["left"]]
                right_refs = way_nodes[members["right"]]
                endpoints[lanelet_id] = (
                    (left_refs[0], right_refs[0]),
                    (left_refs[-1], right_refs[-1]),
                )
        by_start, by_end = {}, {}
        for lanelet_id, (start, end) in endpoints.items():
            by_start.setdefault(start, set()).add(lanelet_id)
            by_end.setdefault(end, set()).add(lanelet_id)
        self.longitudinal_neighbors = {
            lanelet_id: (by_end.get(start, set()) | by_start.get(end, set())) - {lanelet_id}
            for lanelet_id, (start, end) in endpoints.items()
        }

    def same_or_longitudinal_neighbor(self, selected_id: str, odom_id: str) -> bool:
        """Accept only the selected road segment or a directly connected continuation."""
        return selected_id == odom_id or odom_id in self.longitudinal_neighbors.get(selected_id, set())

    def nearest(self, x: float, y: float) -> tuple[str | None, float]:
        best_id, best_distance = None, math.inf
        for lanelet_id, polygon in self.lanelets:
            if point_in_polygon(x, y, polygon):
                return lanelet_id, 0.0
            distance = min(
                point_segment_distance(x, y, *polygon[i - 1], *polygon[i])
                for i in range(len(polygon))
            )
            if distance < best_distance:
                best_id, best_distance = lanelet_id, distance
        return best_id, best_distance


class PassengerGoalUnavailable(RuntimeError):
    pass


class InteractivePoseManager(Node):
    def __init__(self, args):
        super().__init__("interactive_pose_manager")
        # Route/velocity-limit stamps must use the bridge's /clock. Keep the
        # watchdog timers on steady time so pausing CARLA cannot pause checks.
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.args = args
        self.log_dir = Path(args.log_dir)
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.events_path = self.log_dir / "session-events.jsonl"
        self.write_json("gui-weather-policy.json", {"rain_threshold": args.rain_threshold,
                        "source": "interactive_pose_manager arguments",
                        "automatic_weather_executor_connected": True})
        self.lanelets = LaneletIndex(Path(args.map_path))
        self.client = carla.Client(args.host, args.port)
        self.client.set_timeout(5.0)
        self.world = self.client.get_world()
        if not self.world.get_map().name.endswith(args.carla_map_suffix):
            raise RuntimeError(
                f"Expected CARLA map suffix {args.carla_map_suffix!r}, "
                f"got {self.world.get_map().name}"
            )
        self.carla_map = self.world.get_map()
        self.route_state = RouteState.UNKNOWN
        self.localization_state = LocalizationInitializationState.UNKNOWN
        self.operation_mode = None
        self.operation_mode_received_at = None
        self.mode_debug = None
        self.mode_debug_received_at = None
        self.operation_mode_in_transition = False
        self.last_rain_autonomous_completed_at = None
        self.last_trajectory_points = None
        self.last_trajectory = None
        self.last_trajectory_at = None
        self.last_odom_log = 0.0
        self.last_odom_speed = None
        self.last_odom_received_at = None
        self.goal_generation = 0
        self.route_waypoints_by_generation = {}
        self.route_allow_modification_by_generation = {}
        self.route_selected_lanelet_by_generation = {}
        self._town03_routing = None
        self._same_goal_fallback_bpp_profile = None
        self._same_goal_fallback_bpp_profile_error = None
        self._same_goal_route_preview = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseWithCovarianceStamped, "/interactive/start_pose", self.on_start, 10)
        self.create_subscription(PoseStamped, "/interactive/goal_pose", self.on_rviz_goal, 10)
        self.create_subscription(RouteState, "/api/routing/state", self.on_route_state, latched)
        self.create_subscription(
            LocalizationInitializationState,
            "/api/localization/initialization_state",
            self.on_localization,
            latched,
        )
        self.create_subscription(OperationModeState, "/api/operation_mode/state", self.on_mode, latched)
        self.create_subscription(OperationModeTransitionManagerDebug, "/control/autoware_operation_mode_transition_manager/debug_info", self.on_mode_debug, 10)
        self.create_subscription(Trajectory, "/planning/trajectory", self.on_trajectory, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/localization/kinematic_state", self.on_odom, qos_profile_sensor_data)
        self.set_route = self.create_client(SetRoutePoints, "/api/routing/set_route_points")
        self.set_segment_route = self.create_client(SetRoute, '/api/routing/set_route')
        self.initial_route = None
        self.initial_route_observed = None
        self.initial_route_observed_at = 0.
        self.queued_dijkstra_goal = None
        self.initial_transport_future = None
        import yaml
        self.initial_dijkstra_enabled = bool(yaml.safe_load((Path(__file__).resolve().parents[2]/
            'config/dynamic_routing.yaml').read_text())['dynamic_routing'].get('initial_goal_dijkstra',False))
        self.create_subscription(LaneletRoute,'/planning/mission_planning/route',
                                 self.on_initial_native_route,latched)
        self.create_timer(.1,self.poll_initial_route,clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.clear_route = self.create_client(ClearRoute, "/api/routing/clear_route")
        # The AD API routing node forwards requests to this mission-planner service.
        # Check it before calling the API: the planner container can die independently
        # while the outer Autoware launch and RViz remain alive.
        self.mission_planner_route = self.create_client(
            SetLaneletRoute, "/planning/set_lanelet_route"
        )
        self.change_stop = self.create_client(ChangeOperationMode, "/api/operation_mode/change_to_stop")
        self.change_autonomous = self.create_client(
            ChangeOperationMode, "/api/operation_mode/change_to_autonomous"
        )
        self.mode_coordinator = Coordinator(self.log_dir)
        from route_ownership import observe_routes
        observe_routes(self,self.mode_coordinator)
        from gui_weather_runtime import GuiWeatherRuntime
        self.gui_weather_runtime = GuiWeatherRuntime(self)
        self.preview_executor = None
        self.preview_future = None
        self.preview_selector = None
        self.preview_inventory = None
        self.preview_last_result = None
        self.preview_last_pose = None
        self.preview_last_started = 0.0
        self.last_odom_message = None
        self.preview_markers = self.create_publisher(MarkerArray,
            "/pull_over_manager/shoulder_preview", 10)
        self.coordinator_stable_since = None
        self.coordinator_origin = None
        self.create_timer(0.2, self.check_mode_hold,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.change_stop = GuardedClient(self.change_stop, self.mode_coordinator, "stop")
        self.static_avoidance_stop_objects = set()
        self.static_avoidance_stop_iteration = None
        self.create_subscription(
            UUID, "/interactive/static_avoidance/stop_request",
            self.on_static_avoidance_stop_request, qos_profile_sensor_data,
        )
        # Automatic rain restart has no fresh explicit authorization after HOLD.
        self.change_autonomous = GuardedClient(self.change_autonomous, self.mode_coordinator, "drive")
        from interactive_gui_mode import GuiModeAdapter
        self.gui_mode_adapter = GuiModeAdapter(self)
        self.comfortable_stop = self.create_client(
            OperateMrm, "/system/mrm/comfortable_stop/operate"
        )
        self.lateral_offset = self.create_publisher(
            LateralOffset,
            "/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/input/lateral_offset",
            10,
        )
        self.rain_velocity_limit = self.create_publisher(VelocityLimit,
            "/planning/scenario_planning/max_velocity_candidates", latched)
        self.rain_velocity_clear = self.create_publisher(VelocityLimitClearCommand,
            "/planning/scenario_planning/clear_velocity_limit", latched)
        self.rain_limit_active = False
        self.rain_selected_speed_limit = None
        self.rain_selected_speed_limit_at = None
        self.rain_shift_origin = None
        self.create_subscription(VelocityLimit, "/planning/scenario_planning/max_velocity",
                                 self.on_rain_speed_limit, 10)
        self.pending_goal_since = None
        self.pending_goal_generation = None
        self.pending_route_phase = None
        self.expired_route_generation = None
        self.route_transition_inflight = False
        self.route_outcome_unknown = False
        self.rain_parking = json.loads(Path(args.rain_parking_geometry).read_text()) if args.rain_parking_geometry else None
        self.rain_stage = "watching"
        self.rain_was_active = False
        self.rain_candidate = None
        self.rain_goal_generation = None
        self.rain_autonomous_requested = False
        self.rain_stop_mode_requested = False
        self.rain_comfortable_released_at = None
        self.rain_last_stop_request = 0.0
        self.rain_stopped_since = None
        self.rain_shift_requested = False
        self.rain_parking_stop_requested = False
        self.rain_using_existing_route = False
        self.rain_dry_resume_requested = False
        self.rain_autonomous_future = None
        self.rain_crossing = None
        self.rain_signal_stops = []
        if self.rain_parking is not None:
            for light in self.world.get_actors().filter("traffic.traffic_light"):
                for wp in light.get_stop_waypoints():
                    self.rain_signal_stops.append(wp)
        # Side Shift keeps the last requested offset inside Autoware. Start as
        # unknown so a dry manager startup actively clears a stale rain shift.
        self.rain_offset_reset = False
        self.create_timer(
            1.0,
            self.check_route_request_timeout,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        if self.rain_parking is not None:
            # At 2-3 m/s a 1 Hz check can miss the entire safe shoulder band
            # and request braking only after the vehicle reaches the curb.
            self.create_timer(0.2, self.check_rain_parking,
                              clock=Clock(clock_type=ClockType.STEADY_TIME))
        if args.phase == "persistent" and args.carla_map_suffix == "/Town03_Opt":
            # Read-only, single-worker shoulder pre-search. It never requests a
            # Route or mode change; every rain response still revalidates live.
            self.preview_executor = ThreadPoolExecutor(max_workers=1,
                thread_name_prefix="shoulder-preview")
            self.create_timer(1.0, self.refresh_shoulder_preview,
                              clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.passenger_port = None
        if getattr(args, 'passenger_simple', False):
            sys.path.insert(0,str(self.log_dir/'gui-weather-deps'))
            from passenger.virtual_service import VirtualSettings
            from passenger.virtual_ros_adapter import VirtualRosPreparation
            from std_msgs.msg import String
            if VirtualSettings.load(Path(__file__).resolve().parents[2]/'config/passenger_virtual_service.yaml').enabled:
                self.passenger_port = VirtualRosPreparation(enabled=True)
                self.passenger_settings = VirtualSettings.load(Path(__file__).resolve().parents[2]/'config/passenger_virtual_service.yaml')
                from passenger.live_data import TimedInputs
                from passenger.live_ros import sample_carla_inputs
                import threading
                self.passenger_inputs=TimedInputs()
                self.passenger_frame_lock=threading.RLock()
                self.passenger_frames={}
                self.passenger_sampler_stop=threading.Event()
                # Reuse the existing read-only sampler, not another ROS node.
                sensor_client=carla.Client(args.host,args.port);sensor_client.set_timeout(3.)
                threading.Thread(target=sample_carla_inputs,args=(sensor_client,self.passenger_inputs,self.passenger_sampler_stop,self.passenger_frame_lock,self.passenger_frames),daemon=True).start()
                self.passenger_backend=None;self.passenger_actor_id=None
                self.passenger_cleanup=False

                self.passenger_goal_future = None
                self.passenger_spawn_future = None
                self.passenger_goal_generation = None
                self.passenger_drive_queued = False
                self.passenger_last_status = None
                self.passenger_onboard = False
                self.passenger_leg = None
                self.passenger_ui_iteration = int(self.iteration_state().get('iteration') or 0)
                self.passenger_native_route = None
                self.passenger_native_route_at = 0.
                self.passenger_status_pub = self.create_publisher(String, '/interactive/passenger/status', 10)
                self.create_subscription(String, '/interactive/passenger/request', self.on_passenger_request, 10)
                self.create_subscription(String, '/interactive/passenger/cancel', self.on_passenger_cancel, 10)
                route_topic='/planning/mission_planning/route'
                modified_goal_topic='/planning/scenario_planning/modified_goal'
                path_topic='/planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id'
                self.create_subscription(LaneletRoute,route_topic,self.on_passenger_native_route,latched)
                self.create_subscription(PoseWithUuidStamped,modified_goal_topic,
                    self.on_passenger_modified_goal,qos_profile_sensor_data)
                self.create_subscription(PathWithLaneId,path_topic,
                    self.on_passenger_behavior_path,qos_profile_sensor_data)
                self.passenger_last_path_endpoint=None
                self.write_json('passenger-recording.json',dict(
                    state='SUBSCRIPTIONS_REGISTERED',
                    topics={topic:self.count_publishers(topic)
                            for topic in (route_topic,modified_goal_topic,path_topic)},
                    event_log='session-events.jsonl',
                    drive_trace_pattern='*-drive-trace.jsonl'))
                self.create_timer(.2, self.check_passenger_goal, clock=Clock(clock_type=ClockType.STEADY_TIME))
                self.log('passenger_simple_ready', enabled=True, npc_enabled=True, dropoff_enabled=True, original_goal_required=False, route_path='existing_on_goal_then_gui_drive')
        self.log("manager_started", phase=args.phase, lanelets=len(self.lanelets.lanelets),
                 connected_parking_lanelets=len(self.lanelets.connected_parking))
        attest_manager(self.log_dir)
        self.front_vehicle_adapter = None
        front_config = getattr(args, 'front_vehicle_response_config', None)
        if front_config:
            sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))
            from front_vehicle_response.policy import load_policy_config
            config = load_policy_config(front_config)
            if config.get('enabled') is True:
                from front_vehicle_response.ros_adapter import FrontVehicleRosAdapter
                self.front_vehicle_adapter = FrontVehicleRosAdapter(self, config)
            else:
                self.write_json('front-vehicle-response-status.json', {
                    'state': 'DISABLED', 'config': str(front_config)})

    def reset_taxi_ui_for_new_iteration(self):
        """Reset presentation state after a new Start has been applied."""
        iteration_state = self.iteration_state()
        iteration = int(iteration_state.get('iteration') or 0)
        if (iteration <= getattr(self, 'passenger_ui_iteration', iteration) or
                iteration_state.get('phase') != 'READY_FOR_GOAL'):
            return
        self.passenger_ui_iteration = iteration
        from std_msgs.msg import String
        payload = json.dumps({
            'state': 'UI_RESET', 'ui_reset': True, 'iteration': iteration,
            'reason': 'START_APPLY_COMPLETED'}, sort_keys=True)
        self.passenger_status_pub.publish(String(data=payload))
        self.log('taxi_ui_reset', iteration=iteration, reason='START_APPLY_COMPLETED')

    def passenger_destination_id(self, request):
        """Letter (in the order the user picked) of the destination being served."""
        if not request or getattr(self, 'passenger_leg', None) not in ('waypoint', 'dropoff'):
            return None
        plan = getattr(self, 'passenger_nearest_destination_plan', None)
        if plan and plan.get('request_id') == request['request_id']:
            return plan.get('current_id')
        # Several destinations: the visiting order is not chosen yet.
        return None if request.get('waypoints') else 'A'

    def passenger_status(self, state, **fields):
        from std_msgs.msg import String
        request = self.passenger_port.request if self.passenger_port else None
        request_id=fields.pop('request_id',None)
        row = dict(state=state, request_id=request_id or (request['request_id'] if request else None),
            passenger_onboard=bool(getattr(self, 'passenger_onboard', False)),
            passenger_leg=getattr(self, 'passenger_leg', None),
            npc_cleanup_pending=bool(getattr(self, 'passenger_cleanup', False)),
            destination_id=self.passenger_destination_id(request))
        row.update(fields)
        if state == 'DRIVING' and row['passenger_onboard'] and row['passenger_leg'] == 'dropoff':
            forward = getattr(getattr(self, 'gui_weather_runtime', None), 'forward', None)
            row['weather_departure_ready'] = (getattr(self, 'passenger_door_sequence', None) is None
                                              and (not forward or forward['step'] == 'passenger_stop_active'))
        if state == 'CANCELLED':
            spawn_future = getattr(self, 'passenger_spawn_future', None)
            spawn_pending = spawn_future is not None and not spawn_future.done()
            row.setdefault('npc_cleanup_confirmed',
                not bool(getattr(self, 'passenger_cleanup', False)) and not spawn_pending and
                getattr(self, 'passenger_actor_id', None) is None and
                not bool(getattr(self, 'passenger_onboard', False)))
        payload = json.dumps(row, sort_keys=True)
        if payload != self.passenger_last_status:
            self.passenger_status_pub.publish(String(data=payload))
            self.log('passenger_goal', **row)
            self.write_json('passenger-simple-status.json', dict(row, wall=time.time()))
            self.passenger_last_status = payload

    def passenger_pull_over_stop_display(self,candidate,scope,route_uuid,proof):
        """Present an EXISTING completion proof; no Route/mode/mission writes."""
        try:
            from copy import copy
            if (not proof or not proof[0].stable_physical_stop or proof[1].scope!=scope or
                    str(proof[1].lanelet_id)!=str(candidate.lanelet_id)):
                return
            # Separate window/state: display refresh must not mutate the
            # boarding completion checker or compete with its pending result.
            checker=copy(self.passenger_completion)
            checker.window=deepcopy(checker.window)
            record=dict(candidate=candidate,scope=scope,route_uuid=route_uuid,
                road=str(self.passenger_native_route.segments[-1].preferred_primitive.id),
                checker=checker,pending=None)
            self.passenger_pull_over_display=record
            # Caller holds CoordinatorDoorScope: defer file publication until
            # the timer runs OUTSIDE that lock (never nest Coordinator locks).
            record['initial_proof']=proof
        except Exception as error:
            self.log('passenger_pull_over_display_unavailable',reason=str(error))

    def write_passenger_pull_over_display(self,record,proof):
        scope=record['scope'];state=self.mode_coordinator.snapshot()
        if (state['epoch']!=scope.epoch or state['state']!='HOLD' or
                not state.get('confirmed') or state.get('pending')):
            raise RuntimeError('STOP_DISPLAY_CONTEXT_CHANGED')
        candidate=record['candidate'];strategy=candidate.stop_strategy
        if strategy not in ('SHOULDER_STOP','RIGHTMOST_LANE_STOP'):return
        parked='SHOULDER_PARKED' if strategy=='SHOULDER_STOP' else 'RIGHTMOST_LANE_STOP'
        weather='RAIN' if self.world.get_weather().precipitation>=self.args.rain_threshold else 'NORMAL'
        self.write_json('passenger-pull-over-status.json',dict(scope='PASSENGER_PULL_OVER',
            mission_id=scope.mission_id,passenger_request_id=scope.request_id,epoch=scope.epoch,
            coordinator_epoch=state['epoch'],coordinator_state=state['state'],
            coordinator_confirmed=state['confirmed'],current_state=parked,parking_status=parked,
            body_check='N/A' if record['checker'].body_margin is None else 'PASS',stop_status='CONFIRMED',stop_strategy=strategy,weather=weather,
            selected_shoulder=str(candidate.lanelet_id) if strategy=='SHOULDER_STOP' else '',
            current_lanelet=str(candidate.lanelet_id),candidate_count=1 if strategy=='SHOULDER_STOP' else 0,
            candidate_index=1,candidate_computation_complete=True,route_uuid=record['route_uuid'],
            route_status='ACCEPTED',path_status='VALIDATED',drive_status='STOPPED',
            recovery_status='N/A',rightmost_lane_status='CONFIRMED' if strategy=='RIGHTMOST_LANE_STOP' else 'N/A',
            failure_reason='',proof_frame=proof[0].frame,proof_source=proof[1].source,wall=time.time()))

    def refresh_passenger_pull_over_display(self):
        record=getattr(self,'passenger_pull_over_display',None)
        if record is None:return
        try:
            from types import SimpleNamespace
            from passenger.live_data import completion_input
            scope=record['scope'];state=self.mode_coordinator.snapshot()
            status=json.loads(self.passenger_last_status or '{}')
            if (state['epoch']!=scope.epoch or state['state']!='HOLD' or not state.get('confirmed') or
                    state.get('pending') or status.get('request_id')!=scope.request_id or
                    status.get('state') in ('BLOCKED','CANCELLED')):
                raise RuntimeError('STOP_DISPLAY_CONTEXT_CHANGED')
            frame=self.passenger_frame()
            if frame['route_uuid']!=record['route_uuid']:raise RuntimeError('STOP_DISPLAY_ROUTE_CHANGED')
            initial=record.pop('initial_proof',None)
            if initial is not None and 0<=time.monotonic()-initial[0].observed_at<1.:
                self.write_passenger_pull_over_display(record,initial)
            pending=record['pending']
            if pending is None:
                sample=completion_input(scope,frame,frame.get('stop_odom'),frame.get('stop_debug'))
                record['pending']=(self.preview_executor.submit(record['checker'].physical_evidence,
                    scope,SimpleNamespace(candidate=record['candidate']),record['route_uuid'],record['road'],sample),frame)
                return
            future,checked_frame=pending
            if not future.done():return
            record['pending']=None;proof=future.result()
            if not 0<=time.monotonic()-checked_frame['received_at']<1.:
                raise RuntimeError('STOP_DISPLAY_INPUT_STALE')
            if proof is not None:self.write_passenger_pull_over_display(record,proof)
        except Exception as error:
            # UI only: discard stale evidence, never cancel/stop a mission.
            if str(error) in ('STOP_DISPLAY_CONTEXT_CHANGED','STOP_DISPLAY_ROUTE_CHANGED','Passenger world/Ego changed'):
                self.passenger_pull_over_display=None
            else:
                record['pending']=None;record['checker'].window.reset()
            (self.log_dir/'passenger-pull-over-status.json').unlink(missing_ok=True)
            self.log('passenger_pull_over_display_unavailable',reason=str(error))

    def on_passenger_native_route(self, message):
        self.passenger_inputs.put('route',message)
        self.passenger_native_route = message
        self.passenger_native_route_at = time.monotonic()
        self.log_passenger_goal_pose('passenger_route_goal_observed',message,message.goal_pose)

    def passenger_modified_goal_publisher(self,message_info):
        """Bind modified_goal evidence to the discovered BPP DDS endpoint GID."""
        topic='/planning/scenario_planning/modified_goal'
        expected_name='behavior_path_planner'
        expected_namespace='/planning/scenario_planning/lane_driving/behavior_planning'
        try:
            import hashlib
            publisher_gid=bytes(message_info.publisher_gid)
            if not publisher_gid or not any(publisher_gid):return None
            matches=[endpoint for endpoint in self.get_publishers_info_by_topic(topic)
                if bytes(endpoint.endpoint_gid)==publisher_gid]
            if len(matches)!=1:return None
            endpoint=matches[0]
            namespace=endpoint.node_namespace.rstrip('/') or '/'
            if endpoint.node_name!=expected_name or namespace!=expected_namespace:return None
            return dict(topic=topic,node_name=endpoint.node_name,
                node_namespace=namespace,
                publisher_gid_sha256=hashlib.sha256(publisher_gid).hexdigest())
        except (AttributeError,TypeError,ValueError,RuntimeError):
            return None

    def on_passenger_modified_goal(self,message,message_info):
        source=self.passenger_modified_goal_publisher(message_info)
        result='UNTRUSTED_PUBLISHER'
        if source is not None:
            try:
                from route_ownership import RouteOwnership
                result=RouteOwnership(self.mode_coordinator).observe_modified_goal(message,source)
            except Exception as error:
                result='REJECTED:'+str(error)
        self.log('passenger_modified_goal_ownership_evidence',
            outcome=result,source=source,
            route_uuid=bytes(message.uuid.uuid).hex(),
            stamp_sec=message.header.stamp.sec,
            stamp_nanosec=message.header.stamp.nanosec)
        self.log_passenger_goal_pose('passenger_modified_goal_observed',message,message.pose)

    def on_passenger_behavior_path(self,message):
        request=self.passenger_port.request
        generation=self.passenger_goal_generation
        route=self.passenger_native_route
        if (not request or generation is None or generation!=self.goal_generation
                or route is None or self.passenger_native_route_at<self.passenger_route_since
                or not message.points or message.header.frame_id!=route.header.frame_id
                or not any(route.uuid.uuid)):
            return
        path_stamp=(message.header.stamp.sec,message.header.stamp.nanosec)
        route_stamp=(route.header.stamp.sec,route.header.stamp.nanosec)
        if path_stamp<route_stamp:return
        point=message.points[-1]
        pose=point.point.pose
        route_uuid=bytes(route.uuid.uuid).hex()
        yaw=quaternion_yaw(pose.orientation)
        key=(request['request_id'],generation,route_uuid,route_stamp,
             pose.position.x,pose.position.y,pose.position.z,yaw,tuple(point.lane_ids))
        if key==self.passenger_last_path_endpoint:return
        self.passenger_last_path_endpoint=key
        # PathWithLaneId carries no UUID. This association records the active
        # Route observed at receipt and both stamps for later cross-checking.
        self.log('passenger_behavior_path_end_observed',request_id=request['request_id'],
            generation=generation,target=self.passenger_leg,observed_route_uuid=route_uuid,
            route_stamp_sec=route_stamp[0],route_stamp_nanosec=route_stamp[1],
            stamp_sec=path_stamp[0],stamp_nanosec=path_stamp[1],frame_id=message.header.frame_id,
            lanelet_ids=list(point.lane_ids),x=pose.position.x,y=pose.position.y,
            z=pose.position.z,yaw_rad=yaw)

    def log_passenger_goal_pose(self,event,message,pose):
        request=self.passenger_port.request
        generation=self.passenger_goal_generation
        if not request or generation is None or generation!=self.goal_generation:
            return
        route_uuid=bytes(message.uuid.uuid).hex()
        if not any(message.uuid.uuid):
            return
        # Keep the producer's UUID and stamp even if the updated Route has
        # yet to reach this subscriber. These records carry no approval.
        candidate=self.passenger_candidate
        self.log(event,request_id=request['request_id'],generation=generation,
            target=self.passenger_leg,route_uuid=route_uuid,frame_id=message.header.frame_id,
            stamp_sec=message.header.stamp.sec,stamp_nanosec=message.header.stamp.nanosec,
            lanelet_id=candidate.lanelet_id if candidate else None,
            x=pose.position.x,y=pose.position.y,z=pose.position.z,yaw_rad=quaternion_yaw(pose.orientation))

    def resume_pickup_after_weather(self):
        """Repeat the passenger call that rain interrupted before boarding."""
        from types import SimpleNamespace
        from uuid import uuid4
        from passenger.weather_handoff import settled
        retry=self.passenger_weather_retry
        recovery=self.gui_weather_runtime
        state=self.mode_coordinator.snapshot()
        if self.iteration_state().get('iteration')!=retry['iteration'] or retry['attempts']>=3:
            self.passenger_weather_retry=None;return
        if (self.world.get_weather().precipitation>=self.args.rain_threshold
                or recovery.forward or recovery.recovery or not settled(state)
                or state['state'] not in ('HOLD','DRIVING')
                or (state.get('weather_mission') or {}).get('phase') not in (None,'COMPLETED','CANCELLED')
                or (self.log_dir/'ui-command.request').exists()
                or time.monotonic()<retry.get('not_before',0.)):
            return
        status=self.log_dir/'ui-command.status'
        text=status.read_text() if status.exists() else ''
        if text.startswith('RUNNING') and not text.startswith('RUNNING drive'):return
        retry['attempts']+=1;retry['not_before']=time.monotonic()+5.
        raw=dict(retry['raw'],request_id=str(uuid4()))
        self.log('passenger_call_resumed_after_weather',request_id=raw['request_id'],attempt=retry['attempts'])
        self.on_passenger_request(SimpleNamespace(data=json.dumps(raw)))
        if self.passenger_port.request is None:self.passenger_weather_retry=retry

    def on_passenger_request(self, message):
        data=None; raw=None; request_id=None; request_accepted=False
        try:
            from passenger.npc import validate_request
            raw=json.loads(message.data)
            request_id=raw.get('request_id') if isinstance(raw,dict) else None
            if isinstance(raw,dict):
                waypoints=raw.get('waypoints')
                self.log('passenger_request_received',request_id=request_id,
                    schema_version=raw.get('schema_version'),source=raw.get('source'),
                    pickup=raw.get('pickup'),dropoff=raw.get('dropoff'),
                    waypoints_present='waypoints' in raw,
                    waypoints_count=len(waypoints) if isinstance(waypoints,list) else None)
            data = validate_request(raw)
            if data['request_id'] in self.passenger_port.seen:
                return
            if self.passenger_port.request is not None:
                raise RuntimeError('Cancel the current passenger request first')
            if getattr(self,'passenger_door_sequence',None) is not None:
                raise RuntimeError('Previous Passenger door sequence has not finished')
            if (self.gui_weather_runtime.forward or {}).get('passenger_request'):
                raise RuntimeError('Previous Passenger Planner profile has not been restored')
            if (self.passenger_cleanup or self.passenger_goal_future is not None and not self.passenger_goal_future.done()
                    or self.passenger_spawn_future is not None and not self.passenger_spawn_future.done()):
                raise RuntimeError('Previous Passenger cleanup/search is still finishing')
            self.assert_no_rain_autonomous_inflight()
            if self.world.get_weather().precipitation >= self.args.rain_threshold:
                raise RuntimeError('Rain active; passenger Goal request is blocked')
            start=self.read_json('selected-start-pose.json')
            iteration=self.iteration_state()
            if not start.get('valid') or not iteration.get('iteration') or iteration.get('phase') not in ('READY_FOR_GOAL','STOPPED','ROUTE_SET','DRIVING'):
                raise RuntimeError('Apply a valid Start before Passenger Call')
            self.passenger_port.receive(data, {})
            request_accepted=True
            self.passenger_raw_request=raw;self.passenger_weather_retry=None
            self.write_json('passenger-call.json',dict(request=data,start_iteration=iteration['iteration'],original_goal_required=False,wall=time.time()))
            if getattr(self,'passenger_removal_accepted',False):self.passenger_actor_id=None
            self.passenger_leg='pickup';self.passenger_waypoint_index=0;self.passenger_onboard=False
            self.passenger_nearest_destination_plan=None
            self.passenger_scope=None;self.passenger_candidate=None;self.passenger_completion=None
            self.passenger_removal_frame=None;self.passenger_route_uuid=None
            self.passenger_closed_d_route=None
            self.passenger_pickup_stop=None
            self.passenger_departure_stop=None
            self.passenger_rejected_shoulders=set()
            self.passenger_removal_accepted=False
            self.passenger_arrival_supervisor=None
            self.passenger_stop_future=None

            self.passenger_goal_generation = None
            self.passenger_drive_queued = False
            self.passenger_deadline = time.monotonic()+120.
            self.passenger_goal_future = None
            self.passenger_spawn_future = None
            import threading
            self.passenger_search_cancel = threading.Event()
            epoch = self.mode_coordinator.ticket()
            self.passenger_expected_epoch = epoch+1
            # Use the existing GUI HOLD action, including its session phase
            # update and physical STOP observer, before the existing GUI Drive.
            status=self.log_dir/'ui-command.status'
            if status.exists() and status.read_text().startswith('RUNNING') and not status.read_text().startswith('RUNNING drive'):
                raise RuntimeError('Another GUI action is running')
            with (self.log_dir/'ui-command.request').open('x') as output:
                output.write('hold\n')
            self.passenger_status('STOP_REQUESTED',target='pickup',original_goal_required=False)
        except Exception as error:
            if request_accepted and isinstance(data,dict):self.passenger_port.cancel(data['request_id'],str(error))
            self.passenger_status('BLOCKED',request_id=request_id,
                request_accepted=False,request_rejected=True,reason=str(error))

    def on_passenger_cancel(self, message):
        try:
            key = json.loads(message.data)['request_id']
            if not self.passenger_port.request:
                retry=getattr(self,'passenger_weather_retry',None)
                if retry and retry['raw'].get('request_id')==key:self.passenger_weather_retry=None
                if self.passenger_backend and self.passenger_actor_id is not None and self.passenger_backend.owned.get(str(self.passenger_actor_id),{}).get('request_id')==key:
                    self.passenger_cleanup=True
                    self.gui_mode_adapter.stop(ChangeOperationMode.Request(),ChangeOperationMode.Response())
                return
            if self.passenger_port.request['request_id'] != key:return
            self.passenger_search_cancel.set()
            self.passenger_port.cancel(key)
            self.passenger_cleanup=self.passenger_actor_id is not None and not getattr(self,'passenger_removal_accepted',False)
            # User cancellation uses the existing guarded STOP. No B restoration.
            self.gui_mode_adapter.stop(ChangeOperationMode.Request(),ChangeOperationMode.Response())
            self.passenger_status('CANCELLED', request_id=key, automatic_resume=False)
        except Exception as error:self.passenger_status('BLOCKED', reason=str(error))

    def announce_passenger_cancel_settled(self):
        """Repeat CANCELLED once the passenger NPC is gone, so the taxi lamp returns to vacant."""
        last = json.loads(self.passenger_last_status or '{}')
        if last.get('state') == 'CANCELLED' and not last.get('npc_cleanup_confirmed'):
            self.passenger_status('CANCELLED', request_id=last.get('request_id'),
                **{key: last[key] for key in ('automatic_resume', 'reason') if key in last})

    def select_passenger_goal(self, data):
        # For multi-destination calls, reuse the existing validated stop
        # selector and directional Lanelet Dijkstra at every leg. A single
        # destination remains on the original P->D path unchanged.
        if (self.passenger_leg in ('waypoint', 'dropoff') and
                getattr(self, 'passenger_pickup_stop', None) is not None):
            plan = getattr(self, 'passenger_nearest_destination_plan', None)
            count = (len(plan.get('destinations', {})) if plan and
                     plan.get('request_id') == data['request_id'] else
                     len(data.get('waypoints', [])) + 1)
            if count >= 2 and (not plan or plan.get('remaining_ids')):
                return self.select_nearest_destination_goal(data)
        return self._select_passenger_goal_for_target(data, None)

    def _select_passenger_goal_for_target(self, data, target_override):
        # Existing catalog/detector generate goals; existing Goal callback below
        # performs the SAME validations and requests as RViz. No new planner.
        import yaml
        from types import SimpleNamespace
        from route_goal_identity import shoulder_sites_for_identity
        from passenger.targeted_shoulder_catalog import PassengerTargetedShoulderCatalog
        from passenger.virtual_meeting_point_selection import actor_origin
        from passenger.native_geometry import passenger_road_graph
        from passenger.rightmost_stop import target_stop_candidates
        from pull_over.automatic_selection import AutomaticShoulderSelector
        from pull_over.rightmost_lane import RightmostLaneDetector
        from pull_over.rightmost_scene import validate_stop_scene
        root=Path(__file__).resolve().parents[2]
        cfg=yaml.safe_load((root/'config/pull_over_selection.yaml').read_text())
        if self.preview_selector is None:
            self.preview_selector=AutomaticShoulderSelector(self.args.map_path,root/cfg['coverage_csv'],max_shoulder_route_distance_m=cfg.get('max_shoulder_route_distance_m'))
        selector=self.preview_selector
        sites=shoulder_sites_for_identity(str(self.args.map_path),selector.map.sha256)
        catalog=PassengerTargetedShoulderCatalog(selector,sites,centerline=True)
        scope=SimpleNamespace(map_sha256=sites.shoulders.sha256,vehicle_sha256=sites.shoulders.vehicle_sha256)
        target=(tuple(float(target_override[k]) for k in ('x','y','z'))
                if target_override is not None else self.passenger_target_pose(data))
        if self.passenger_leg=='pickup' and self.passenger_actor_id is not None:
            ground=self.passenger_backend.resolved_pickup_ground(self.passenger_actor_id,data['request_id'])
            if ground is not None:target=tuple(ground)
        self.passenger_sites=sites
        deadline=time.monotonic()+30.;cancel=self.passenger_search_cancel
        rejections=[]
        def reject(candidate,reason):
            rejections.append(dict(candidate=candidate.key,lanelet_id=candidate.lanelet_id,
                strategy=candidate.stop_strategy,pose=candidate.rear_axle_pose,reason=str(reason)))
        def usable(candidate):
            x,y,z,yaw=candidate.rear_axle_pose
            if math.dist(actor_origin(candidate.rear_axle_pose),target)>50.:return None
            message=PoseStamped();message.header.frame_id='map'
            message.pose.position.x=x;message.pose.position.y=y;message.pose.position.z=z
            message.pose.orientation.z=math.sin(yaw/2);message.pose.orientation.w=math.cos(yaw/2)
            try:
                try:
                    record=self.validate(message.pose,'goal')
                except ValueError as error:
                    diagnostic=getattr(error,'validation_diagnostics',{})
                    rejected=diagnostic.get('rejected',[])
                    if (candidate.stop_strategy!='RIGHTMOST_LANE_STOP' or len(rejected)!=1
                            or str(rejected[0]['lanelet_id'])!=str(candidate.lanelet_id)
                            or rejected[0]['reason']!='GOAL_SURFACE_MISMATCH'):
                        raise
                    message.pose.position.z=rejected[0]['surface_z_m']
                    record=self.validate(message.pose,'goal')
                    self.log('passenger_rightmost_goal_surface_projected',
                             lanelet_id=candidate.lanelet_id,requested_z_m=z,
                             map_z_m=message.pose.position.z)
                validate_stop_scene(self.world,(x,y,yaw),message.pose.position.z,
                                    self.args.map_path,minimum_clearance_m=0)
                message,record=self.fit_normal_road_goal(message,record)
                self.validate_goal_route(record)
                return message,dict(candidate=candidate.key,lanelet_id=candidate.lanelet_id,
                    route_lanelet_id=int(record['validation']['lanelet_id']),
                    strategy=candidate.stop_strategy,goal=record['ros'],
                    distance_m=math.dist(actor_origin(candidate.rear_axle_pose),target)),candidate
            except (ValueError,RuntimeError)as error:
                reject(candidate,error)
                return None
        rejected=getattr(self,'passenger_rejected_shoulders',set())
        options=list(catalog.candidates(target,50.,scope,cancel,deadline)) if len(rejected)<4 else []
        def door_distance(c):
            # Centre of the rear-right door opening, 0.7 m ahead of the rear axle.
            x,y,_,yaw=c.rear_axle_pose
            return math.hypot(x+.7*math.cos(yaw)+math.sin(yaw)-target[0],
                              y+.7*math.sin(yaw)-math.cos(yaw)-target[1])
        if options:
            # Also propose the stop that puts this door level with the passenger.
            yaw=min(options,key=door_distance).rear_axle_pose[3]
            level=(target[0]-.7*math.cos(yaw),target[1]-.7*math.sin(yaw),target[2])
            options+=list(catalog.candidates(level,50.,scope,cancel,deadline))
            if self.passenger_leg=='pickup':
                # And one 2.2 m short of it, for someone standing within the door swing.
                short=(level[0]-2.2*math.cos(yaw),level[1]-2.2*math.sin(yaw),level[2])
                options+=list(catalog.candidates(short,50.,scope,cancel,deadline))
        # Pulling over needs about 20 m of shoulder before the stop. Less, and the
        # Goal Planner finds no path and the car waits on the road for ever.
        run_in=20.;shoulders=sites.shoulders
        for lid in sorted({str(c.lanelet_id) for c in options}):
            before=shoulders.shoulder_before(lid)
            if before<run_in:
                reachable=shoulders.at_station(lid,run_in+.3-before)
                if reachable is not None:
                    options+=list(catalog.candidates(reachable,50.,scope,cancel,deadline))
        options=[c for c in options if run_in<=shoulders.shoulder_before(str(c.lanelet_id))
                 +shoulders.along(c.lanelet_id,c.rear_axle_pose[:2])[1]]
        def clear_of_passenger(c):
            # Someone waiting on the shoulder itself: stop 2 m short, never beside or past them.
            x,y,_,yaw=c.rear_axle_pose
            # On the shoulder itself measure along it: in a bend the straight test
            # below sees them beside the car although they stand in its path.
            offset,there=sites.shoulders.along(c.lanelet_id,target)
            if offset<=.948+.8 and there-sites.shoulders.along(c.lanelet_id,(x,y))[1]<4.02+2.:return False
            if offset<=.948+.8:return True
            dx,dy=target[0]-x,target[1]-y
            ahead=dx*math.cos(yaw)+dy*math.sin(yaw);side=-dx*math.sin(yaw)+dy*math.cos(yaw)
            # RR_DOOR_NEARBY_ACTOR refuses to open within about 1.65 m of this point.
            return (abs(side)>.948+.8 or ahead>=4.02+2.) and math.hypot(ahead-.7,side+1.6)>=1.9
        if self.passenger_leg=='pickup':options=[c for c in options if clear_of_passenger(c)] or options
        # Read when the Goal window is set: never let the planner slide toward them.
        self.passenger_on_shoulder=(self.passenger_leg=='pickup' and any(
            sites.shoulders.along(c.lanelet_id,target)[0]<=.948+.8 for c in options))
        for c in sorted(options,key=door_distance):
            if c.lanelet_id in rejected:continue
            if cancel.is_set()or time.monotonic()>=deadline:raise RuntimeError('Passenger search cancelled/timed out')
            result=usable(c)
            if result:return result
        if cancel.is_set()or time.monotonic()>=deadline:raise RuntimeError('Passenger shoulder result incomplete')
        detector=RightmostLaneDetector(passenger_road_graph(self.args.map_path))
        self.passenger_rightmost_detector=detector
        road_candidates=target_stop_candidates(detector,target,scope,50.,cancel=cancel,
            deadline=deadline,clock=time.monotonic)
        for c in sorted(road_candidates,key=door_distance):
            if cancel.is_set() or time.monotonic()>=deadline:break
            result=usable(c)
            if result:return result
        incomplete=cancel.is_set() or time.monotonic()>=deadline
        self.log('passenger_goal_search_exhausted',request_id=data['request_id'],target=self.passenger_leg,
                 complete=not incomplete,rejections=rejections)
        if incomplete:raise RuntimeError('Passenger Goal search cancelled/timed out')
        reason='; '.join(dict.fromkeys(row['reason'] for row in rejections[-3:]))
        raise PassengerGoalUnavailable('No existing validated Goal within 50m: '+(reason or 'no candidates'))

    @staticmethod
    def _passenger_lane_options(graph, sites, route_lanelet_id):
        lane_id=int(route_lanelet_id)
        if lane_id in graph.lanelets:
            return [lane_id]
        # A shoulder stop's Route terminates on its explicitly adjacent road.
        # Do not snap to an arbitrary nearest road or ignore travel direction.
        inventory=getattr(sites,'shoulders',sites)
        row=inventory.rows.get(str(lane_id))
        if row is None:
            return []
        return sorted({int(value) for value in row.get('adjacent_roads', [])
                       if int(value) in graph.lanelets})

    def _passenger_directed_distance(self, graph, start_lane, start_xy, goal_lane, goal_xy):
        from dynamic_routing.lanelet_graph import dijkstra
        from dynamic_routing.route_geometry import project, length
        from types import SimpleNamespace
        start_lane=int(start_lane);goal_lane=int(goal_lane)
        if start_lane not in graph.lines or goal_lane not in graph.lines:
            return None, [], 0.0
        first=graph.lines[start_lane];last=graph.lines[goal_lane]
        first_projection=project(first,start_xy);last_projection=project(last,goal_xy)
        if first_projection is None or last_projection is None:
            return None, [], 0.0
        start_station=first_projection[1];goal_station=last_projection[1]
        if start_lane==goal_lane:
            distance=goal_station-start_station
            return (max(0.0,distance) if distance >= -0.01 else None),([start_lane] if distance>=-0.01 else []),0.0
        # Existing Dijkstra sums complete Lanelet lengths. Adjust only the
        # first/last Lanelet entry costs so its same directed search measures
        # from the actual pickup stop to the projected actual stop goal.
        penalties={start_lane:-start_station,
                   goal_lane:goal_station-length(last)}
        # Blocked roads and live traffic weigh on the order as on the route.
        blocked,traffic=getattr(self,'passenger_order_costs',(set(),{}))
        costs=SimpleNamespace(blocked=blocked-{start_lane,goal_lane},
            penalty=lambda lane:penalties.get(lane,0.0)+traffic.get(lane,0.0))
        path,distance,elapsed_ms=dijkstra(graph,start_lane,goal_lane,costs)
        if not path or not math.isfinite(distance):
            return None,path,elapsed_ms
        return max(0.0,distance),path,elapsed_ms

    def select_nearest_destination_goal(self, data):
        """Choose the nearest remaining validated stop using directed Dijkstra."""
        import yaml
        from dynamic_routing.lanelet_graph import LaneletGraph
        request_id=data['request_id']
        plan=getattr(self,'passenger_nearest_destination_plan',None)
        if not plan or plan.get('request_id')!=request_id:
            poses=[dict(row) for row in data.get('waypoints',[])]+[dict(data['dropoff'])]
            if len(poses)<2:
                raise PassengerGoalUnavailable('NEAREST_SELECTION_REQUIRES_MULTIPLE_DESTINATIONS')
            destinations={chr(ord('A')+index):pose for index,pose in enumerate(poses)}
            pickup=self.passenger_pickup_stop
            if pickup is None or self.passenger_pickup_actual_pose is None:
                self.log('passenger_nearest_destination_selection_failed',request_id=request_id,
                    reason='ACTUAL_PICKUP_STOP_UNAVAILABLE')
                raise PassengerGoalUnavailable('ACTUAL_PICKUP_STOP_UNAVAILABLE')
            plan=dict(request_id=request_id,destinations=destinations,
                remaining_ids=list(destinations),visited_ids=[],current_id=None,
                source_kind='PICKUP',source_lane=int(pickup[1]),
                source_pose=tuple(self.passenger_pickup_actual_pose),selections=[],
                route_applied_targets=[])
        if not plan.get('remaining_ids'):
            raise PassengerGoalUnavailable('NO_UNVISITED_DESTINATIONS')
        try:
            graph=LaneletGraph(str(self.args.map_path))
            config_path=Path(__file__).resolve().parents[2]/'config/dynamic_routing.yaml'
            config=yaml.safe_load(config_path.read_text(encoding='utf-8'))['dynamic_routing']
            excluded={tuple(map(int,pair)) for pair in config.get('excluded_transitions',[])}
            graph.edges={source:[target for target in targets if (source,target) not in excluded]
                         for source,targets in graph.edges.items()}
            source_lane=int(plan['source_lane'])
            if source_lane not in graph.lanelets:
                raise RuntimeError('CURRENT_STOP_ROUTE_TERMINAL_NOT_A_ROAD_LANELET')
            # Reuse the same Passenger goal selector and all of its scene,
            # surface, footprint and native-route checks for every destination.
            destinations=plan['destinations']
            remaining=list(plan['remaining_ids'])
            goal_results={};selection_failures={}
            for key in remaining:
                try:
                    goal_results[key]=self._select_passenger_goal_for_target(
                        data,destinations[key])
                except (PassengerGoalUnavailable,RuntimeError,ValueError) as error:
                    selection_failures[key]=str(error)
            if selection_failures:
                raise RuntimeError('DESTINATION_STOP_CANDIDATE_UNAVAILABLE: '+
                    json.dumps(selection_failures,sort_keys=True))
            sites=getattr(self,'passenger_sites',None)
            if sites is None:
                raise RuntimeError('VALIDATED_PULL_OVER_CANDIDATES_UNAVAILABLE')
            stop_candidates={key:value[2] for key,value in goal_results.items()}
            lane_options={key:self._passenger_lane_options(graph,sites,
                goal_results[key][1]['route_lanelet_id']) for key in remaining}
            for key in remaining:
                if not lane_options[key]:
                    raise RuntimeError('STOP_CANDIDATE_HAS_NO_DIRECTIONAL_ROAD_CONNECTION:'+key)
            source_xy=tuple(plan['source_pose'][:2])
            live=self.read_json('dynamic-routing/status.json') or {}
            self.passenger_order_costs=({int(lane) for lane in live.get('blocked_lanelets') or []},
                {int(lane):float(cost) for lane,cost in (live.get('traffic_cost_by_lanelet') or {}).items()})
            source_to={};unreachable={}
            for key in remaining:
                choices=[]
                elapsed_values=[]
                for target_lane in lane_options[key]:
                    amount,path,elapsed=self._passenger_directed_distance(graph,source_lane,
                        source_xy,target_lane,stop_candidates[key].rear_axle_pose[:2])
                    elapsed_values.append(elapsed)
                    if amount is not None:
                        choices.append((amount,target_lane,path,elapsed))
                if not choices:
                    unreachable[key]=dict(reason='NO_DIRECTIONAL_LANELET_PATH',
                        search_ms=max(elapsed_values,default=0.0))
                    continue
                source_to[key]=min(choices,key=lambda item:(item[0],item[1]))
            # Compare every visiting order (at most 4! = 24). Taking the nearest
            # stop first can make the whole trip much longer.
            legs={}
            for origin in remaining:
                for target in remaining:
                    if target==origin:continue
                    amounts=[self._passenger_directed_distance(graph,from_lane,
                        stop_candidates[origin].rear_axle_pose[:2],to_lane,
                        stop_candidates[target].rear_axle_pose[:2])[0]
                        for from_lane in lane_options[origin] for to_lane in lane_options[target]]
                    amounts=[amount for amount in amounts if amount is not None]
                    if amounts:legs[origin,target]=min(amounts)
            orders=[(source_to[order[0]][0]+sum(legs[pair] for pair in zip(order,order[1:])),order)
                for order in itertools.permutations(remaining) if order[0] in source_to
                and all(pair in legs for pair in zip(order,order[1:]))]
            if not orders:
                raise RuntimeError('DIJKSTRA_NO_COMPLETE_VISITING_ORDER: '+
                    json.dumps(unreachable,sort_keys=True))
            total_cost,visiting_order=min(orders)
            first=visiting_order[0]
            onward_distances={target:legs[first,target] for target in remaining
                if (first,target) in legs}
            final=len(remaining)==1
            active_pose=destinations[first]
            lanelet_ids={key:goal_results[key][1]['route_lanelet_id'] for key in remaining}
            selection=dict(source_kind=plan['source_kind'],source_pose=list(plan['source_pose']),
                source_lanelet_id=source_lane,remaining_before=remaining,
                distances_m={key:source_to[key][0] if key in source_to else None for key in remaining},
                visiting_order=list(visiting_order),total_cost_m=total_cost,
                lanelet_ids=lanelet_ids,selected=first,final=final,
                onward_distances_m=onward_distances)
            next_plan=dict(plan)
            next_plan['current_id']=first
            next_plan['current_final']=final
            next_plan['last_selection']=selection
            next_plan['selections']=list(plan.get('selections',[]))+[selection]
            self.log('passenger_nearest_destination_selected',request_id=request_id,
                source_kind=plan['source_kind'],source_pose=list(plan['source_pose']),
                source_lanelet_id=source_lane,destinations={key:destinations[key] for key in remaining},
                lanelet_ids=lanelet_ids,distances_m=selection['distances_m'],
                remaining_destinations=remaining,selected_next=first,
                final_dropoff=first if final else None,onward_distances_m=onward_distances,
                actual_route_target=first,
                visiting_order=list(visiting_order),total_cost_m=total_cost,
                route_applied=False,selection='MINIMUM_TOTAL_DIJKSTRA_COST')
            return (*goal_results[first],dict(request_id=request_id,
                active_pose=active_pose,destination_id=first,is_final=final,plan=next_plan))
        except Exception as error:
            self.log('passenger_nearest_destination_selection_failed',request_id=request_id,
                source_pose=list(plan.get('source_pose') or ()),
                remaining_destinations=list(plan.get('remaining_ids') or []),
                reason=str(error),route_applied=False)
            if isinstance(error,PassengerGoalUnavailable):
                raise
            raise PassengerGoalUnavailable('NEAREST_DESTINATION_SELECTION_FAILED: '+str(error)) from error

    def select_nearest_two_destination_goal(self, data):
        """Compatibility name for callers of the original two-stop selector."""
        return self.select_nearest_destination_goal(data)

    def passenger_target_pose(self, data):
        """Return the active stop in the user's specified order."""
        if self.passenger_leg == 'waypoint':
            index=getattr(self,'passenger_waypoint_index',0)
            waypoints=data.get('waypoints',[])
            if not 0 <= index < len(waypoints):
                raise RuntimeError('Passenger waypoint index is outside the requested itinerary')
            pose=waypoints[index]
        else:
            pose=data[self.passenger_leg]
        return tuple(pose[k] for k in ('x','y','z'))

    def passenger_frame(self):
        with self.passenger_frame_lock:frame=self.passenger_frames.get('frame')
        if frame is None or not 0<=time.monotonic()-frame['received_at']<1.:
            raise RuntimeError('Fresh Passenger CARLA snapshot unavailable')
        scope=getattr(self,'passenger_scope',None)
        if scope is not None and (frame['world_id'],frame['ego_id'])!=(scope.world_id,scope.ego_id):
            raise RuntimeError('Passenger world/Ego changed')
        # CARLA and DDS arrive independently. A missing Odometry at snapshot
        # capture is not permanent: use the now-received sample for THAT same
        # simulator time, never a future stamp or an invented STOP observation.
        frame=dict(frame)
        if frame.get('stop_odom') is None:
            frame['stop_odom']=self.passenger_inputs.preceding('odom',frame['sim_time'])
        if frame.get('stop_debug') is None:
            frame['stop_debug']=self.passenger_inputs.latest('debug')
        return frame

    def stationary_shoulder(self, position):
        """Identify the current shoulder from a verified stationary rear-axle pose."""
        from dynamic_routing.route_geometry import project
        from pull_over.shoulder_segments import map_inventory
        matches = []
        for lanelet_id, row in map_inventory(self.args.map_path).rows.items():
            if not row['adjacent_roads'] or not point_in_polygon(
                    position.x, position.y, row['polygon']):
                continue
            surface = project(row['centre'], (position.x, position.y))
            if surface and abs(surface[3][2] - position.z) <= 0.5:
                matches.append(lanelet_id)
        return matches[0] if len(matches) == 1 else None

    def passenger_stop_safety(self):
        # Same observation binding used by live_execution; CoordinatorDoorScope
        # supplies actual locked epoch/HOLD, never a fabricated confirmation.
        from passenger.door_controller import DoorSafety
        f=self.passenger_frame();odom=f.get('stop_odom')
        scope=self.passenger_scope
        return DoorSafety(scope.session_id,f['world_id'],f['ego_id'],scope.epoch,f['frame'],f['received_at'],
            stop_mode_confirmed=f['stable_stop'],physical_stop_confirmed=f['stable_stop'],
            speed_mps=f['speed_mps'],odom_speed_mps=odom[0].twist.twist.linear.x if odom else math.inf,
            brake=f['control']['brake'],throttle=f['control']['throttle'])

    def passenger_spawn(self,data,state):
        from passenger.virtual_service import VirtualScope
        from passenger.virtual_carla_npc import CarlaStationaryNpcBackend
        from passenger.door_safety import CoordinatorDoorScope
        from route_ownership import RouteOwnership
        f=self.passenger_frame()
        if not f['stable_stop']:return
        cfg=RouteOwnership(self.mode_coordinator).settings()
        self.passenger_scope=VirtualScope(self.log_dir.name,f['world_id'],f['ego_id'],data['request_id'],
            data['request_id'],self.passenger_port.generation,state['epoch'],cfg['map_sha256'],cfg['vehicle_sha256'])
        backend=CarlaStationaryNpcBackend(self.world,self.world.get_actor(f['ego_id']),
            safety_scope=CoordinatorDoorScope(self.mode_coordinator,self.passenger_stop_safety),
            session_id=self.passenger_scope.session_id,epoch=state['epoch'],directory=self.log_dir/'passenger-npc',
            current_world_id=lambda:self.client.get_world().id,use_mapped_sidewalk=True)
        backend.restore()
        if backend.owned:raise RuntimeError('Existing owned NPC requires cleanup; duplicate spawn refused')
        self.passenger_backend=backend
        self.passenger_actor_id=backend.spawn_stationary(data,self.passenger_scope,cancelled=self.passenger_search_cancel)
        if self.passenger_search_cancel.is_set():self.passenger_cleanup=True
        self.passenger_status('STATIONARY_WAITING',npc_actor_id=self.passenger_actor_id,
            pickup=backend.resolved_pickup(self.passenger_actor_id,data['request_id']),
            pickup_ground=backend.resolved_pickup_ground(self.passenger_actor_id,data['request_id']))

    def start_passenger_door_sequence(self,data,frame):
        from concurrent.futures import ThreadPoolExecutor
        from passenger_door_sequence import PassengerDoorSequence
        if not hasattr(self,'passenger_door_executor'):
            self.passenger_door_executor=ThreadPoolExecutor(max_workers=1,thread_name_prefix='passenger-door')
        sequence=PassengerDoorSequence(self,data,frame)
        self.passenger_door_sequence=sequence
        from passenger.timed_carla_door import DoorCommandDeferred
        try:
            sequence.start()
        except DoorCommandDeferred as error:
            self.passenger_door_sequence=None
            sequence.log('WAITING_FRESH_BRAKED_HOLD',reason=error.args[0],observation=error.args[1])
            return False
        return True

    def advance_passenger_door_sequence(self):
        from passenger.timed_carla_door import DoorCommandDeferred
        sequence=getattr(self,'passenger_door_sequence',None)
        if sequence is None:return False
        data=self.passenger_port.request
        state=self.mode_coordinator.snapshot()
        current=bool(data and data['request_id']==sequence.data['request_id']
                     and self.passenger_port.generation==sequence.scope.request_generation
                     and state['epoch']==self.passenger_expected_epoch and not self.passenger_search_cancel.is_set())
        try:
            frame=self.passenger_frame()
            if not current:
                if sequence.cancel(frame):self.passenger_door_sequence=None
                return True
            sequence.verify_stationary(frame)
            # A Route RPC must not freeze the simulated 2s/3s door timers.
            # Only an unresolved operation-mode command or unconfirmed HOLD
            # prevents issuing subsequent door/NPC actions.
            if state['state']!='HOLD' or state['pending'] or not state['confirmed']:
                if time.monotonic()>=sequence.deadline and sequence.stage!='pickup_closed':
                    raise RuntimeError('RR_DOOR_WAITING_FOR_HOLD_TIMEOUT')
                return sequence.leg in ('dropoff','waypoint')
            route=self.passenger_native_route
            observed=bytes(route.uuid.uuid).hex() if route and any(route.uuid.uuid) else None
            route_ready=sequence.leg=='dropoff'
            if route_ready and observed!=sequence.route_uuid:
                raise RuntimeError('RR_DOOR_ROUTE_UUID_CHANGED')
            if sequence.leg=='pickup' and self.passenger_leg in ('waypoint','dropoff'):
                reply=self.read_json('route-response.json')
                generation=self.passenger_goal_generation
                ownership=state.get('route_ownership') or {}
                lease=ownership.get('lease') or {}
                if (generation is not None and lease.get('epoch')==state['epoch']
                        and lease.get('generation')==generation and lease.get('phase')=='REVOKED'):
                    raise RuntimeError('RR_DOOR_ROUTE_UUID_CHANGED')
                binding_pending=bool(self.route_transition_inflight or ownership.get('pending')
                                     or ownership.get('awaiting_route'))
                if observed and observed!=sequence.route_uuid:
                    if (generation is not None and reply.get('success')
                            and reply.get('goal_generation')==generation
                            and self.passenger_native_route_at>=self.passenger_route_since):
                        from passenger_door_sequence import dropoff_route_handoff
                        handoff=dropoff_route_handoff(state,generation,sequence.route_uuid,observed)
                        if handoff=='REJECTED' and not binding_pending:
                            raise RuntimeError('RR_DOOR_ROUTE_UUID_CHANGED')
                        route_ready=(handoff=='ACCEPTED' and not binding_pending
                                     and self.route_state==RouteState.SET)
                        if route_ready and getattr(sequence,'dropoff_route_uuid',None)!=observed:
                            sequence.log('NEXT_ROUTE_HANDOFF_CONFIRMED',
                                previous_route_uuid=sequence.route_uuid,route_uuid=observed)
                            sequence.dropoff_route_uuid=observed
                    elif not binding_pending:
                        raise RuntimeError('RR_DOOR_ROUTE_UUID_CHANGED')
            failure=getattr(sequence,'dropoff_search_failure',None)
            if not sequence.tick(frame,route_ready=route_ready or bool(failure)):
                return sequence.leg in ('dropoff','waypoint')
            self.passenger_door_sequence=None
            if failure:
                self.passenger_search_cancel.set()
                self.passenger_port.cancel(data['request_id'],failure)
                self.passenger_status('BLOCKED',request_id=data['request_id'],target=self.passenger_leg,
                    reason=failure,npc_removal_confirmed=self.passenger_onboard,hold_confirmed=True)
                return True
            if sequence.leg=='pickup':
                self.passenger_closed_d_route=(data['request_id'],generation,state['epoch'],observed)
            if sequence.leg=='waypoint':
                # A waypoint gets the same guarded door choreography, but no
                # NPC operation. Advance the Passenger leg only after CLOSED
                # was observed by PassengerDoorSequence.tick().
                nearest=getattr(self,'passenger_nearest_destination_plan',None)
                completed_waypoint_index=getattr(self,'passenger_waypoint_index',0)
                if nearest and nearest.get('request_id')==data['request_id']:
                    current=nearest.get('current_id')
                    if current not in nearest.get('remaining_ids',[]):
                        raise RuntimeError('NEAREST_DESTINATION_CURRENT_NOT_REMAINING')
                    pending=nearest.get('pending_stop')
                    if not pending:
                        raise RuntimeError('NEAREST_DESTINATION_STOP_EVIDENCE_MISSING')
                    nearest['visited_ids']=list(nearest.get('visited_ids',[]))+[current]
                    completed_waypoint_index=len(nearest['visited_ids'])-1
                    nearest['remaining_ids']=[key for key in nearest['remaining_ids'] if key!=current]
                    nearest['source_kind']='WAYPOINT_STOP'
                    nearest['source_pose']=tuple(pending['rear_axle_pose'])
                    nearest['source_lane']=int(pending['lanelet_id'])
                    nearest['current_id']=None
                    nearest['current_final']=False
                    nearest.pop('pending_stop',None)
                    remaining_count=len(nearest['remaining_ids'])
                    more_waypoints=remaining_count>1
                    self.passenger_waypoint_index=0
                    if nearest['remaining_ids']:
                        next_pose=nearest['destinations'][nearest['remaining_ids'][0]]
                        data['dropoff']=dict(next_pose)
                        data['waypoints']=[dict(next_pose)] if more_waypoints else []
                    self.log('passenger_nearest_destination_visited',
                        request_id=data['request_id'],visited=current,
                        visited_ids=list(nearest['visited_ids']),
                        remaining_destinations=list(nearest['remaining_ids']),
                        actual_stop_pose=list(nearest['source_pose']),
                        source_lanelet_id=nearest['source_lane'],
                        next_leg=('waypoint' if more_waypoints else 'dropoff')
                            if nearest['remaining_ids'] else 'none',
                        door_closed=True,hold_confirmed=True)
                else:
                    self.passenger_waypoint_index=getattr(self,'passenger_waypoint_index',0)+1
                    more_waypoints=self.passenger_waypoint_index < len(data.get('waypoints',[]))
                self.passenger_leg='waypoint' if more_waypoints else 'dropoff'
                self.passenger_goal_generation=None
                self.passenger_status('WAYPOINT_STOP_CONFIRMED',target='waypoint',
                    waypoint_index=completed_waypoint_index,
                    next_target=('waypoint' if more_waypoints else 'dropoff'),
                    waypoint_completed=True,npc_action='none',passenger_onboard=True,
                    route_uuid=self.passenger_route_uuid,hold_confirmed=True,door_closed=True)
                self.passenger_rejected_shoulders=set()
                self.passenger_goal_future=None;self.passenger_drive_queued=False;self.passenger_completion=None
                self.passenger_removal_frame=None;self.passenger_deadline=time.monotonic()+120.
                self.passenger_expected_epoch=state['epoch']
                return False
            if sequence.leg=='dropoff':
                nearest=getattr(self,'passenger_nearest_destination_plan',None)
                if nearest and nearest.get('request_id')==data['request_id']:
                    final_id=nearest.get('current_id')
                    if (not nearest.get('current_final') or
                            final_id not in nearest.get('remaining_ids',[])):
                        raise RuntimeError('NEAREST_DESTINATION_FINAL_TARGET_STATE_INVALID')
                    nearest['visited_ids']=list(nearest.get('visited_ids',[]))+[final_id]
                    nearest['remaining_ids']=[]
                    self.log('passenger_nearest_destination_visited',
                        request_id=data['request_id'],visited=final_id,
                        visited_ids=list(nearest['visited_ids']),remaining_destinations=[],
                        final_dropoff=final_id,door_closed=True,hold_confirmed=True,
                        npc_alighting_complete=True)
                self.passenger_backend.persist(dict(request_id=data['request_id'],
                    actor_id=None,state='VIRTUAL_ALIGHTED'),{data['request_id']:data})
                self.passenger_status('COMPLETED',target='dropoff',route_uuid=self.passenger_route_uuid,hold_confirmed=True)
                self.passenger_port.cancel(data['request_id'],'COMPLETED')
                return True
            return False
        except DoorCommandDeferred as error:
            reason=error.args[0]
            if getattr(sequence,'last_hold_wait',None)!=reason:
                sequence.log('WAITING_FRESH_BRAKED_HOLD',reason=reason,observation=error.args[1])
                sequence.last_hold_wait=reason
            return not current or sequence.leg in ('dropoff','waypoint')
        except Exception as error:
            if getattr(sequence,'last_error',None)!=str(error):
                sequence.log('ERROR',reason=str(error))
                sequence.last_error=str(error)
            if current:
                self.passenger_search_cancel.set()
                self.passenger_port.cancel(data['request_id'],str(error))
                self.passenger_status('BLOCKED',target=self.passenger_leg,reason=str(error))
            return True

    def passenger_arrival(self,data,state):
        from types import SimpleNamespace
        from passenger.live_data import completion_input,OwnedNpcSnapshotReader,ReadOnlyWorld
        from passenger.stop_completion import ExistingShoulderCompletion
        from passenger.virtual_meeting_point_selection import NativeShoulderStopChecker
        from passenger.rightmost_stop import ExistingRightmostCompletion
        f=self.passenger_frame()
        if not self.passenger_native_route:raise RuntimeError('Active Passenger Route unavailable')
        observed=bytes(self.passenger_native_route.uuid.uuid).hex()
        if observed!=self.passenger_route_uuid and self.passenger_leg in ('waypoint','dropoff'):
            from passenger_door_sequence import dropoff_route_handoff
            handoff=dropoff_route_handoff(state,self.passenger_goal_generation,
                self.passenger_route_uuid,observed,changed_only=True)
            if handoff=='WAITING':return
            if handoff!='ACCEPTED':raise RuntimeError('Unapproved Passenger dropoff Route change')
            self.log('passenger_owned_route_change_adopted',target=self.passenger_leg,
                     previous_route_uuid=self.passenger_route_uuid,route_uuid=observed,
                     request_id=data['request_id'])
            self.passenger_route_uuid=observed
            self.passenger_completion=None
            self.passenger_stop_future=None
        if observed!=self.passenger_route_uuid:
            from route_ownership import RouteOwnership
            guard=RouteOwnership(self.mode_coordinator)
            # DDS callbacks can precede both the API response and this node's
            # separate ownership subscription. Apply the same exact fence first.
            guard.observe_route(self.passenger_native_route)
            status=guard.pickup_route_status(data['request_id'],self.passenger_goal_generation,
                self.passenger_expected_epoch,self.passenger_route_uuid,observed)
            if status=='WAITING':
                self.passenger_status('WAITING_PICKUP_ROUTE_CONFIRMATION',route_uuid=self.passenger_route_uuid,
                    observed_route_uuid=observed,target='pickup');return
            old=self.passenger_route_uuid;self.passenger_route_uuid=observed
            self.log('passenger_pickup_reroute_adopted',request_id=data['request_id'],
                generation=self.passenger_goal_generation,epoch=self.passenger_expected_epoch,
                previous_route_uuid=old,route_uuid=observed)
        if f['route_uuid']!=self.passenger_route_uuid:return
        if self.route_state!=RouteState.ARRIVED:
            self.passenger_status(state['state'],target=self.passenger_leg,route_uuid=self.passenger_route_uuid);return
        # Wait until the EXISTING GUI Drive observer has finished its physical
        # STOP and session STOPPED update, not merely ARRIVED or service ACK.
        gui=(self.log_dir/'ui-command.status').read_text()
        if state['state']!='HOLD'or not state['confirmed']or state['pending']or gui.startswith('RUNNING'):return
        if self.iteration_state().get('phase')!='STOPPED':return
        if time.monotonic()>=self.passenger_deadline:raise RuntimeError('Passenger arrival STOP evidence timed out')
        if self.passenger_completion is None:
            if self.passenger_candidate.stop_strategy=='RIGHTMOST_LANE_STOP':
                self.passenger_completion=ExistingRightmostCompletion(detector=self.passenger_rightmost_detector,
                    map_path=self.args.map_path,authority=None)
            else:
                self.passenger_completion=ExistingShoulderCompletion(map_path=self.args.map_path,authority=None,
                    native_checker=NativeShoulderStopChecker(self.passenger_sites,body_margin=None),body_margin=None)
        scope=self.passenger_scope
        pending=getattr(self,'passenger_stop_future',None)
        if pending is None:
            try:
                sample=completion_input(scope,f,f.get('stop_odom'),f.get('stop_debug'))
            except RuntimeError as error:
                if str(error) not in ('ODOMETRY_OR_MODE_DEBUG_UNAVAILABLE','STOP_INPUT_STALE','CONTROL_SNAPSHOT_PAIR_UNCONFIRMED'):raise
                self.passenger_completion.window.reset()
                self.passenger_status('WAITING_STOP_INPUT',target=self.passenger_leg,reason=str(error),
                    odom_available=f.get('stop_odom') is not None,debug_available=f.get('stop_debug') is not None,
                    frame=f['frame'],control_same_frame=f['control_same_frame']);return
            plan=SimpleNamespace(candidate=self.passenger_candidate)
            road=str(self.passenger_native_route.segments[-1].preferred_primitive.id)
            self.passenger_stop_future=(self.preview_executor.submit(self.passenger_completion.physical_evidence,scope,plan,self.passenger_route_uuid,road,sample),scope,f,road,self.passenger_route_uuid)
            return
        future,checked_scope,f,road,checked_route=pending
        if not future.done():return
        self.passenger_stop_future=None
        proof=future.result()
        if (checked_scope!=scope or checked_route!=self.passenger_route_uuid or not 0<=time.monotonic()-f['received_at']<1.):
            self.passenger_completion.window.reset();return
        if proof is None:return
        target=self.passenger_target_pose(data)
        if math.dist(f['origin_map'],target)>50.:raise RuntimeError('Actual Passenger stop outside 50m')
        # The original backend checks actor ownership/type and the same-world
        # snapshot. Serialize deletion with the existing Coordinator lock.
        with self.passenger_backend.scope()as safety:
            # Reuse the completed footprint/mode/2s physical-stop evidence
            # above, not the sampler's separate, pre-DDS-arrival stop window.
            if (safety.epoch!=scope.epoch or safety.coordinator_state!='HOLD'or not safety.hold_confirmed
                    or safety.pending_requests or not proof[0].stable_physical_stop):return
            self.passenger_backend.epoch=scope.epoch  # NPC registry only; observed arrival epoch, no Coordinator write.
            self.passenger_pull_over_stop_display(self.passenger_candidate,scope,self.passenger_route_uuid,proof)
            if self.passenger_leg=='pickup':
                reader=OwnedNpcSnapshotReader(ReadOnlyWorld(self.world,f['snapshot']),
                    self.passenger_backend.current_world_id,self.passenger_backend.owned|self.passenger_backend.removed)
                observed=reader.sample_owned(self.passenger_actor_id,data['request_id'])
                if not observed.exists or abs(observed.speed_mps)>=.1:raise RuntimeError('Stationary owned NPC missing or moving')
                if math.dist(f['origin_map'],observed.position_map)>self.passenger_settings.max_board_distance_m:
                    raise RuntimeError('Actual NPC distance exceeds 50m')
                self.passenger_pickup_stop=(self.passenger_candidate,road)
                self.passenger_departure_stop=self.passenger_pickup_stop
                self.passenger_pickup_actual_pose=proof[1].rear_axle_pose
            elif not self.passenger_onboard or self.passenger_actor_id is not None:
                raise RuntimeError('Virtual boarding not confirmed')
            elif self.passenger_leg=='waypoint':
                # A is a plain held stop: retain the onboard passenger and use
                # this shoulder as the next Route's Native Pull Out context.
                self.passenger_departure_stop=(self.passenger_candidate,road)
                nearest=getattr(self,'passenger_nearest_destination_plan',None)
                if nearest and nearest.get('request_id')==data['request_id']:
                    nearest['pending_stop']=dict(rear_axle_pose=tuple(proof[1].rear_axle_pose),
                        lanelet_id=int(road),route_uuid=self.passenger_route_uuid)
        if self.passenger_leg=='waypoint':
            if not self.start_passenger_door_sequence(data,f):return
            self.passenger_status('WAYPOINT_DOOR_SEQUENCE_STARTED',target='waypoint',
                npc_action='none',passenger_onboard=True,route_uuid=self.passenger_route_uuid,
                hold_confirmed=True)
            return
        if not self.start_passenger_door_sequence(data,f):return
        if self.passenger_leg=='dropoff':return
        # No new pull-out planner: the next normal Goal/GUI Drive invokes the
        # installed Native Start Planner from the actual parked Ego pose.
        self.passenger_waypoint_index=0
        self.passenger_leg='waypoint' if data.get('waypoints') else 'dropoff'
        self.passenger_goal_generation=None
        self.passenger_status('PICKUP_STOP_CONFIRMED',target=self.passenger_leg,
            waypoint_pending=self.passenger_leg=='waypoint')
        self.passenger_rejected_shoulders=set()
        self.passenger_goal_future=None;self.passenger_drive_queued=False;self.passenger_completion=None
        self.passenger_removal_frame=None;self.passenger_deadline=time.monotonic()+120.
        # C's existing arrival observer has already completed physical HOLD
        # and STOPPED. Do not enqueue another C STOP ahead of the new D Goal.
        self.passenger_expected_epoch=state['epoch']

    def confirm_passenger_removal(self,scope,actor_id,record,after_frame,deadline):
        """Read-only task; never deletes actors or changes Route/mode/mission."""
        from passenger.live_data import OwnedNpcSnapshotReader,ReadOnlyWorld
        client=carla.Client(self.args.host,self.args.port);client.set_timeout(3.)
        world=client.get_world()
        while time.monotonic()<deadline:
            if client.get_world().id!=scope.world_id:raise RuntimeError('NPC_REMOVAL_WORLD_CHANGED')
            snapshot=world.wait_for_tick(2.)
            if snapshot is None or snapshot.frame<=after_frame:continue
            reader=OwnedNpcSnapshotReader(ReadOnlyWorld(world,snapshot),lambda:client.get_world().id,
                {str(actor_id):record})
            try:observed=reader.sample_owned(actor_id,scope.request_id)
            except RuntimeError as error:
                if str(error)=='ACTOR_SNAPSHOT_PRESENCE_DISAGREES':continue
                raise
            if observed.exists:raise RuntimeError('NPC_STILL_PRESENT_AFTER_REMOVAL')
            return observed
        raise RuntimeError('NPC_REMOVAL_CONFIRMATION_TIMEOUT')

    def retry_passenger_route_without_early_waypoint(self, state, reply):
        generation = self.passenger_goal_generation
        early_goal = getattr(self, 'passenger_early_waypoint_goal', None)
        if (early_goal is None or generation is None or generation != self.goal_generation
                or getattr(self, 'passenger_early_waypoint_generation', None) != generation
                or not self.route_waypoints_by_generation.get(generation)
                or reply.get('success') or reply.get('goal_generation') != generation
                or reply.get('outcome') or self.route_outcome_unknown
                or state['state'] != 'HOLD' or state['pending'] or not state['confirmed']
                or self.route_state != RouteState.UNSET):
            return False
        ownership = state.get('route_ownership') or {}
        lease = ownership.get('lease') or {}
        receipt = next(reversed(ownership.get('history') or []), {})
        if (ownership.get('pending') or ownership.get('awaiting_route')
                or lease.get('phase') != 'ACTIVE' or lease.get('generation') != generation
                or lease.get('epoch') != state['epoch'] or receipt.get('action') != 'set'
                or receipt.get('outcome') != 'REJECTED' or receipt.get('current') is not True
                or receipt.get('observed_uuid') or not all(
                    receipt.get(key) == lease.get(key)
                    for key in ('epoch', 'revision', 'generation', 'mission_id'))):
            return False
        self.assert_stable_mission_stop()
        self.route_waypoints_by_generation[generation] = []
        self.passenger_early_waypoint_generation = None
        self.passenger_early_waypoint_goal = None
        self.passenger_route_since = time.monotonic()
        self.write_json('route-response.json', dict(
            success=False, code=-1, message='route request pending',
            iteration=self.iteration_state().get('iteration'), goal_generation=generation))
        self.log('passenger_early_waypoint_route_rejected', generation=generation,
                 reason=reply.get('message'), retry='same_goal_without_waypoint')
        self.request_route(early_goal, generation)
        return True

    def check_passenger_goal(self):
        self.reset_taxi_ui_for_new_iteration()
        if getattr(self,'passenger_port',None):
            try:
                from route_ownership import RouteOwnership
                outcome=RouteOwnership(self.mode_coordinator).expire_pending_pickup_goal_change()
                if outcome=='REVOKED_UNVERIFIED_GOAL_CHANGE':
                    self.log('passenger_route_goal_change_rejected',outcome=outcome)
            except Exception as error:
                self.log('passenger_route_goal_change_check_failed',reason=str(error))
        self.refresh_passenger_pull_over_display()
        door_waiting=self.advance_passenger_door_sequence()
        recovery=self.gui_weather_runtime
        forward=recovery.forward
        if forward and forward.get('passenger_request'):
            recovery.poll_forward_recovery(False)
            forward=recovery.forward
        if door_waiting:return
        if getattr(self,'passenger_cleanup',False):
            try:
                with self.passenger_backend.scope()as safety:
                    if safety.coordinator_state!='HOLD'or not safety.hold_confirmed or safety.pending_requests or not safety.physical_stop_confirmed:return
                    key=self.passenger_backend.owned[str(self.passenger_actor_id)]['request_id']
                    observed=self.passenger_backend.sample_owned(self.passenger_actor_id,key)
                    if observed.exists:self.passenger_backend.destroy_owned(self.passenger_actor_id,key)
                    self.passenger_actor_id=None;self.passenger_cleanup=False
                    self.passenger_backend.persist(None,{})
            except Exception as error:self.log('passenger_cleanup_pending',reason=str(error))
            if not self.passenger_cleanup:self.announce_passenger_cancel_settled()
            return
        if not self.passenger_port:return
        if not self.passenger_port.request:
            self.announce_passenger_cancel_settled()
            if getattr(self,'passenger_weather_retry',None):
                self.resume_pickup_after_weather();return
            if self.passenger_last_status is None:
                try:
                    frame=self.passenger_frame()
                    if frame['stable_stop']:self.passenger_status('READY',original_goal_required=False,npc_enabled=True,dropoff_enabled=True,frame=frame['frame'])
                except RuntimeError:pass
            return
        data=self.passenger_port.request
        try:
            failed=getattr(self,'passenger_recovery_failure',None)
            if failed and failed[0]==data['request_id']:raise RuntimeError(failed[1])
            state=self.mode_coordinator.snapshot()
            from passenger.weather_handoff import may_suspend, scope
            raining=self.world.get_weather().precipitation>=self.args.rain_threshold
            if raining:
                recovery.arm_manual_passenger_weather(state)
                state=self.mode_coordinator.snapshot()
            event=scope(state)
            if (self.passenger_onboard and self.passenger_leg in ('waypoint','dropoff')
                    and self.passenger_leg==event.get('leg','dropoff')
                    and may_suspend(state,data['request_id'],self.passenger_goal_generation,
                                    list(bytes.fromhex(self.passenger_route_uuid or '')))):
                self.passenger_status('WEATHER_SUSPENDED', target=self.passenger_leg,
                                      route_uuid=self.passenger_route_uuid)
                return
            if raining:
                if (state['epoch']==self.passenger_expected_epoch
                        and (self.passenger_onboard or state['state']=='HOLD')):
                    # Stopped, or merging out of a stop: keep the trip and wait.
                    self.passenger_deadline=max(self.passenger_deadline,time.monotonic()+120.)
                    self.passenger_status('WEATHER_WAIT',target=self.passenger_leg)
                    return
                if self.passenger_leg=='pickup' and not self.passenger_onboard:
                    # The car still parks for the rain; call again once it clears.
                    self.passenger_weather_retry=dict(raw=self.passenger_raw_request,attempts=0,
                        iteration=self.iteration_state().get('iteration'))
                    self.passenger_cleanup=self.passenger_actor_id is not None
                self.passenger_search_cancel.set();self.passenger_port.cancel(data['request_id'],'WEATHER_STOP')
                self.passenger_status('BLOCKED_WEATHER',request_id=data['request_id']);return
            if time.monotonic()>=self.passenger_deadline and not self.passenger_drive_queued:
                if self.passenger_removal_frame is not None and not self.passenger_onboard:
                    raise RuntimeError('NPC_REMOVAL_CONFIRMATION_TIMEOUT; HOLD retained')
                raise RuntimeError('Passenger Goal/Drive preparation timed out; no retry')
            if self.passenger_goal_generation is None and state['epoch']==self.passenger_expected_epoch-1:return
            # Only the existing ARRIVED callback may hand this leg to its
            # normal final STOP epoch. A user STOP never resumes Passenger.
            arrival=self.read_json('arrival.json')
            supervisor=getattr(self,'passenger_arrival_supervisor',None)
            owned_arrival=(state['epoch']==self.passenger_expected_epoch+1
                and state.get('last_stop_source')=={'epoch':state['epoch'],'source':'route_arrival'})
            owned_reassert=(supervisor is not None
                and supervisor[:2] in ((self.passenger_expected_epoch,state['epoch']),
                                       (self.passenger_expected_epoch+1,state['epoch']))
                and supervisor[2:]==(self.passenger_goal_generation,self.passenger_route_uuid)
                and state.get('last_stop_source')=={'epoch':state['epoch'],'source':'hold_supervisor'})
            if (self.passenger_drive_queued and (owned_arrival or owned_reassert)
                    and self.route_state==RouteState.ARRIVED and arrival.get('goal_generation')==self.passenger_goal_generation
                    and arrival.get('iteration')==self.iteration_state().get('iteration')):
                self.passenger_expected_epoch=state['epoch']
                self.passenger_deadline=time.monotonic()+120.
                from dataclasses import replace
                self.passenger_scope=replace(self.passenger_scope,epoch=state['epoch'])
            if state['epoch']!=self.passenger_expected_epoch:
                self.passenger_search_cancel.set();self.passenger_port.cancel(data['request_id'],'STOP_OR_NEW_GOAL')
                self.passenger_cleanup=self.passenger_actor_id is not None and not getattr(self,'passenger_removal_accepted',False)
                if self.passenger_drive_queued:self.gui_mode_adapter.stop(ChangeOperationMode.Request(),ChangeOperationMode.Response())
                self.passenger_status('CANCELLED',request_id=data['request_id'],reason='STOP/new Goal superseded request');return
            if self.passenger_drive_queued:
                self.passenger_arrival(data,state)
                return
            if state['state']!='HOLD'or state['pending']:return
            if self.passenger_goal_generation is None:
                if not state['confirmed']:return
                gui=(self.log_dir/'ui-command.status').read_text()
                completed_c=(self.passenger_leg in ('waypoint','dropoff') and self.passenger_pickup_stop is not None
                    and gui.startswith('DONE drive'))
                retry=bool(self.passenger_rejected_shoulders) and self.iteration_state().get('phase')=='READY_FOR_GOAL'
                if not retry:
                    if not (gui.startswith('DONE hold')or completed_c)or self.iteration_state().get('phase')!='STOPPED':return
                    if 'FAILED'in gui or 'exit 0'not in gui and 'PASS'not in gui:raise RuntimeError('Existing GUI HOLD failed; see ui-command-last.log')
                # Do not repeatedly validate cached telemetry while the existing
                # worker is selecting candidates. Recheck before dispatch only.
                if self.passenger_goal_future is not None and not self.passenger_goal_future.done():return
                try:
                    self.assert_stable_mission_stop()
                except RuntimeError as error:
                    # HOLD's observer and this node receive DDS independently.
                    # Wait for fresh local STOP/odom; the existing deadline and
                    # epoch/STOP cancellation above remain authoritative.
                    self.passenger_status('STOP_REQUESTED', reason=str(error))
                    return
                if self.passenger_leg=='pickup' and self.passenger_spawn_future is not None:
                    if not self.passenger_spawn_future.done():return
                    self.passenger_spawn_future.result();self.passenger_spawn_future=None
                if self.passenger_leg=='pickup' and self.passenger_actor_id is None:
                    self.passenger_spawn_future=self.preview_executor.submit(self.passenger_spawn,data,state)
                    return
                if self.passenger_goal_future is None:
                    if (self.passenger_leg in ('waypoint','dropoff')
                            and len(data.get('waypoints',[]))>=1
                            and self.passenger_pickup_stop is not None
                            and not self.passenger_onboard):
                        # For multi-stop calls, defer ordering until the
                        # existing NPC-removal confirmation marks boarding done.
                        # The closed-door interlock remains held during search.
                        self.passenger_status('WAITING_PICKUP_CONFIRMATION_FOR_DESTINATION_ORDER',
                            target=self.passenger_leg)
                        return
                    self.passenger_goal_future=self.preview_executor.submit(self.select_passenger_goal,data)
                    self.passenger_status('SELECTING_EXISTING_GOAL');return
                sequence=getattr(self,'passenger_door_sequence',None)
                if sequence is not None and getattr(sequence,'dropoff_search_failure',None):return
                try:
                    selected=self.passenger_goal_future.result()
                    if len(selected)==4:
                        message,choice,candidate,ordering=selected
                        if ordering['request_id']!=data['request_id']:
                            raise RuntimeError('NEAREST_DESTINATION_REQUEST_CHANGED')
                        active_pose=dict(ordering['active_pose'])
                        data['waypoints']=[] if ordering['is_final'] else [active_pose]
                        data['dropoff']=active_pose
                        self.passenger_nearest_destination_plan=ordering['plan']
                        self.passenger_leg='dropoff' if ordering['is_final'] else 'waypoint'
                        self.passenger_waypoint_index=0
                    else:
                        message,choice,candidate=selected
                except PassengerGoalUnavailable as error:
                    # The next-leg search can fail while the pickup door is open.
                    # Finish the already-authorized boarding under HOLD, then
                    # report no destination without creating a Drive binding.
                    if self.passenger_leg not in ('waypoint','dropoff') or sequence is None or sequence.leg!='pickup':
                        raise
                    sequence.dropoff_search_failure=str(error)
                    self.passenger_status('NEXT_GOAL_UNAVAILABLE_FINISHING_BOARDING',
                        target=self.passenger_leg,reason=str(error))
                    return
                self.passenger_status('GOAL_SELECTED',**choice)
                self.write_json('passenger-selected-goal.json',choice)
                pickup=self.passenger_departure_stop if self.passenger_leg!='pickup' else None
                departure_shoulder = None
                if pickup is not None and pickup[0].stop_strategy == 'SHOULDER_STOP':
                    departure_shoulder = str(pickup[0].lanelet_id)
                elif self.passenger_leg == 'pickup' and forward is None:
                    departure_shoulder = self.stationary_shoulder(
                        self.last_odom_message.pose.pose.position)
                goal_window_leg=self.passenger_leg if candidate.stop_strategy=='SHOULDER_STOP' else None
                if departure_shoulder or goal_window_leg or (forward and forward.get('passenger_request')==data['request_id']):
                    if forward is None:
                        recovery.begin_forward_recovery(
                            dict(epoch=state['epoch'],goal_generation=self.goal_generation,
                                 shoulder_lanelet=departure_shoulder),
                            passenger_request=data['request_id'],goal_window_leg=goal_window_leg,
                            stop=candidate)
                        return
                    if forward.get('passenger_request')!=data['request_id']:return
                    if forward['cancel']:raise RuntimeError(forward['cancel'])
                    if forward['step']!='passenger_ready':return
                before=self.goal_generation
                self.passenger_route_since=time.monotonic()
                expected=self.passenger_expected_epoch+1
                self.on_goal(message,passenger_goal=True)
                if self.goal_generation==before:
                    reason=self.read_json('last-selection-error.json').get('reason','')
                    if reason in ('stable STOP mode is required','fresh stationary localization odometry is required'):
                        self.passenger_status('STOP_REQUESTED',reason=reason);return
                    raise RuntimeError('Existing RViz Goal validation rejected Passenger Goal: '+reason)
                self.passenger_candidate=candidate
                from dataclasses import replace
                self.passenger_scope=replace(self.passenger_scope,epoch=expected)

                self.passenger_goal_generation=self.goal_generation
                self.passenger_expected_epoch=expected
                if self.mode_coordinator.ticket()!=expected:raise RuntimeError('STOP/new command superseded Goal change')
                if forward and forward.get('passenger_request')==data['request_id']:
                    forward['record']['epoch']=expected
                    forward['generation']=self.goal_generation
                    forward['step']='passenger_route'
                return
            if self.goal_generation!=self.passenger_goal_generation:raise RuntimeError('New Goal superseded pickup')
            if self.route_transition_inflight:return
            reply=self.read_json('route-response.json')
            if reply.get('goal_generation')!=self.passenger_goal_generation:return
            if not reply.get('success'):
                reason=str(reply.get('message'))
                if reason=='route request pending':return
                if self.retry_passenger_route_without_early_waypoint(state, reply):return
                ownership=state.get('route_ownership') or {}
                settled=(state['confirmed'] and self.route_state==RouteState.UNSET
                    and not self.route_outcome_unknown and not ownership.get('pending')
                    and not ownership.get('awaiting_route'))
                rejected=(reason=='INITIAL_DIJKSTRA_NO_FEASIBLE_NATIVE_PATH'
                          or reason.startswith('NATIVE_ROUTE_REJECTED: '))
                if settled and rejected and self.passenger_candidate.stop_strategy=='SHOULDER_STOP':
                    self.passenger_rejected_shoulders.add(self.passenger_candidate.lanelet_id)
                    self.passenger_status('SHOULDER_ROUTE_REJECTED',target=self.passenger_leg,
                        lanelet_id=self.passenger_candidate.lanelet_id,reason=reason)
                    self.passenger_goal_generation=None
                    self.passenger_goal_future=None
                    if forward and forward.get('passenger_request')==data['request_id']:
                        forward['step']='passenger_ready'
                    return
                raise RuntimeError('Existing Goal Route rejected: '+reason)
            route=self.passenger_native_route
            if not route or self.passenger_native_route_at<self.passenger_route_since or self.route_state!=RouteState.SET:return
            require_reply_route=(self.passenger_leg!='dropoff' or self.passenger_closed_d_route is None)
            if (require_reply_route and reply.get('route_uuid')
                    and bytes(route.uuid.uuid).hex()!=reply['route_uuid']):return
            from passenger.virtual_meeting_point_selection import actor_origin
            p=route.goal_pose
            origin=actor_origin((p.position.x,p.position.y,p.position.z,quaternion_yaw(p.orientation)))
            if math.dist(origin,self.passenger_target_pose(data))>50.:raise RuntimeError('Actual accepted Goal outside Passenger 50m')
            if(self.log_dir/'ui-command.request').exists()or(self.log_dir/'ui-command.status').exists()and(self.log_dir/'ui-command.status').read_text().startswith('RUNNING'):return
            if self.passenger_leg=='dropoff' and (not self.passenger_onboard
                    or getattr(self,'passenger_door_sequence',None) is not None):
                self.passenger_status('WAITING_BOARDING_AND_DOOR_CLOSE',target='dropoff')
                return
            if self.passenger_leg in ('waypoint','dropoff') and self.passenger_closed_d_route is not None:
                from passenger_door_sequence import dropoff_route_handoff
                closed=self.passenger_closed_d_route
                if not closed or closed[:3]!=(data['request_id'],self.passenger_goal_generation,state['epoch']):
                    raise RuntimeError('Next Route no longer matches the completed boarding sequence')
                ownership=state.get('route_ownership') or {}
                if ownership.get('pending') or ownership.get('awaiting_route'):return
                lease=ownership.get('lease') or {}
                if (lease.get('phase')!='ACTIVE' or lease.get('epoch')!=state['epoch']
                        or lease.get('generation')!=self.passenger_goal_generation):
                    raise RuntimeError('Next Route ownership changed after previous stop')
                current_uuid=bytes(route.uuid.uuid).hex()
                if closed[3]!=current_uuid and dropoff_route_handoff(
                        state,self.passenger_goal_generation,closed[3],current_uuid,
                        changed_only=True)!='ACCEPTED':
                    raise RuntimeError('Unapproved next Route change after boarding')
                self.passenger_closed_d_route=None
            elif self.passenger_leg in ('waypoint','dropoff'):
                ownership=state.get('route_ownership') or {}
                lease=ownership.get('lease') or {}
                if (ownership.get('pending') or ownership.get('awaiting_route')
                        or lease.get('phase')!='ACTIVE' or lease.get('epoch')!=state['epoch']
                        or lease.get('generation')!=self.passenger_goal_generation
                        or bytes(ownership.get('route_uuid') or []).hex()!=bytes(route.uuid.uuid).hex()):
                    return
            nearest_plan=getattr(self,'passenger_nearest_destination_plan',None)
            if nearest_plan and nearest_plan.get('request_id')==data['request_id']:
                route_target=nearest_plan.get('current_id')
                if route_target is None:
                    raise RuntimeError('NEAREST_DESTINATION_ROUTE_TARGET_MISSING')
                applied=nearest_plan.setdefault('route_applied_targets',[])
                if route_target not in applied:
                    self.log('passenger_nearest_destination_route_applied',
                        request_id=data['request_id'],target=route_target,
                        final_dropoff=bool(nearest_plan.get('current_final')),
                        visited_ids=list(nearest_plan.get('visited_ids',[])),
                        remaining_destinations=list(nearest_plan.get('remaining_ids',[])),
                        route_uuid=bytes(route.uuid.uuid).hex(),
                        accepted_goal={'x':route.goal_pose.position.x,
                                       'y':route.goal_pose.position.y,
                                       'z':route.goal_pose.position.z},
                        route_ownership=lease.get('phase'),drive_queued=False)
                    applied.append(route_target)
            # A pickup/waypoint door sequence keeps its Drive interlock until
            # the owned next-Route handoff is confirmed by the next sequence
            # tick. Do not let this same tick reach Drive admission while that
            # handoff is still settling; the timer will retry the existing
            # ownership/HOLD checks without bypassing them.
            from passenger_door_sequence import DRIVE_INTERLOCK
            door_sequence=getattr(self,'passenger_door_sequence',None)
            door_interlock=(self.log_dir/DRIVE_INTERLOCK).exists()
            if door_sequence is not None or door_interlock:
                self.passenger_status('WAITING_DOOR_SEQUENCE_ROUTE_HANDOFF',
                    target=self.passenger_leg,
                    door_stage=getattr(door_sequence,'stage',None),
                    interlock_present=door_interlock)
                return
            from interactive_gui_mode import queue_drive
            if forward and forward.get('passenger_request')==data['request_id']:
                if forward['cancel']:raise RuntimeError(forward['cancel'])
                if not state['confirmed']:
                    confirmed,reason=recovery.reconfirm_passenger_route_hold(
                        state,self.passenger_goal_generation,bytes(route.uuid.uuid).hex())
                    if not confirmed:
                        self.passenger_status('WAITING_ROUTE_PHYSICAL_HOLD',target=self.passenger_leg,reason=reason)
                        return
                    self.log('passenger_route_hold_reconfirmed',request_id=data['request_id'],
                             route_uuid=bytes(route.uuid.uuid).hex(),epoch=state['epoch'])
                self.passenger_drive_queued_wall=time.time()
            queue_drive(self.log_dir,self.mode_coordinator,expected_epoch=self.passenger_expected_epoch)
            self.passenger_drive_queued=True
            self.passenger_route_uuid=bytes(route.uuid.uuid).hex()
            self.passenger_status('GUI_DRIVE_QUEUED',route_uuid=self.passenger_route_uuid,target=self.passenger_leg,
                npc_enabled=True,npc_removal_confirmed=self.passenger_onboard)
        except Exception as error:
            if self.passenger_leg=='dropoff' and self.passenger_pickup_stop is not None:
                pickup,_=self.passenger_pickup_stop
                if pickup.stop_strategy=='SHOULDER_STOP':
                    self.log('passenger_post_pickup_blocked',request_id=data['request_id'],
                        shoulder_lanelet=pickup.lanelet_id,actual_rear_pose=self.passenger_pickup_actual_pose,reason=str(error))
            self.passenger_search_cancel.set();self.passenger_port.cancel(data['request_id'],str(error))
            # A waiting passenger left by a failed call would refuse every later call.
            if (self.passenger_actor_id is not None and not self.passenger_onboard
                    and not getattr(self,'passenger_removal_accepted',False)):
                self.passenger_cleanup=True
            if self.passenger_drive_queued:self.gui_mode_adapter.stop(ChangeOperationMode.Request(),ChangeOperationMode.Response())
            self.passenger_status('BLOCKED',request_id=data['request_id'],reason=str(error),npc_actor_id=self.passenger_actor_id)

    def nearest_rain_parking_goal(self, ego):
        """Return a short, forward, right-side parking goal or None.

        The 30 m hard bound prevents rain handling from becoming a new mission.
        A minimum forward distance leaves Goal Planner room for the lateral pull-over.
        """
        location = ego.get_location()
        ego_x, ego_y = location.x, -location.y
        ego_yaw = -math.radians(ego.get_transform().rotation.yaw)
        forward = (math.cos(ego_yaw), math.sin(ego_yaw))
        right = (math.sin(ego_yaw), -math.cos(ego_yaw))
        candidates = []
        for lane in self.rain_parking["lanes"]:
            lane_key = (lane["road_id"], lane["section_index"], lane["lane_id"])
            if lane_key not in self.lanelets.connected_parking:
                continue
            samples = lane["samples"]
            for index, sample in enumerate(samples):
                if index < 5 or index >= len(samples) - 5:
                    continue
                # Account for the actual vehicle width plus lateral clearance.
                # Narrow painted shoulders that cannot hold the car are not
                # safe parking targets.
                if sample["width"] < 2.0 * ego.bounding_box.extent.y + 0.3:
                    continue
                heading_error = abs(normalize_degrees(
                    math.degrees(sample["yaw"] - ego_yaw)
                ))
                if heading_error > 25.0:
                    continue
                dx, dy = sample["x"] - ego_x, sample["y"] - ego_y
                longitudinal = dx * forward[0] + dy * forward[1]
                lateral = dx * right[0] + dy * right[1]
                distance = math.hypot(dx, dy)
                if not (8.0 <= longitudinal <= self.args.rain_parking_max_distance):
                    continue
                if not (1.0 <= lateral <= 9.0 and distance <= self.args.rain_parking_max_distance):
                    continue
                # Prefer the nearest usable shoulder rather than repeatedly
                # selecting the far edge of the 30 m search window.
                candidates.append((longitudinal + lateral * 0.1, lane, sample,
                                   distance, longitudinal, lateral))
        if not candidates:
            return None
        _, lane, sample, distance, longitudinal, lateral = min(candidates, key=lambda item: item[0])
        return {"lane": lane, "sample": sample, "distance": distance,
                "longitudinal": longitudinal, "lateral": lateral}

    def rain_rough_goal(self, candidate):
        """Place the rough goal on the adjacent driving lane.

        Goal Planner uses this road goal (with goal modification enabled) to
        generate the actual pull-over pose on the right-side road shoulder.
        Routing directly to a shoulder center can leave Lane Driving stopped
        longitudinally in the road without activating the pull-over module.
        """
        sample = candidate["sample"]
        location = carla.Location(x=sample["x"], y=-sample["y"], z=sample["z"])
        waypoint = self.world.get_map().get_waypoint(
            location, project_to_road=True, lane_type=carla.LaneType.Driving)
        if waypoint is None:
            return None
        transform = waypoint.transform
        yaw = -math.radians(transform.rotation.yaw)
        dx = sample["x"] - transform.location.x
        dy = sample["y"] - (-transform.location.y)
        right = (math.sin(yaw), -math.cos(yaw))
        candidate["road_lateral"] = dx * right[0] + dy * right[1]
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = transform.location.x
        goal.pose.position.y = -transform.location.y
        goal.pose.position.z = transform.location.z
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)
        return goal

    def rain_crossing_ahead(self, ego, lookahead_distance=None):
        """Find a junction or route-matched signal within the stopping envelope.

        Returns None if there is no verified crossing, or a crossing record.
        CARLA locations are used only for map queries; Autoware's trajectory
        determines the actual branch at intersections.
        """
        location = ego.get_location()
        current = self.carla_map.get_waypoint(location, project_to_road=True,
                                             lane_type=carla.LaneType.Driving)
        if current is None:
            return None
        if current.is_junction:
            return {"kind": "junction", "seen_junction": True, "last_junction": (location.x, location.y)}
        if (not self.last_trajectory or self.last_trajectory_at is None or
                time.monotonic() - self.last_trajectory_at > 2.0 or
                self.last_odom_speed is None or self.last_odom_received_at is None or
                time.monotonic() - self.last_odom_received_at > 1.0):
            return None
        speed = self.last_odom_speed
        horizon = min(100.0, speed * speed / (2.0 * 1.5) + 2.0 * speed + 8.0)
        if lookahead_distance is not None:
            horizon = max(horizon, min(100.0, lookahead_distance))
        points = self.last_trajectory
        start = min(range(len(points)), key=lambda i: math.hypot(
            points[i][0] - location.x, points[i][1] + location.y))
        if math.hypot(points[start][0] - location.x, points[start][1] + location.y) > 5.0:
            return None
        previous = (location.x, -location.y)
        traveled = 0.0
        route_samples = []
        last_query = -2.0
        for x, y in points[start:]:
            traveled += math.hypot(x - previous[0], y - previous[1])
            previous = (x, y)
            if traveled > horizon:
                break
            if traveled - last_query < 1.5 and route_samples:
                continue
            last_query = traveled
            wp = self.carla_map.get_waypoint(carla.Location(x=x, y=-y, z=location.z),
                                             project_to_road=True, lane_type=carla.LaneType.Driving)
            if wp is None:
                continue
            route_samples.append((x, y, wp))
            if wp.is_junction:
                return {"kind": "junction", "seen_junction": False, "last_junction": None,
                        "distance_m": traveled}
        for x, y, wp in route_samples:
            for stop in self.rain_signal_stops:
                pos = stop.transform.location
                if (stop.road_id == wp.road_id and stop.lane_id == wp.lane_id and
                        math.hypot(x - pos.x, y + pos.y) < 2.0 and
                        abs(normalize_degrees(stop.transform.rotation.yaw - wp.transform.rotation.yaw)) < 30.0):
                    return {"kind": "signal", "seen_junction": False, "last_junction": None,
                            "stop_x": pos.x, "stop_y": pos.y,
                            "stop_yaw": stop.transform.rotation.yaw}
        return None

    def rain_crossing_cleared(self, ego):
        """Require the entire vehicle to leave the protected junction."""
        transform = ego.get_transform()
        location = transform.location
        yaw = math.radians(transform.rotation.yaw)
        rear = carla.Location(x=location.x - math.cos(yaw) * (ego.bounding_box.extent.x + 1.0),
                              y=location.y - math.sin(yaw) * (ego.bounding_box.extent.x + 1.0),
                              z=location.z)
        front_wp = self.carla_map.get_waypoint(location, project_to_road=True,
                                               lane_type=carla.LaneType.Driving)
        rear_wp = self.carla_map.get_waypoint(rear, project_to_road=True,
                                              lane_type=carla.LaneType.Driving)
        if front_wp is None or rear_wp is None:
            return False
        crossing = self.rain_crossing
        if front_wp.is_junction or rear_wp.is_junction:
            crossing["seen_junction"] = True
            crossing["last_junction"] = (location.x, location.y)
            return False
        if crossing["seen_junction"]:
            anchor = crossing["last_junction"]
            return anchor is not None and math.hypot(location.x - anchor[0], location.y - anchor[1]) >= 5.0
        if crossing["kind"] == "signal":
            angle = math.radians(crossing["stop_yaw"])
            passed = ((rear.x - crossing["stop_x"]) * math.cos(angle) +
                      (rear.y - crossing["stop_y"]) * math.sin(angle))
            return passed >= 5.0
        # A junction predicted on the planned trajectory must actually be
        # entered before declaring it cleared.
        return False

    def begin_rain_stop(self):
        self.rain_stage = "stopping"
        self.update_iteration_state("RAIN_STOP_REQUESTED")
        if self.comfortable_stop.service_is_ready():
            request = OperateMrm.Request()
            request.operate = True
            self.comfortable_stop.call_async(request)
            self.log("rain_comfortable_stop_requested")
        elif self.change_stop.service_is_ready():
            self.change_stop.call_async(ChangeOperationMode.Request())
            self.log("rain_stop_fallback_requested", reason="comfortable stop unavailable")

    def check_rain_parking(self):
        try:
            weather = self.world.get_weather()
        except RuntimeError as error:
            # A transient CARLA RPC failure must not kill the executor and
            # silently remove the Start/Goal subscriptions. Unknown weather
            # is never a dry-weather event or an authorization to resume.
            first_failure = not getattr(self, 'weather_observation_failed', False)
            self.weather_observation_failed = True
            if first_failure:
                self.log('carla_weather_observation_failed', reason=str(error))
                self.write_json('weather-observation.json', {
                    'state': 'UNAVAILABLE', 'reason': str(error),
                    'automatic_resume_allowed': False,
                })
            state = self.mode_coordinator.snapshot()
            if (state['state'] in ('DRIVING', 'DRIVE_PENDING') or
                    any(r['kind'] == 'drive' for r in state['pending'].values())):
                if first_failure:
                    self.mode_coordinator.fail('CARLA weather observation unavailable')
                if (not any(r['kind'] == 'stop' for r in state['pending'].values())
                        and self.change_stop.service_is_ready()):
                    self.change_stop.call_async(ChangeOperationMode.Request())
                    self.log('weather_observation_safety_stop_requested')
            return
        if getattr(self, 'weather_observation_failed', False):
            self.weather_observation_failed = False
            self.log('carla_weather_observation_recovered')
            self.write_json('weather-observation.json', {'state': 'AVAILABLE'})
        raining = weather.precipitation >= self.args.rain_threshold
        if (self.args.phase == 'persistent' and self.args.carla_map_suffix == '/Town03_Opt'
                and hasattr(self, 'gui_weather_runtime')):
            if self.gui_weather_runtime.tick(raining):
                return
        if not raining:
            if self.rain_limit_active:
                self.clear_rain_velocity_limit()
            if not self.rain_offset_reset:
                self.publish_lateral_offset(0.0, "dry_weather")
                return
            if self.rain_using_existing_route:
                # A route surviving rain is not authorization to enter
                # Autonomous. The user must explicitly issue a fresh Drive.
                self.rain_using_existing_route = False
                self.rain_dry_resume_requested = False
                self.log("rain_original_route_resume_suppressed", reason="fresh Drive required")
                self.write_json("gui-weather-status.json", {
                    "state": "CLEAR_MANUAL_DRIVE_REQUIRED", "automatic_resume": False,
                    "reason": "GUI legacy rain stop has no validated automatic weather executor",
                    "original_goal_preserved": True})
            # A dry transition arms the next rain event even when a previous
            # pull-over never produced ARRIVED (for example, a rejected path).
            self.rain_stage = "watching"
            self.rain_was_active = False
            return
        phase = self.iteration_state().get("phase")
        if phase not in {"READY_FOR_GOAL", "ROUTE_SET", "DRIVING", "STOPPED",
                         "RAIN_STOP_REQUESTED", "GOAL_RECEIVED"}:
            return
        if self.rain_stage == "watching" and not self.rain_was_active:
            egos = [actor for actor in self.world.get_actors().filter("vehicle.*")
                    if actor.attributes.get("role_name") == "ego_vehicle"]
            if len(egos) != 1:
                self.log("rain_parking_failed", reason=f"expected one Ego, found {len(egos)}")
                self.rain_stage = "done"
                return
            self.rain_was_active = True
            self.rain_stop_mode_requested = False
            self.rain_autonomous_requested = False
            self.rain_comfortable_released_at = None
            self.rain_last_stop_request = 0.0
            self.rain_stopped_since = None
            self.rain_shift_requested = False
            self.rain_parking_stop_requested = False
            self.rain_dry_resume_requested = False
            route_request = self.read_json("route-request.json")
            route_response = self.read_json("route-response.json")
            self.rain_using_existing_route = bool(
                self.route_state == RouteState.SET and
                route_response.get("success") and
                route_response.get("goal_generation") == route_request.get("goal_generation") and
                not route_request.get("allow_goal_modification", False)
            )
            initial_candidate = self.nearest_rain_parking_goal(egos[0])
            self.rain_candidate = None
            candidate_summary = None if initial_candidate is None else {
                "road_id": initial_candidate["lane"]["road_id"],
                "lane_id": initial_candidate["lane"]["lane_id"],
                "distance_m": initial_candidate["distance"],
                "forward_m": initial_candidate["longitudinal"],
                "right_m": initial_candidate["lateral"],
            }
            self.log("rain_detected", precipitation=weather.precipitation,
                     nearby_parking=candidate_summary)
            self.update_iteration_state(phase, nearby_parking=initial_candidate is not None,
                                        rain=weather.precipitation)
            self.rain_crossing = self.rain_crossing_ahead(egos[0])
            if (self.rain_crossing is not None and self.operation_mode is not None and
                    self.operation_mode[0] == OperationModeState.AUTONOMOUS and
                    self.route_state == RouteState.SET):
                # Do not accelerate through the junction only to brake at its
                # exit. This remains an Autoware speed limit and does not
                # override red lights, obstacles, or emergency stopping.
                limit = VelocityLimit()
                limit.stamp = self.get_clock().now().to_msg()
                limit.max_velocity = 4.0
                limit.sender = "interactive_rain_parking"
                self.rain_velocity_limit.publish(limit)
                self.rain_limit_active = True
                self.rain_stage = "passing_crossing"
                self.log("rain_stop_deferred_for_crossing", speed_limit_mps=4.0,
                         **self.rain_crossing)
            else:
                self.begin_rain_stop()
            return
        if self.rain_stage == "passing_crossing":
            egos = [actor for actor in self.world.get_actors().filter("vehicle.*")
                    if actor.attributes.get("role_name") == "ego_vehicle"]
            if len(egos) != 1:
                return
            if self.rain_crossing_cleared(egos[0]):
                self.log("rain_crossing_cleared", kind=self.rain_crossing["kind"])
                next_crossing = self.rain_crossing_ahead(egos[0])
                if next_crossing is not None:
                    self.rain_crossing = next_crossing
                    self.log("rain_stop_deferred_for_next_crossing", **next_crossing)
                else:
                    self.rain_crossing = None
                    self.begin_rain_stop()
            return
        if self.rain_stage == "stopping":
            egos = [actor for actor in self.world.get_actors().filter("vehicle.*")
                    if actor.attributes.get("role_name") == "ego_vehicle"]
            if len(egos) != 1 or self.operation_mode is None:
                return
            # CARLA actor velocity can briefly read zero between synchronous
            # control ticks while Autoware still reports forward motion. Use
            # localization odometry as the authoritative stop signal.
            if (self.last_odom_speed is None or self.last_odom_received_at is None or
                    time.monotonic() - self.last_odom_received_at > 1.0):
                self.rain_stopped_since = None
                return
            speed = self.last_odom_speed
            if speed >= 0.1:
                self.rain_stopped_since = None
                return
            if self.rain_stopped_since is None:
                self.rain_stopped_since = time.monotonic()
                self.log("rain_stop_stability_check_started", speed_mps=speed)
                return
            if time.monotonic() - self.rain_stopped_since < 2.0:
                return
            if self.operation_mode[0] != OperationModeState.STOP:
                if (time.monotonic() - self.rain_last_stop_request >= 2.0 and
                        self.change_stop.service_is_ready()):
                    self.rain_stop_mode_requested = True
                    self.rain_last_stop_request = time.monotonic()
                    future = self.change_stop.call_async(ChangeOperationMode.Request())
                    future.add_done_callback(self.after_rain_stop_mode)
                return
            # Keep the MRM braking command active until STOP mode is actually
            # confirmed. Releasing it in AUTONOMOUS resumes the old trajectory.
            if self.rain_comfortable_released_at is None and self.comfortable_stop.service_is_ready():
                request = OperateMrm.Request()
                request.operate = False
                self.comfortable_stop.call_async(request)
                self.rain_comfortable_released_at = time.monotonic()
                self.log("rain_comfortable_stop_released")
                return
            if (self.rain_comfortable_released_at is not None and
                    time.monotonic() - self.rain_comfortable_released_at < 1.0):
                return
            # Do not use the candidate captured while moving. Re-evaluate from
            # the actual stop pose so a short pull-over never becomes a loop.
            self.rain_candidate = self.nearest_rain_parking_goal(egos[0])
            if self.rain_candidate is None:
                self.update_iteration_state("STOPPED", rain_stop=True,
                                            reason="no same-direction right-side parking within range")
                self.log("rain_stop_without_parking",
                         max_distance_m=self.args.rain_parking_max_distance)
                self.rain_stage = "done"
                return
            self.log("rain_parking_candidate_selected",
                     road_id=self.rain_candidate["lane"]["road_id"],
                     lane_id=self.rain_candidate["lane"]["lane_id"],
                     lane_type=self.rain_candidate["lane"].get("lane_type", "parking"),
                     width_m=self.rain_candidate["sample"]["width"],
                     distance_m=self.rain_candidate["distance"],
                     forward_m=self.rain_candidate["longitudinal"])
            # A candidate beyond another junction is not a nearby, safe
            # pull-over even if its Euclidean distance is short. Remain
            # stopped rather than crossing an intersection to reach it.
            parking_crossing = self.rain_crossing_ahead(
                egos[0], self.rain_candidate["longitudinal"] + 5.0)
            if parking_crossing is not None:
                self.update_iteration_state("STOPPED", rain_stop=True,
                                            reason="crossing before nearby shoulder")
                self.log("rain_stop_without_parking", reason="crossing before shoulder",
                         crossing_kind=parking_crossing["kind"])
                self.rain_stage = "done"
                return
            goal = self.rain_rough_goal(self.rain_candidate)
            if goal is None:
                self.update_iteration_state("STOPPED", rain_stop=True,
                                            reason="adjacent driving lane projection failed")
                self.log("rain_stop_without_parking", reason="rough goal projection failed")
                self.rain_stage = "done"
                return
            # The route may have reached ARRIVED while MRM was decelerating.
            # Never re-enable Autonomous on an already completed route.
            self.rain_using_existing_route = (
                self.rain_using_existing_route and self.route_state == RouteState.SET
            )
            if self.rain_using_existing_route:
                # Preserve the user's mission. Side Shift operates on the
                # already planned route; rain must not replace its destination
                # with a short, artificial parking goal.
                current_request = self.read_json("route-request.json")
                self.rain_goal_generation = current_request.get("goal_generation")
                self.update_iteration_state("ROUTE_SET", rain_parking=True,
                                            original_route_preserved=True)
                self.log("rain_original_route_preserved",
                         goal_generation=self.rain_goal_generation)
                self.rain_stage = "routing"
                return
            self.update_iteration_state("READY_FOR_GOAL", rain_parking=True)
            previous_generation = self.goal_generation
            self.on_goal(goal, force_goal_modification=True, allow_same_lane=True)
            if self.goal_generation == previous_generation:
                self.log("rain_parking_failed", reason="parking Goal was rejected")
                self.rain_stage = "done"
                return
            self.rain_goal_generation = self.goal_generation
            self.rain_stage = "routing"
            return
        if self.rain_stage == "routing":
            response = self.read_json("route-response.json")
            if not (response.get("success") and
                    response.get("goal_generation") == self.rain_goal_generation):
                return
            if (self.operation_mode is None or not self.operation_mode[2] or
                    not self.last_trajectory_points):
                return
            if not self.rain_shift_requested:
                egos = [actor for actor in self.world.get_actors().filter("vehicle.*")
                        if actor.attributes.get("role_name") == "ego_vehicle"]
                if len(egos) != 1:
                    return
                start = egos[0].get_location()
                self.rain_shift_origin = (start.x, -start.y)
                limit = VelocityLimit()
                limit.stamp = self.get_clock().now().to_msg()
                limit.max_velocity = 1.5
                limit.sender = "interactive_rain_parking"
                self.rain_velocity_limit.publish(limit)
                self.rain_limit_active = True
                offset = LateralOffset()
                offset.stamp = self.get_clock().now().to_msg()
                # LateralOffset uses positive-left; the selected shoulder is
                # on Ego's right, hence the negative sign.
                # Do not aim at the geometric shoulder center. Controller and
                # MRM braking transients can add about a metre of lateral
                # overshoot, which is enough to climb Town03's raised curb.
                safe_offset = min(abs(float(self.rain_candidate["road_lateral"])), 3.0)
                offset.lateral_offset = -safe_offset
                self.lateral_offset.publish(offset)
                self.rain_offset_reset = False
                self.rain_shift_requested = True
                self.log("rain_side_shift_requested",
                         lateral_offset_m=offset.lateral_offset)
                return
            if not self.rain_autonomous_requested and self.change_autonomous.service_is_ready():
                if (self.rain_selected_speed_limit is None or
                        self.rain_selected_speed_limit_at is None or
                        time.monotonic() - self.rain_selected_speed_limit_at > 2.0 or
                        self.rain_selected_speed_limit > 1.51):
                    return
                self.rain_autonomous_requested = True
                future = self.change_autonomous.call_async(ChangeOperationMode.Request())
                self.rain_autonomous_future = future
                future.add_done_callback(self.after_rain_autonomous)
            return
        if self.rain_stage in ("parking", "parking_stopping"):
            egos = [actor for actor in self.world.get_actors().filter("vehicle.*")
                    if actor.attributes.get("role_name") == "ego_vehicle"]
            if len(egos) != 1 or self.rain_candidate is None:
                return
            ego = egos[0]
            transform = ego.get_transform()
            location = transform.location
            box = ego.bounding_box
            carla_yaw = math.radians(transform.rotation.yaw)
            center_x = (location.x + math.cos(carla_yaw) * box.location.x -
                        math.sin(carla_yaw) * box.location.y)
            center_y = (location.y + math.sin(carla_yaw) * box.location.x +
                        math.cos(carla_yaw) * box.location.y)
            ego_x, ego_y = center_x, -center_y
            ego_yaw = -math.radians(transform.rotation.yaw + box.rotation.yaw)
            nearby_samples = [sample for lane in self.rain_parking["lanes"]
                if (lane["road_id"], lane["section_index"], lane["lane_id"])
                in self.lanelets.connected_parking
                for sample in lane["samples"]
                if abs(normalize_degrees(math.degrees(sample["yaw"] - ego_yaw))) <= 35.0
                and abs(sample["z"] - location.z) <= 2.0]
            if not nearby_samples:
                return
            nearest_sample = min(nearby_samples,
                key=lambda sample: math.hypot(sample["x"] - ego_x, sample["y"] - ego_y))
            shoulder_distance = math.hypot(nearest_sample["x"] - ego_x,
                                           nearest_sample["y"] - ego_y)
            heading_error = abs(normalize_degrees(math.degrees(
                ego_yaw - nearest_sample["yaw"])))
            # Judge the complete CARLA bounding box against the shoulder's
            # actual width; center proximity alone can count a car protruding
            # into the driving lane or sidewalk as parked.
            relative_yaw = ego_yaw - nearest_sample["yaw"]
            lateral_error = abs(
                (ego_x - nearest_sample["x"]) * -math.sin(nearest_sample["yaw"]) +
                (ego_y - nearest_sample["y"]) * math.cos(nearest_sample["yaw"])
            )
            footprint_half_width = (abs(math.sin(relative_yaw)) * ego.bounding_box.extent.x +
                                    abs(math.cos(relative_yaw)) * ego.bounding_box.extent.y)
            inside_shoulder = (lateral_error + footprint_half_width + 0.05 <=
                               nearest_sample["width"] / 2.0)
            if (self.last_odom_speed is None or self.last_odom_received_at is None or
                    time.monotonic() - self.last_odom_received_at > 1.0):
                return
            speed = self.last_odom_speed
            if (self.rain_stage == "parking" and self.rain_shift_origin is not None and
                    math.hypot(ego_x - self.rain_shift_origin[0],
                               ego_y - self.rain_shift_origin[1]) >=
                    min(self.args.rain_parking_max_distance, 18.0)):
                self.log("rain_parking_distance_limit_stop", speed_mps=speed)
                if self.comfortable_stop.service_is_ready():
                    request = OperateMrm.Request()
                    request.operate = True
                    future = self.comfortable_stop.call_async(request)
                    future.add_done_callback(self.after_rain_shoulder_stop)
                    self.rain_parking_stop_requested = True
                    self.rain_stage = "parking_stopping"
                elif self.change_stop.service_is_ready():
                    self.change_stop.call_async(ChangeOperationMode.Request())
                    self.rain_stage = "parking_stopping"
                return
            # Trigger before reaching the centerline. Comfortable Stop still
            # needs braking distance, and waiting for route ARRIVED lets Goal
            # Planner steer back onto the ordinary road lane.
            if (self.rain_stage == "parking" and shoulder_distance <= 1.5 and
                    (heading_error <= self.args.rain_parking_max_heading_error or
                     shoulder_distance <= 0.35) and
                    self.comfortable_stop.service_is_ready()):
                request = OperateMrm.Request()
                request.operate = True
                future = self.comfortable_stop.call_async(request)
                future.add_done_callback(self.after_rain_shoulder_stop)
                self.rain_last_stop_request = 0.0
                self.rain_parking_stop_requested = True
                self.rain_stage = "parking_stopping"
                self.log("rain_shoulder_entry_stop_requested",
                         shoulder_distance_m=shoulder_distance, speed_mps=speed,
                         heading_error_deg=heading_error)
                return
            if self.rain_stage == "parking_stopping" and speed < 0.1:
                if self.operation_mode is None or self.operation_mode[0] != OperationModeState.STOP:
                    if (time.monotonic() - self.rain_last_stop_request >= 2.0 and
                            self.change_stop.service_is_ready()):
                        self.rain_last_stop_request = time.monotonic()
                        future = self.change_stop.call_async(ChangeOperationMode.Request())
                        future.add_done_callback(self.after_rain_stop_mode)
                    return
                if self.rain_parking_stop_requested and self.comfortable_stop.service_is_ready():
                    request = OperateMrm.Request()
                    request.operate = False
                    self.comfortable_stop.call_async(request)
                    self.rain_parking_stop_requested = False
                parked = (shoulder_distance <= 1.75 and inside_shoulder and
                          heading_error <= self.args.rain_parking_max_heading_error)
                self.update_iteration_state(
                    "STOPPED", rain_parking=True, rain_parking_complete=parked,
                    shoulder_distance_m=shoulder_distance, heading_error_deg=heading_error,
                    shoulder_lateral_error_m=lateral_error, footprint_fits=inside_shoulder
                )
                self.log("rain_parked_on_shoulder" if parked else "rain_parking_incomplete",
                         shoulder_distance_m=shoulder_distance, heading_error_deg=heading_error,
                         shoulder_lateral_error_m=lateral_error, footprint_fits=inside_shoulder,
                         speed_mps=speed, x=ego_x, y=ego_y)
                self.rain_stage = "done"

    def clear_rain_velocity_limit(self):
        command = VelocityLimitClearCommand()
        command.stamp = self.get_clock().now().to_msg()
        command.command = True
        command.sender = "interactive_rain_parking"
        self.rain_velocity_clear.publish(command)
        self.rain_limit_active = False
        self.log("rain_velocity_limit_cleared")

    def on_rain_speed_limit(self, message):
        self.rain_selected_speed_limit = float(message.max_velocity)
        self.rain_selected_speed_limit_at = time.monotonic()

    def after_rain_shoulder_stop(self, future):
        try:
            status = future.result().response
            self.log("rain_shoulder_stop_response", success=status.success,
                     code=status.code, message=status.message)
            if not status.success:
                self.log("rain_shoulder_stop_failed", reason="MRM request rejected")
                if self.change_stop.service_is_ready():
                    self.change_stop.call_async(ChangeOperationMode.Request())
        except Exception as error:
            self.log("rain_shoulder_stop_failed", reason=str(error))
            if self.change_stop.service_is_ready():
                self.change_stop.call_async(ChangeOperationMode.Request())

    def publish_lateral_offset(self, value: float, reason: str):
        offset = LateralOffset()
        offset.stamp = self.get_clock().now().to_msg()
        offset.lateral_offset = float(value)
        self.lateral_offset.publish(offset)
        self.rain_offset_reset = abs(value) < 1.0e-4
        self.log("lateral_offset_reset" if self.rain_offset_reset else "lateral_offset_requested",
                 lateral_offset_m=value, reason=reason)

    def after_rain_stop_mode(self, future):
        try:
            status = future.result().status
            self.log("rain_stop_mode_response", success=status.success,
                     code=status.code, message=status.message)
        except Exception as error:
            self.log("rain_stop_mode_failed", reason=str(error))

    def on_static_avoidance_stop_request(self, message):
        iteration = self.iteration_state().get("iteration")
        if iteration != self.static_avoidance_stop_iteration:
            self.static_avoidance_stop_objects.clear()
            self.static_avoidance_stop_iteration = iteration
        object_id = bytes(message.uuid)
        state = self.mode_coordinator.snapshot()
        if object_id in self.static_avoidance_stop_objects or state["state"] != "DRIVING":
            return
        if not self.change_stop.service_is_ready():
            return
        client = GuardedClient(
            self.change_stop.client, self.mode_coordinator, "stop",
            ticket=state["epoch"], source="static_avoidance",
        )
        self.static_avoidance_stop_objects.add(object_id)
        future = client.call_async(ChangeOperationMode.Request())

        def record_result(done):
            try:
                status = done.result().status
                self.log("static_avoidance_stop_response", object_id=object_id.hex(),
                         success=status.success, reason=status.message)
                if not status.success:
                    self.static_avoidance_stop_objects.discard(object_id)
            except Exception as error:
                self.log("static_avoidance_stop_response_error", reason=str(error))

        future.add_done_callback(record_result)

    def check_mode_hold(self):
        """Persistent HOLD supervision; disabled until coordinated deployment."""
        runtime = getattr(self, 'gui_weather_runtime', None)
        if runtime and runtime.process is not None and runtime.process.poll() is None:
            return
        state = self.mode_coordinator.snapshot()
        if state["state"] not in ("HOLD", "STOPPING", "ERROR"):
            return
        mode = self.operation_mode[0] if self.operation_mode else None
        if not verify_permit(self.log_dir):
            # Drive completion may remove its permit before the acknowledged
            # Passenger arrival STOP has accumulated fresh stationary evidence.
            # Continue observation only for that owned, final STOP.
            arrival = self.read_json("arrival.json")
            source = state.get("last_stop_source")
            supervisor = getattr(self, "passenger_arrival_supervisor", None)
            owned_stop = (
                source == {"epoch": state["epoch"], "source": "route_arrival"}
                or (
                    source == {"epoch": state["epoch"], "source": "hold_supervisor"}
                    and supervisor is not None
                    and supervisor[1:] == (
                        state["epoch"], self.passenger_goal_generation, self.passenger_route_uuid
                    )
                )
            )
            if not (
                getattr(self, "passenger_drive_queued", False)
                and state["state"] == "STOPPING"
                and state["final_stop"]
                and state["last_stop_ok"]
                and not state["pending"]
                and owned_stop
                and state["epoch"] in (self.passenger_expected_epoch, self.passenger_expected_epoch + 1)
                and self.route_state == RouteState.ARRIVED
                and arrival.get("goal_generation") == self.passenger_goal_generation
                and arrival.get("iteration") == self.iteration_state().get("iteration")
                and self.passenger_native_route is not None
                and self.passenger_route_uuid == bytes(self.passenger_native_route.uuid.uuid).hex()
                and mode == OperationModeState.STOP
            ):
                return
            try:
                shutdown_session_verified(self.log_dir)
            except (OSError, ValueError, KeyError, RuntimeError):
                return
        if not any(r["kind"] == "stop" for r in state["pending"].values()) and (mode != OperationModeState.STOP or
                (state["state"] in ("STOPPING", "ERROR") and not (state["final_stop"] and state["last_stop_ok"]))):
            GuardedClient(self.change_stop.client, self.mode_coordinator, 'stop',
                          source='hold_supervisor').call_async(ChangeOperationMode.Request())
            # Bind only this exact reassertion of the current arrival STOP.
            # Never adopt a user STOP or an intervening epoch/new Goal.
            if (getattr(self,'passenger_drive_queued',False)
                    and self.route_state==RouteState.ARRIVED
                    and self.goal_generation==self.passenger_goal_generation
                    and state.get('last_stop_source')=={'epoch':state['epoch'],'source':'route_arrival'}
                    and state['epoch'] in (self.passenger_expected_epoch,self.passenger_expected_epoch+1)):
                after=self.mode_coordinator.snapshot()
                if (after['epoch']==state['epoch']+1 and after.get('last_stop_source')==
                        {'epoch':after['epoch'],'source':'hold_supervisor'}):
                    self.passenger_arrival_supervisor=(state['epoch'],after['epoch'],
                        self.passenger_goal_generation,self.passenger_route_uuid)
            self.coordinator_stable_since = None
            self.log("coordinator_stop_reasserted", observed_mode=mode)
            return
        try:
            self.assert_stable_mission_stop()
            ego = [e for e in self.world.get_actors().filter("vehicle.*")
                   if e.attributes.get("role_name") == "ego_vehicle"][0]
            position = ego.get_location()
            now = time.monotonic()
            if self.coordinator_origin is None or position.distance(self.coordinator_origin) > 0.05:
                self.coordinator_origin = position
                self.coordinator_stable_since = now
            if self.coordinator_stable_since is not None and now - self.coordinator_stable_since >= 2.0:
                self.mode_coordinator.confirm_hold(True, expected_epoch=state["epoch"])
        except Exception as error:
            self.coordinator_origin = None
            self.coordinator_stable_since = None
            self.log("coordinator_hold_not_confirmed", reason=str(error))

    def after_rain_autonomous(self, future):
        self.rain_autonomous_future = None
        self.last_rain_autonomous_completed_at = time.monotonic()
        try:
            status = future.result().status
            self.log("rain_parking_autonomous_response", success=status.success,
                     code=status.code, message=status.message,
                     goal_generation=self.rain_goal_generation)
            if self.rain_stage != "routing":
                # The response does not authorize restoring a superseded rain
                # mission. This only fences local state: an already submitted
                # mode change may still have taken effect in Autoware.
                self.log("rain_autonomous_response_stale", stage=self.rain_stage)
                return
            if status.success:
                self.update_iteration_state("DRIVING", rain_parking=True,
                                            goal_generation=self.rain_goal_generation)
                self.rain_stage = "parking"
            else:
                self.rain_stage = "done"
                # A failed admission did not execute a parking manoeuvre. Remove
                # its lateral request so a later explicit Drive uses the user's
                # normal route; never report this as successful WEATHER_HOLD.
                self.publish_lateral_offset(0.0, "rain_parking_admission_rejected")
                self.update_iteration_state("STOPPED", rain_stop=True,
                                            parking_completed=False,
                                            reason=status.message)
                self.write_json("gui-weather-status.json", {
                    "state": "RAIN_PARKING_BLOCKED", "parking_completed": False,
                    "automatic_resume": False, "reason": status.message,
                    "required_integration": "validated WeatherWorkflow executor to GUI mission lifecycle"})
        except Exception as error:
            self.log("rain_parking_failed", reason=str(error))
            self.rain_stage = "done"

    def invalidate_rain_mission(self, reason):
        """Forget prior rain authorization before accepting a new mission."""
        if hasattr(self, "mode_coordinator"):
            self.mode_coordinator.invalidate()
        self.rain_using_existing_route = False
        self.rain_dry_resume_requested = False
        self.rain_goal_generation = None
        self.rain_autonomous_requested = False
        self.rain_candidate = None
        self.rain_stage = "watching"
        self.rain_was_active = False
        self.log("rain_mission_invalidated", reason=reason)

    def assert_no_rain_autonomous_inflight(self):
        future = self.rain_autonomous_future
        if future is not None:
            raise RuntimeError("rain autonomous request is still in flight; wait for it to finish")
        if self.route_transition_inflight:
            raise RuntimeError("route request is still in flight; wait for it to finish")

    def assert_stable_mission_stop(self):
        """Require fresh STOP and independently observed stationary Ego."""
        now = time.monotonic()
        if (self.operation_mode is None or not mode_confirmed(self.operation_mode[0],
                self.operation_mode_in_transition, self.mode_debug, self.mode_debug_received_at, now)):
            raise RuntimeError("stable STOP mode is required")
        if (self.last_rain_autonomous_completed_at is not None and
                self.mode_debug_received_at <= self.last_rain_autonomous_completed_at):
            raise RuntimeError("waiting for operation mode after rain autonomous response")
        if (self.last_odom_received_at is None or now - self.last_odom_received_at > 1.0 or
                self.last_odom_speed is None or self.last_odom_speed >= 0.1):
            raise RuntimeError("fresh stationary localization odometry is required")
        egos = [actor for actor in self.world.get_actors().filter("vehicle.*")
                if actor.attributes.get("role_name") == "ego_vehicle"]
        if len(egos) != 1 or egos[0].get_velocity().length() >= 0.1:
            raise RuntimeError("exactly one physically stationary Ego is required")

    def on_mode_debug(self, msg):
        if getattr(self,'passenger_port',None):self.passenger_inputs.put('debug',msg)
        self.mode_debug = msg
        self.mode_debug_received_at = time.monotonic()

    def town03_roundabout_waypoint(self, start_id, goal_id):
        """Use the outer entry when the default route chooses the failed fork.

        CARLA confirms a permitted lane-2/3 change here. The actual route still
        goes through Autoware's mission planner and normal planning/control.
        """
        if (self.args.carla_map_suffix != "/Town03_Opt" or not start_id or not goal_id
                or start_id == goal_id):
            return None
        import lanelet2
        import autoware_lanelet2_extension_python.regulatory_elements  # noqa: F401  (roundabout element)

        if self._town03_routing is None:
            osm = lanelet2.io.load(
                str(self.args.map_path),
                lanelet2.projection.LocalCartesianProjector(lanelet2.io.Origin(0, 0)),
            )
            rules = lanelet2.traffic_rules.create(
                lanelet2.traffic_rules.Locations.Germany,
                lanelet2.traffic_rules.Participants.Vehicle,
            )
            graph = lanelet2.routing.RoutingGraph(osm, rules)
            self._town03_routing = (osm, graph, rules)
        osm, graph, _rules = self._town03_routing
        start, goal = osm.laneletLayer[int(start_id)], osm.laneletLayer[int(goal_id)]
        original_path = graph.shortestPath(start, goal)
        original = list(original_path) if original_path else []
        if not original or not any(
            a.id == 2346 and b.id == 11640 for a, b in zip(original, original[1:])
        ):
            return None
        egos = [a for a in self.world.get_actors().filter("vehicle.*")
                if a.attributes.get("role_name") == "ego_vehicle"]
        if len(egos) != 1:
            return None
        ego_y = -egos[0].get_location().y
        # Keep the waypoint ahead of Ego, with room for Autoware to change lanes.
        if ego_y >= 90.0:
            via_id, target_y = 2369, 70.0
        elif ego_y >= 55.0:
            via_id, target_y = 12194, 38.0
        else:
            self.log("roundabout_waypoint_unavailable", ego_y=ego_y,
                     reason="insufficient distance before the fork")
            return None
        via = osm.laneletLayer[via_id]
        before_path, after_path = graph.shortestPath(start, via), graph.shortestPath(via, goal)
        before = list(before_path) if before_path else []
        after = list(after_path) if after_path else []
        candidate = before + after[1:]
        if not before or not after or any(
            a.id == 2346 and b.id == 11640
            for a, b in zip(candidate, candidate[1:])
        ):
            return None
        center = list(via.centerline)
        first, second = min(
            zip(center, center[1:]),
            key=lambda pair: abs((pair[0].y + pair[1].y) / 2 - target_y),
        )
        portion = max(0.0, min(1.0, (target_y - first.y) / (second.y - first.y)))
        waypoint = Pose()
        waypoint.position.x = first.x + portion * (second.x - first.x)
        waypoint.position.y = target_y
        yaw = math.atan2(second.y - first.y, second.x - first.x)
        waypoint.orientation.z = math.sin(yaw / 2)
        waypoint.orientation.w = math.cos(yaw / 2)
        self.log("roundabout_outer_lane_waypoint", via_lanelet=via_id,
                 original_route=[lane.id for lane in original],
                 candidate_route=[lane.id for lane in candidate],
                 waypoint_x=waypoint.position.x, waypoint_y=waypoint.position.y)
        return waypoint

    def forward_route_distance(self, start, goal, max_expansions: int = 20000):
        """Return CARLA's forward distance, including legal Town03 lateral links."""
        from collections import deque

        step = 2.0
        key = lambda waypoint: (
            waypoint.road_id,
            waypoint.section_id,
            waypoint.lane_id,
            round(waypoint.s / step),
        )
        queue = deque([(start, 0.0)])
        visited = {key(start)}
        while queue and len(visited) <= max_expansions:
            waypoint, distance = queue.popleft()
            if (
                waypoint.road_id == goal.road_id
                and waypoint.section_id == goal.section_id
                and waypoint.lane_id == goal.lane_id
                and abs(waypoint.s - goal.s) <= step * 2
            ):
                return distance
            candidates = list(waypoint.next(step))
            if self.args.carla_map_suffix == "/Town03_Opt":
                for direction, adjacent in (
                    (carla.LaneChange.Left, waypoint.get_left_lane()),
                    (carla.LaneChange.Right, waypoint.get_right_lane()),
                ):
                    if waypoint.lane_change not in (direction, carla.LaneChange.Both):
                        continue
                    if adjacent is None or adjacent.lane_type != carla.LaneType.Driving:
                        continue
                    if adjacent.road_id != waypoint.road_id or adjacent.lane_id * waypoint.lane_id <= 0:
                        continue
                    heading_delta = abs(normalize_degrees(
                        adjacent.transform.rotation.yaw - waypoint.transform.rotation.yaw
                    ))
                    if heading_delta <= 15.0:
                        candidates.append(adjacent)
            for next_waypoint in candidates:
                waypoint_key = key(next_waypoint)
                if waypoint_key not in visited:
                    visited.add(waypoint_key)
                    queue.append((next_waypoint, distance + step))
        return None

    def same_goal_lane_change_bpp_profile(self):
        """Read active BPP limits; never infer them from a stale YAML default."""
        if self._same_goal_fallback_bpp_profile is not None:
            return self._same_goal_fallback_bpp_profile
        node = "/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner"
        names = {
            "min_velocity_mps": "lane_change.trajectory.min_lane_changing_velocity",
            "max_lateral_accel_mps2": "lane_change.lateral_acceleration.max_values",
            "max_lateral_jerk_mps3": "lane_change.trajectory.lateral_jerk",
            "finish_buffer_m": "lane_change.lane_change_finish_judge_buffer",
            "min_prepare_duration_s": "lane_change.trajectory.min_prepare_duration",
        }
        values = {}
        for key, name in names.items():
            try:
                result = subprocess.run(
                    ["ros2", "param", "get", node, name],
                    capture_output=True, text=True, timeout=2.0, check=False,
                )
            except (OSError, subprocess.TimeoutExpired) as exc:
                self._same_goal_fallback_bpp_profile_error = f"PARAM_QUERY_FAILED:{name}:{exc}"
                return None
            if result.returncode != 0:
                self._same_goal_fallback_bpp_profile_error = (
                    f"PARAM_UNAVAILABLE:{name}:{result.stderr.strip()[:240]}")
                return None
            text = result.stdout.strip()
            if key == "max_lateral_accel_mps2":
                match = re.search(r"values are:\s*(\[[^\]]*\])", text)
                try:
                    raw = json.loads(match.group(1)) if match else []
                    values[key] = max(float(value) for value in raw)
                except (ValueError, TypeError):
                    self._same_goal_fallback_bpp_profile_error = f"PARAM_PARSE_FAILED:{name}"
                    return None
            else:
                match = re.search(r"value is:\s*(-?[0-9]+(?:\.[0-9]+)?)", text)
                if not match:
                    self._same_goal_fallback_bpp_profile_error = f"PARAM_PARSE_FAILED:{name}"
                    return None
                values[key] = float(match.group(1))
        self._same_goal_fallback_bpp_profile = values
        self._same_goal_fallback_bpp_profile_error = None
        return values

    def town03_preemptive_lane_change_waypoint(
        self, start_id, goal_id, goal_record, direct_route_distance, *, shoulder_approach=False, departure_shoulder=None
    ):
        """Prefer a verified forward-only continuation over a terminal lane change."""
        if (self.args.carla_map_suffix != "/Town03_Opt" or not start_id or not goal_id
                or start_id == goal_id):
            return None
        import lanelet2
        import autoware_lanelet2_extension_python.regulatory_elements  # noqa: F401  (roundabout element)
        from preemptive_lane_change import (
            early_adjacent_lane_waypoint,
            legal_same_goal_lane_change_waypoint,
            lane_change_space_assessment,
            route_topology_fallback_reason,
            same_goal_route_preview,
            same_goal_fallback_trigger,
        )

        if self._town03_routing is None:
            osm = lanelet2.io.load(
                str(self.args.map_path),
                lanelet2.projection.LocalCartesianProjector(lanelet2.io.Origin(0, 0)),
            )
            rules = lanelet2.traffic_rules.create(
                lanelet2.traffic_rules.Locations.Germany,
                lanelet2.traffic_rules.Participants.Vehicle,
            )
            graph = lanelet2.routing.RoutingGraph(osm, rules)
            self._town03_routing = (osm, graph, rules)
        osm, graph, _rules = self._town03_routing
        start = osm.laneletLayer[int(start_id)]
        goal_lane = osm.laneletLayer[int(goal_id)]
        if shoulder_approach:
            # The Route ends on a road alongside the shoulder. Use that lane
            # for the early-change witness and keep the original shoulder Goal.
            approach_lanes = [
                lane for lane in osm.laneletLayer
                if lane.rightBound.id == goal_lane.leftBound.id
                and 'subtype' in lane.attributes and lane.attributes['subtype'] == 'road'
                and _rules.canPass(lane)
            ]
            if len(approach_lanes) != 1:
                self.log("shoulder_early_lane_change_unavailable",
                         reason="unambiguous right-side approach lane not found", shoulder=goal_id)
                return None
            goal_lane = approach_lanes[0]
            goal_id = int(goal_lane.id)
        # The old helper checked only the final edge. A short change after a
        # junction was therefore silently left to BPP, which stopped there.
        # Reuse its existing space assessment and early-waypoint mechanism.
        native_path = list(graph.shortestPath(start, goal_lane) or [])
        changes = [(i, a, b) for i, (a, b) in enumerate(zip(native_path, native_path[1:]))
                   if int(b.id) not in {int(l.id) for l in graph.following(a)}]
        intermediate = shoulder_approach
        candidate_filter = None
        if changes and (shoulder_approach or int(changes[-1][2].id) != int(goal_id)):
            profile = self.same_goal_lane_change_bpp_profile()
            egos_for_space = [a for a in self.world.get_actors().filter('vehicle.*')
                             if a.attributes.get('role_name') == 'ego_vehicle']
            if profile is not None and len(egos_for_space) == 1:
                origin = egos_for_space[0].get_location()
                start_xy = (origin.x, -origin.y)
                lanes = {int(l.id): l for l in osm.laneletLayer}
                if departure_shoulder is not None:
                    from dynamic_routing.route_geometry import project

                    shoulder = lanes.get(int(departure_shoulder))
                    if (shoulder is not None and shoulder.leftBound.id == start.rightBound.id
                            and lanelet2.geometry.inside(
                                shoulder, lanelet2.core.BasicPoint2d(*start_xy))):
                        origin_projection = project([(p.x, p.y) for p in start.centerline], start_xy)
                        if origin_projection is not None:
                            start_xy = origin_projection[3]
                goal_xy = (goal_record['ros']['x'], goal_record['ros']['y'])
                if shoulder_approach:
                    from dynamic_routing.route_geometry import project

                    projection = project([(p.x, p.y) for p in goal_lane.centerline], goal_xy)
                    if projection is None:
                        return None
                    goal_xy = projection[3]

                def assess(source, target, before, after):
                    side = ('left' if getattr(graph.left(source), 'id', None) == target.id else 'right')
                    return lane_change_space_assessment(lanes, source, target, side,
                        after, before, goal_xy, start_xy, profile, routing=graph)
                index, source, target = changes[-1]
                space = assess(source, target, [int(l.id) for l in native_path[:index+1]],
                               [int(l.id) for l in native_path[index+1:]])
                intermediate = shoulder_approach or (
                    space.get('status') == 'INSUFFICIENT' and
                    space.get('reason') == 'LEGAL_CHANGE_SECTION_BELOW_BPP_LOWER_BOUND')
                if intermediate:
                    if space.get('status') == 'INSUFFICIENT':
                        self.log('intermediate_lane_change_space_insufficient', **space,
                                 from_lanelet=int(source.id), to_lanelet=int(target.id))
                    def candidate_filter(candidate):
                        source_id = candidate['lane_change_from_lanelet']
                        prefix = candidate['prefix_lanelets']
                        assessment = assess(lanes[source_id], lanes[candidate['lane_change_to_lanelet']],
                            prefix[:prefix.index(source_id)+1], candidate['suffix_lanelets'])
                        if assessment.get('status') != 'SUFFICIENT_LOWER_BOUND_ONLY':
                            return False
                        if not shoulder_approach:
                            return True
                        # Evaluate CARLA reachability before choosing the first
                        # checkpoint so a detour can give way to the next one.
                        map_position = lambda x, y: carla.Location(x=x, y=-y, z=origin.z)
                        goal_carla = self.carla_map.get_waypoint(
                            map_position(*goal_xy), lane_type=carla.LaneType.Driving)
                        via_carla = self.carla_map.get_waypoint(
                            map_position(candidate['x'], candidate['y']), lane_type=carla.LaneType.Driving)
                        start_carla = self.carla_map.get_waypoint(
                            origin, lane_type=carla.LaneType.Driving)
                        if not all((start_carla, via_carla, goal_carla)):
                            return False
                        before_m = self.forward_route_distance(start_carla, via_carla)
                        after_m = self.forward_route_distance(via_carla, goal_carla)
                        return (before_m is not None and after_m is not None and after_m >= 35.0
                                and before_m + after_m <= direct_route_distance + 4.0)
        if shoulder_approach and candidate_filter is None:
            return None
        search_diagnostics = []
        fallback_preview = None
        initial = early_adjacent_lane_waypoint(
            graph, start, goal_lane, 2.0, diagnostics=search_diagnostics,
            include_intermediate=intermediate, candidate_filter=candidate_filter,
            prefer_early_checkpoint=shoulder_approach,
        )
        fallback_route = False
        if initial is None:
            # The supplementary route is considered only for a diagnosed
            # terminal lane-change with no earlier legal transition on the
            # selected route. Empty candidates, planner safe=false, obstacle
            # states, and search timeouts are not fallback triggers.
            fallback_reason = route_topology_fallback_reason(
                search_diagnostics,
                enabled=self.args.enable_same_goal_lane_change_fallback and not shoulder_approach,
            )
            if fallback_reason is not None:
                import json
                terminal = search_diagnostics[-1].get("terminal_lane_change", [])
                original_ids = search_diagnostics[-1].get("original_lanelets", [])
                bpp_profile = self.same_goal_lane_change_bpp_profile()
                selected_space = None
                fallback_gate_reason = "SELECTED_ROUTE_COMPLETION_SPACE_NOT_CONFIRMED_INSUFFICIENT"
                if (bpp_profile is not None and len(terminal) == 2 and
                        len(original_ids) >= 2 and
                        int(terminal[-1]) == int(goal_id)):
                    source_id, target_id = map(int, terminal)
                    source_lane = osm.laneletLayer[source_id]
                    target_lane = osm.laneletLayer[target_id]
                    side = ("right" if getattr(graph.right(source_lane), "id", None) is not None
                            and int(graph.right(source_lane).id) == target_id else
                            ("left" if getattr(graph.left(source_lane), "id", None) is not None
                             and int(graph.left(source_lane).id) == target_id else None))
                    egos_for_space = [actor for actor in self.world.get_actors().filter("vehicle.*")
                                      if actor.attributes.get("role_name") == "ego_vehicle"]
                    if side and len(egos_for_space) == 1:
                        ros_goal = goal_record.get("ros", {})
                        lanes_by_id = {int(lane.id): lane for lane in osm.laneletLayer}
                        selected_space = lane_change_space_assessment(
                            lanes_by_id, source_lane, target_lane, side,
                            [target_id], original_ids[:-1],
                            (float(ros_goal["x"]), float(ros_goal["y"])),
                            (egos_for_space[0].get_location().x,
                             -egos_for_space[0].get_location().y),
                            bpp_profile,
                        )
                        fallback_gate_reason = selected_space.get("reason", "UNKNOWN")
                confirmed_fallback_reason = same_goal_fallback_trigger(
                    search_diagnostics, selected_space,
                    enabled=self.args.enable_same_goal_lane_change_fallback,
                )
                self.log("same_goal_lane_change_fallback_gate",
                         enabled=self.args.enable_same_goal_lane_change_fallback,
                         trigger=fallback_reason, bpp_profile=bpp_profile,
                         bpp_profile_error=self._same_goal_fallback_bpp_profile_error,
                         selected_route_completion=selected_space,
                         result=("CONFIRMED_INSUFFICIENT"
                                 if confirmed_fallback_reason is not None else "BLOCKED"),
                         reason=fallback_gate_reason,
                         start_lanelet=start_id, goal_lanelet=goal_id)
                if confirmed_fallback_reason is None:
                    if search_diagnostics:
                        self.log("preemptive_lane_change_waypoint_rejected",
                                 reason=search_diagnostics[-1]["reason"],
                                 search=search_diagnostics[-1],
                                 start_lanelet=start_id, goal_lanelet=goal_id,
                                 fallback_enabled=self.args.enable_same_goal_lane_change_fallback,
                                 fallback_selected=False)
                    return None
                project_root = Path(__file__).resolve().parents[2]
                marking_path = project_root / "config/maps/town03_v4_markings.json"
                try:
                    marking_data = json.loads(marking_path.read_text())
                    roundabouts = marking_data["roundabout_lanelets"]
                    missing_roundabouts = []
                    for lanelet_id in roundabouts:
                        try:
                            osm.laneletLayer[int(lanelet_id)]
                        except (KeyError, RuntimeError):
                            missing_roundabouts.append(int(lanelet_id))
                    if missing_roundabouts:
                        self.log("same_goal_lane_change_fallback_unavailable",
                                 reason="ROUNDABOUT_POLICY_MAP_MISMATCH",
                                 missing_roundabout_lanelets=missing_roundabouts,
                                 start_lanelet=start_id, goal_lanelet=goal_id)
                        return None
                except (OSError, ValueError, KeyError, TypeError) as exc:
                    self.log("same_goal_lane_change_fallback_unavailable",
                             reason="ROUNDABOUT_POLICY_UNAVAILABLE",
                             detail=str(exc), start_lanelet=start_id,
                             goal_lanelet=goal_id)
                    return None
                fallback_diagnostics = []
                initial = legal_same_goal_lane_change_waypoint(
                    graph, start, goal_lane, roundabout_lanelets=roundabouts,
                    diagnostics=fallback_diagnostics,
                )
                if initial is not None:
                    alternative_space = lane_change_space_assessment(
                        lanes_by_id,
                        osm.laneletLayer[int(initial["lane_change_from_lanelet"])],
                        osm.laneletLayer[int(initial["lane_change_to_lanelet"])],
                        initial["lane_change_direction"],
                        initial["suffix_lanelets"],
                        initial["prefix_lanelets"],
                        (float(ros_goal["x"]), float(ros_goal["y"])),
                        (egos_for_space[0].get_location().x,
                         -egos_for_space[0].get_location().y),
                        bpp_profile,
                    )
                    if alternative_space.get("status") == "SUFFICIENT_LOWER_BOUND_ONLY":
                        fallback_route = True
                        selected_route_length = sum(
                            lanelet2.geometry.length2d(osm.laneletLayer[int(lane_id)])
                            for lane_id in original_ids
                        )
                        initial["selected_route_space"] = selected_space
                        initial["alternative_route_space"] = alternative_space
                        fallback_preview = same_goal_route_preview(
                            selected_route_length, initial["route_length_m"],
                            selected_space,
                            initial["lane_change_from_lanelet"],
                            initial["lane_change_to_lanelet"],
                        )
                        if fallback_preview is None:
                            self.log("same_goal_lane_change_fallback_unavailable",
                                     reason="COMPARABLE_LANELET_ROUTE_DISTANCE_UNAVAILABLE",
                                     selected_route_length_m=selected_route_length,
                                     alternative_route_length_m=initial["route_length_m"],
                                     selected_route_space=selected_space)
                            return None
                        self.log("same_goal_lane_change_fallback_candidate",
                                 trigger=fallback_reason,
                                 native_route=fallback_diagnostics,
                                 route_preview=fallback_preview,
                                 **initial)
                    else:
                        self.log("same_goal_lane_change_fallback_unavailable",
                                 reason="ALTERNATIVE_COMPLETION_SPACE_NOT_CONFIRMED",
                                 selected_route_space=selected_space,
                                 alternative_route_space=alternative_space,
                                 candidate=initial)
                        initial = None
                else:
                    self.log("same_goal_lane_change_fallback_unavailable",
                             trigger=fallback_reason,
                             diagnostics=fallback_diagnostics,
                             start_lanelet=start_id, goal_lanelet=goal_id)
            if search_diagnostics:
                self.log("preemptive_lane_change_waypoint_rejected",
                         reason=search_diagnostics[-1]["reason"],
                         search=search_diagnostics[-1],
                         start_lanelet=start_id, goal_lanelet=goal_id,
                         fallback_enabled=self.args.enable_same_goal_lane_change_fallback,
                         fallback_selected=fallback_route)
            if initial is None:
                return None

        egos = [a for a in self.world.get_actors().filter("vehicle.*")
                if a.attributes.get("role_name") == "ego_vehicle"]
        goal = goal_record.get("carla", {})
        if len(egos) != 1 or not all(k in goal for k in ("x", "y", "z")):
            return None
        ego_location = egos[0].get_location()
        current_start_lanelet, _ = self.lanelets.nearest(
            ego_location.x, -ego_location.y
        )
        if str(current_start_lanelet) != str(start_id):
            self.log("preemptive_lane_change_waypoint_discarded",
                     reason="stale_start_lanelet_after_search",
                     searched_from_lanelet=start_id,
                     current_lanelet=current_start_lanelet,
                     goal_lanelet=goal_id)
            return None
        start_wp = self.carla_map.get_waypoint(
            ego_location, project_to_road=True, lane_type=carla.LaneType.Driving
        )
        goal_wp = self.carla_map.get_waypoint(
            carla.Location(x=goal["x"], y=goal["y"], z=goal["z"]),
            project_to_road=True, lane_type=carla.LaneType.Driving,
        )
        if start_wp is None or goal_wp is None:
            return None

        # Lanelet centerline endpoints can lie on an overlapping CARLA junction
        # lane. Move inward in 1m increments and accept only a CARLA route whose
        # total is within the 2m-step BFS quantization of the validated direct route.
        max_backoff = (2 if fallback_route or shoulder_approach else
                       max(2, int(initial["via_length_m"] // 2)))
        checked = []
        for backoff in range(2, max_backoff + 1):
            if fallback_route:
                fallback_diagnostics = []
                suggestion = legal_same_goal_lane_change_waypoint(
                    graph, start, goal_lane,
                    roundabout_lanelets=roundabouts,
                    backoff_m=float(backoff),
                    diagnostics=fallback_diagnostics,
                )
            else:
                suggestion = early_adjacent_lane_waypoint(
                    graph, start, goal_lane, float(backoff),
                    include_intermediate=intermediate, candidate_filter=candidate_filter,
                    prefer_early_checkpoint=shoulder_approach,
                )
            if suggestion is None:
                continue
            via_wp = self.carla_map.get_waypoint(
                carla.Location(x=suggestion["x"], y=-suggestion["y"],
                               z=ego_location.z),
                project_to_road=True, lane_type=carla.LaneType.Driving,
            )
            if via_wp is None:
                continue
            if fallback_route or shoulder_approach:
                projected_lanelet, projected_distance = self.lanelets.nearest(
                    suggestion["x"], suggestion["y"]
                )
                if (str(projected_lanelet) != str(suggestion["lanelet_id"]) or
                        projected_distance > self.args.max_lanelet_distance):
                    self.log("preemptive_lane_change_waypoint_candidate_rejected",
                             reason="CARLA_WAYPOINT_LANELET_PROJECTION_MISMATCH",
                             expected_lanelet=suggestion["lanelet_id"],
                             projected_lanelet=projected_lanelet,
                             projected_distance_m=projected_distance)
                    continue
            before_m = self.forward_route_distance(start_wp, via_wp)
            after_m = self.forward_route_distance(via_wp, goal_wp)
            total_m = None if before_m is None or after_m is None else before_m + after_m
            checked.append({"backoff_m": backoff, "before_m": before_m,
                            "after_m": after_m, "total_m": total_m,
                            "carla_lane": [via_wp.road_id, via_wp.section_id, via_wp.lane_id]})
            if (total_m is None or (shoulder_approach and after_m < 35.0)
                    or (not fallback_route and total_m > direct_route_distance + 4.0)):
                continue
            if fallback_route:
                if fallback_preview is None:
                    self.log("same_goal_lane_change_fallback_candidate_rejected",
                             reason="COMPARABLE_LANELET_ROUTE_DISTANCE_UNAVAILABLE",
                             direct_route_distance_m=direct_route_distance,
                             alternative_route_distance_m=total_m,
                             selected_route_space=initial.get("selected_route_space"))
                    continue
                fallback_preview["carla_forward_route_check"] = {
                    "to_waypoint_m": before_m, "waypoint_to_goal_m": after_m,
                    "checked_backoffs": checked,
                }
            waypoint = Pose()
            waypoint.position.x = suggestion["x"]
            waypoint.position.y = suggestion["y"]
            if shoulder_approach:
                waypoint.position.z = float(via_wp.transform.location.z)
            waypoint.orientation.z = math.sin(suggestion["yaw"] / 2.0)
            waypoint.orientation.w = math.cos(suggestion["yaw"] / 2.0)
            self.log("same_goal_lane_change_fallback_selected" if fallback_route
                     else "preemptive_lane_change_waypoint", **suggestion,
                     carla_forward_distance={"to_via_m": before_m,
                                            "via_to_goal_m": after_m,
                                            "direct_route_m": direct_route_distance,
                                            "checked": checked})
            if fallback_route:
                self._same_goal_route_preview = fallback_preview
                self.log("same_goal_lane_change_fallback_preview_ready",
                         **fallback_preview)
            return waypoint
        self.log("preemptive_lane_change_waypoint_rejected",
                 reason="no CARLA checkpoint matched the forward-only Lanelet2 route",
                 lanelet_route=initial, direct_route_distance_m=direct_route_distance,
                 checked=checked)
        return None

    def town03_select_goal_lanelet(self, goal_pose):
        """Resolve overlapping Town03 Goal Lanelets using Native rules and pose geometry."""
        import lanelet2
        import autoware_lanelet2_extension_python.regulatory_elements  # noqa: F401  (roundabout element)
        from preemptive_lane_change import select_goal_lanelet_by_pose

        if self._town03_routing is None:
            osm = lanelet2.io.load(
                str(self.args.map_path),
                lanelet2.projection.LocalCartesianProjector(lanelet2.io.Origin(0, 0)),
            )
            rules = lanelet2.traffic_rules.create(
                lanelet2.traffic_rules.Locations.Germany,
                lanelet2.traffic_rules.Participants.Vehicle,
            )
            graph = lanelet2.routing.RoutingGraph(osm, rules)
            self._town03_routing = (osm, graph, rules)
        osm, _graph, rules = self._town03_routing
        return select_goal_lanelet_by_pose(
            osm, rules, goal_pose,
            max_heading_error_deg=float(self.args.max_heading_error),
            same_surface_tolerance_m=0.10,
        )

    def town03_goal_lanelet_route_waypoint(self, start_id, goal_id, goal_record):
        """Disambiguate overlapping valid goal Lanelets without moving the Goal."""
        if (self.args.carla_map_suffix != "/Town03_Opt" or not start_id or not goal_id):
            return None
        import lanelet2
        import autoware_lanelet2_extension_python.regulatory_elements  # noqa: F401  (roundabout element)
        from preemptive_lane_change import goal_lanelet_disambiguation_waypoint

        if self._town03_routing is None:
            osm = lanelet2.io.load(
                str(self.args.map_path),
                lanelet2.projection.LocalCartesianProjector(lanelet2.io.Origin(0, 0)),
            )
            rules = lanelet2.traffic_rules.create(
                lanelet2.traffic_rules.Locations.Germany,
                lanelet2.traffic_rules.Participants.Vehicle,
            )
            graph = lanelet2.routing.RoutingGraph(osm, rules)
            self._town03_routing = (osm, graph, rules)
        osm, graph, rules = self._town03_routing
        ros_goal = goal_record["ros"]
        goal_pose = Pose()
        goal_pose.position.x = float(ros_goal["x"])
        goal_pose.position.y = float(ros_goal["y"])
        goal_pose.position.z = float(ros_goal.get("z", 0.0))
        orientation = ros_goal["quaternion"]
        goal_pose.orientation.x = float(orientation["x"])
        goal_pose.orientation.y = float(orientation["y"])
        goal_pose.orientation.z = float(orientation["z"])
        goal_pose.orientation.w = float(orientation["w"])
        egos = [actor for actor in self.world.get_actors().filter("vehicle.*")
                if actor.attributes.get("role_name") == "ego_vehicle"]
        if len(egos) != 1:
            self.log("goal_lanelet_route_disambiguation_unavailable",
                     reason="EXPECTED_EXACTLY_ONE_EGO", ego_count=len(egos))
            return None
        ego_location = egos[0].get_location()
        start_xy = (float(ego_location.x), -float(ego_location.y))
        bpp_profile = self.same_goal_lane_change_bpp_profile()
        diagnostic = goal_lanelet_disambiguation_waypoint(
            osm, graph, rules, start_id, goal_id, goal_pose,
            start_xy=start_xy, bpp_profile=bpp_profile,
        )
        self.log("goal_lanelet_route_disambiguation",
                 start_lanelet=int(start_id), validated_goal_lanelet=int(goal_id),
                 **diagnostic)
        if diagnostic.get("status") != "WAYPOINT_SELECTED":
            return None
        data = diagnostic["waypoint"]
        waypoint = Pose()
        waypoint.position.x = data["x"]
        waypoint.position.y = data["y"]
        waypoint.position.z = data["z"]
        waypoint.orientation.z = math.sin(data["yaw_rad"] / 2.0)
        waypoint.orientation.w = math.cos(data["yaw_rad"] / 2.0)
        return waypoint

    def validate_goal_route(self, goal_record, allow_same_lane=False):
        """Reject disconnected/degenerate CARLA lane routes before Autoware sees them."""
        ego_actors = [
            actor
            for actor in self.world.get_actors().filter("vehicle.*")
            if actor.attributes.get("role_name") == "ego_vehicle"
        ]
        if len(ego_actors) != 1:
            raise RuntimeError(f"expected exactly one CARLA Ego, found {len(ego_actors)}")
        ego_location = ego_actors[0].get_location()
        start_lanelet, _ = self.lanelets.nearest(ego_location.x, -ego_location.y)
        goal_lanelet = goal_record["validation"]["lanelet_id"]
        start_waypoint = self.carla_map.get_waypoint(
            ego_location, project_to_road=True, lane_type=carla.LaneType.Driving
        )
        goal_carla = goal_record["carla"]
        goal_waypoint = self.carla_map.get_waypoint(
            carla.Location(x=goal_carla["x"], y=goal_carla["y"], z=goal_carla["z"]),
            project_to_road=True,
            lane_type=carla.LaneType.Driving,
        )
        if start_waypoint is None or goal_waypoint is None:
            raise RuntimeError("CARLA could not resolve the Ego or Goal to a driving lane")
        if (not allow_same_lane and start_lanelet is not None and start_lanelet == goal_lanelet and
                goal_record["validation"].get("carla_lane_type") != "Parking"):
            # Native Autoware supports a one-lanelet route. Do not force a
            # lateral Goal merely to escape the old blanket rejection. Verify
            # forward progress independently of the BFS's 4m goal tolerance.
            key = lambda w: (w.road_id,w.section_id,w.lane_id)
            if key(start_waypoint)!=key(goal_waypoint):
                raise RuntimeError("same-Lanelet Goal has ambiguous CARLA lane identity")
            delta = goal_waypoint.s-start_waypoint.s
            if abs(delta)<=1e-6:
                raise RuntimeError("Goal coincides with Ego on the same Lanelet; select a Goal ahead")
            probe_step = min(.5,abs(delta)/2)
            probes = [w for w in start_waypoint.next(probe_step)
                      if key(w)==key(start_waypoint) and abs(w.s-start_waypoint.s)>1e-6]
            if not probes or (probes[0].s-start_waypoint.s)*delta<=0:
                raise RuntimeError("Goal is not forward of Ego on the same Lanelet")
        route_distance = self.forward_route_distance(start_waypoint, goal_waypoint)
        if route_distance is None:
            raise RuntimeError(
                "no forward-connected CARLA driving-lane path exists from the Ego to this "
                "Goal; choose a Goal on a connected lane"
            )
        return start_lanelet, goal_lanelet, route_distance

    def check_route_request_timeout(self):
        if getattr(self,'initial_route',None) is not None:
            return  # The initial transaction has its own bounded phase watchdog.
        if self.pending_goal_since is None or time.monotonic() - self.pending_goal_since < 8.0:
            return
        generation = getattr(self, "pending_goal_generation", None)
        phase = getattr(self, "pending_route_phase", None) or "set_route_points"
        self.pending_goal_since = None
        if hasattr(self, "pending_goal_generation"):
            self.pending_goal_generation = None
        self.pending_route_phase = None
        is_current = generation == self.goal_generation
        if is_current:
            # The service call itself cannot be retracted after transmission,
            # but its response must not keep the GUI selection gate locked.
            self.expired_route_generation = generation
            self.route_transition_inflight = False
            self.route_outcome_unknown = True
        state = self.iteration_state()
        generation = generation if generation is not None else state.get("goal_generation")
        if phase == "clear_route":
            message = (
                "No clear_route response before the client deadline; the previous Route "
                "may or may not have been cleared. Outcome is unknown. A later Goal/Start "
                "must resolve it; any late response for this request will be ignored."
            )
        else:
            message = (
                "No Route API response before the client deadline; the Mission Planner may "
                "already have applied the route. Outcome is unknown. A later Goal/Start may "
                "replace it. A late response can only be reconciled with the same owned Route."
            )
        self.write_json(
            "route-response.json",
            {"success": False, "code": -1, "message": message,
             "outcome": "UNKNOWN_TIMEOUT", "phase": phase,
             "iteration": state.get("iteration"),
             "goal_generation": generation},
        )
        if is_current:
            self.update_iteration_state("READY_FOR_GOAL", route_error=message)
        self.log("route_request_timeout", generation=generation, phase=phase, reason=message)

    def iteration_state(self) -> dict:
        path = self.log_dir / "iteration-state.json"
        try:
            value = json.loads(path.read_text(encoding="utf-8"))
            return value if isinstance(value, dict) else {}
        except (FileNotFoundError, json.JSONDecodeError):
            return {}

    def read_json(self, name: str) -> dict:
        try:
            value = json.loads((self.log_dir / name).read_text(encoding="utf-8"))
            return value if isinstance(value, dict) else {}
        except (FileNotFoundError, json.JSONDecodeError):
            return {}

    def update_iteration_state(self, phase: str, **fields):
        if self.args.phase != "persistent":
            return
        value = self.iteration_state()
        value.update(phase=phase, updated_at=time.strftime("%Y-%m-%dT%H:%M:%S%z"), **fields)
        self.write_json("iteration-state.json", value)

    def log(self, event: str, **fields):
        record = {"wall_time": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "event": event, **fields}
        line = json.dumps(record, sort_keys=True)
        with self.events_path.open("a", encoding="utf-8") as stream:
            stream.write(line + "\n")
        self.get_logger().info(line)

    def write_json(self, name: str, value: dict):
        target = self.log_dir / name
        temporary = target.with_suffix(target.suffix + f".tmp.{os.getpid()}")
        temporary.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        temporary.replace(target)

    def update_same_goal_route_preview(self, status, **fields):
        preview = self._same_goal_route_preview
        if preview is None:
            return
        record = {**preview, **fields, "status": status,
                  "wall": time.time(), "goal_generation": self.goal_generation}
        self.write_json("same-goal-route-preview.json", record)

    def sparse_goal_surface_reference(self, selection, waypoint):
        """Correlate a coarse Native lane's height to its physical road station.

        Only absent 2D click height may use this evidence. Two-point boundaries
        encode a straight height chord, not CARLA's cubic elevation profile.
        Both ends must agree with CARLA height and the clicked road/lane/section;
        an overlap, other deck or unrelated road is never resolved by tolerance.
        """
        rejected = [r for r in selection.get('rejected', [])
                    if r.get('reason') == 'GOAL_SURFACE_MISMATCH']
        if len(rejected) != 1:
            return None
        detail = rejected[0]
        lane = self._town03_routing[0].laneletLayer[int(detail['lanelet_id'])]
        if len(lane.leftBound) != 2 or len(lane.rightBound) != 2:
            return None
        points = list(lane.centerline)
        if len(points) < 2 or not math.isfinite(detail['surface_z_m']):
            return None
        anchors = []
        for a, b in ((points[0], points[1]), (points[-1], points[-2])):
            length = math.hypot(b.x-a.x, b.y-a.y)
            if length <= 1e-9:
                return None
            fraction = min(0.5/length, 0.5)  # stay inside the lane's end seam
            x, y, z = (float(getattr(a, k)+fraction*(getattr(b, k)-getattr(a, k)))
                       for k in ('x', 'y', 'z'))
            wp = self.carla_map.get_waypoint(carla.Location(x=x, y=-y, z=z),
                project_to_road=True, lane_type=carla.LaneType.Driving)
            if (wp is None or (wp.road_id, wp.lane_id, wp.section_id) !=
                    (waypoint.road_id, waypoint.lane_id, waypoint.section_id) or
                    math.hypot(x-wp.transform.location.x, -y-wp.transform.location.y) > self.args.max_lane_distance or
                    abs(z-wp.transform.location.z) > 0.10):
                return None
            anchors.append(dict(native_z_m=z, carla_z_m=float(wp.transform.location.z),
                                s=float(wp.s)))
        if not min(a['s'] for a in anchors) <= waypoint.s <= max(a['s'] for a in anchors):
            return None
        return dict(lanelet_id=int(detail['lanelet_id']), z=float(detail['surface_z_m']),
                    section_id=waypoint.section_id, s=float(waypoint.s), anchors=anchors)

    def validate(self, pose, purpose: str) -> dict:
        x, y = float(pose.position.x), float(pose.position.y)
        if not all(math.isfinite(v) for v in (x, y, pose.position.z)):
            raise ValueError("pose contains a non-finite position")
        ros_yaw = quaternion_yaw(pose.orientation)
        carla_x, carla_y = x, -y
        carla_yaw = normalize_degrees(-math.degrees(ros_yaw))
        location = carla.Location(x=carla_x, y=carla_y, z=0.5)
        accepted_lane_types = carla.LaneType.Driving
        if purpose == "goal":
            # A pull-over goal is intentionally outside the driving lane. CARLA
            # parking lanes are converted to Lanelet2 road_shoulder geometry.
            accepted_lane_types |= carla.LaneType.Parking
        waypoint = self.carla_map.get_waypoint(
            location, project_to_road=True, lane_type=accepted_lane_types
        )
        # Corrected Town03 maps include connected Lanelet2 shoulders whose
        # OpenDRIVE lane type is Shoulder rather than Parking.
        if purpose == "goal" and self.args.carla_map_suffix == "/Town03_Opt":
            shoulder = self.carla_map.get_waypoint(
                location, project_to_road=True, lane_type=carla.LaneType.Shoulder)
            if shoulder is not None:
                key = (shoulder.road_id, shoulder.section_id, shoulder.lane_id)
                point = shoulder.transform.location
                distance = math.hypot(carla_x - point.x, carla_y - point.y)
                old = waypoint.transform.location if waypoint is not None else None
                if (key in self.lanelets.connected_parking and distance <= self.args.max_lane_distance
                        and (old is None or distance < math.hypot(carla_x-old.x,carla_y-old.y))):
                    waypoint = shoulder
        if waypoint is None:
            raise ValueError("no CARLA driving lane exists near the selected pose")
        wp = waypoint.transform
        parking_goal = purpose == "goal" and waypoint.lane_type in (
            carla.LaneType.Parking, carla.LaneType.Shoulder)
        lane_type = "Parking" if parking_goal else str(waypoint.lane_type)
        road_distance = math.hypot(carla_x - wp.location.x, carla_y - wp.location.y)
        if road_distance > self.args.max_lane_distance:
            raise ValueError(
                f"selected pose is {road_distance:.2f} m from the nearest CARLA driving lane "
                f"(limit {self.args.max_lane_distance:.2f} m)"
            )
        heading_error = abs(normalize_degrees(carla_yaw - wp.rotation.yaw))
        if heading_error > self.args.max_heading_error:
            raise ValueError(
                f"selected heading differs from the CARLA lane direction by {heading_error:.1f} deg "
                f"(limit {self.args.max_heading_error:.1f} deg)"
            )
        lanelet_id, lanelet_distance = self.lanelets.nearest(x, y)
        lanelet_selection = None
        if purpose == "goal" and self.args.carla_map_suffix == "/Town03_Opt":
            lanelet_selection = self.town03_select_goal_lanelet(pose)
            if lanelet_selection.get("status") != "SELECTED":
                error = ValueError(
                    "no passable Lanelet2 Goal matches position, direction and surface: "
                    + str(lanelet_selection.get("reason", "UNKNOWN")))
                error.validation_diagnostics = lanelet_selection
                error.carla_surface_reference = {
                    "road_id": waypoint.road_id, "lane_id": waypoint.lane_id,
                    "lane_type": lane_type, "z": float(wp.location.z),
                    "distance_m": road_distance, "heading_error_deg": heading_error,
                    "max_distance_m": float(self.args.max_lane_distance),
                    "max_heading_error_deg": float(self.args.max_heading_error)}
                if pose.position.z == 0.0 and waypoint.lane_type == carla.LaneType.Driving:
                    sparse = self.sparse_goal_surface_reference(lanelet_selection, waypoint)
                    if sparse is not None:
                        error.carla_surface_reference['verified_sparse_native_surface'] = sparse
                raise error
            lanelet_id = str(lanelet_selection["selected_lanelet_id"])
            if waypoint.lane_type == carla.LaneType.Shoulder:
                lane = self._town03_routing[0].laneletLayer[int(lanelet_id)]
                tags = lane.attributes
                keys = ('subtype', 'carla_road_id', 'carla_section_index', 'carla_lane_id')
                mapped = tuple(str(tags[key]) if key in tags else None for key in keys)
                expected = ('road_shoulder', str(waypoint.road_id),
                            str(waypoint.section_id), str(waypoint.lane_id))
                if mapped != expected:
                    raise ValueError('Goal does not match the connected Town03 shoulder in both maps')
        maximum_lanelet_distance = (max(6.0, self.args.max_lanelet_distance)
                                    if parking_goal else self.args.max_lanelet_distance)
        if lanelet_distance > maximum_lanelet_distance:
            raise ValueError(
                f"selected pose is {lanelet_distance:.2f} m from a Lanelet2 road lane "
                f"(limit {maximum_lanelet_distance:.2f} m)"
            )
        if purpose == "start":
            for actor in self.world.get_actors().filter("vehicle.*"):
                if actor.attributes.get("role_name") == "ego_vehicle":
                    continue
                other = actor.get_location()
                if math.hypot(carla_x - other.x, carla_y - other.y) < 5.0:
                    raise ValueError(f"spawn collision risk: vehicle actor {actor.id} is within 5 m")
        return {
            "ros": {
                "frame_id": "map",
                "x": x,
                "y": y,
                "z": float(pose.position.z),
                "yaw_rad": ros_yaw,
                "quaternion": {
                    "x": float(pose.orientation.x),
                    "y": float(pose.orientation.y),
                    "z": float(pose.orientation.z),
                    "w": float(pose.orientation.w),
                },
            },
            "carla": {
                "x": carla_x,
                "y": carla_y,
                "z": max(0.3, float(wp.location.z) + 0.3),
                "roll_deg": 0.0,
                "pitch_deg": 0.0,
                "yaw_deg": carla_yaw,
                "spawn_point": f"{carla_x:.6f},{carla_y:.6f},{max(0.3, float(wp.location.z) + 0.3):.6f},0,0,{carla_yaw:.6f}",
            },
            "validation": {
                "carla_map": self.world.get_map().name,
                "carla_road_id": waypoint.road_id,
                "carla_lane_id": waypoint.lane_id,
                "carla_lane_type": lane_type,
                "carla_native_lane_type": str(waypoint.lane_type),
                "carla_lane_distance_m": road_distance,
                "carla_lane_yaw_deg": wp.rotation.yaw,
                "heading_error_deg": heading_error,
                "lanelet_id": lanelet_id,
                "lanelet_distance_m": lanelet_distance,
                **({"lanelet_selection": lanelet_selection}
                   if lanelet_selection is not None else {}),
            },
        }

    @staticmethod
    def require_map_frame(header):
        if header.frame_id not in ("map", "/map"):
            raise ValueError(f"pose frame must be map, got {header.frame_id!r}")

    def on_start(self, message: PoseWithCovarianceStamped):
        validating_pose = False
        try:
            if self.args.phase == "persistent":
                phase = self.iteration_state().get("phase")
                if (phase == "DRIVING" and self.operation_mode is not None and
                        self.operation_mode[0] == OperationModeState.STOP and
                        self.last_odom_received_at is not None and
                        time.monotonic() - self.last_odom_received_at <= 1.0 and
                        self.last_odom_speed is not None and self.last_odom_speed < 0.1):
                    egos = [actor for actor in self.world.get_actors().filter("vehicle.*")
                            if actor.attributes.get("role_name") == "ego_vehicle"]
                    if len(egos) == 1:
                        velocity = egos[0].get_velocity()
                        speed = math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)
                        if speed < 0.1:
                            self.update_iteration_state("STOPPED", state_reconciled=True)
                            self.log("start_phase_reconciled", previous_phase=phase,
                                     odom_speed_mps=self.last_odom_speed, carla_speed_mps=speed)
                            phase = "STOPPED"
                if phase not in {"SELECT_START", "READY_FOR_GOAL", "ROUTE_SET", "STOPPED"}:
                    raise RuntimeError(f"cannot select a Start while session is {phase}")
                status_path = self.log_dir / "ui-command.status"
                if not status_path.exists():
                    raise RuntimeError("Start dispatcher is not running")
                status = status_path.read_text(encoding="utf-8")
                if status.startswith(("RUNNING ", "QUEUED ")) or (
                    self.log_dir / "ui-command.request"
                ).exists():
                    raise RuntimeError("another control command is running")
            validating_pose = True
            self.assert_no_rain_autonomous_inflight()
            if self.args.phase == "persistent":
                self.assert_stable_mission_stop()
            self.require_map_frame(message.header)
            record = self.validate(message.pose.pose, "start")
            self.invalidate_rain_mission("new_start")
            from route_ownership import RouteOwnership
            RouteOwnership(self.mode_coordinator).selection('USER_START_CHANGED',self.goal_generation+1,invalidate_mode=False)
            self.goal_generation += 1
            record["selected_at"] = time.strftime("%Y-%m-%dT%H:%M:%S%z")
            selection_id = str(time.time_ns())
            self.write_json("selected-start-pose.json", {"valid": True, "selection_id": selection_id, "selected_start": record["ros"], "validation": record["validation"]})
            self.write_json("converted-carla-spawn.json", {"valid": True, "selection_id": selection_id, "converted_carla_spawn": record["carla"], "validation": record["validation"]})
            if self.args.phase == "persistent":
                request_path = self.log_dir / "ui-command.request"
                temporary = self.log_dir / f"ui-command.request.tmp.{os.getpid()}"
                try:
                    temporary.write_text("apply\n", encoding="utf-8")
                    os.link(temporary, request_path)
                finally:
                    temporary.unlink(missing_ok=True)
            self.log("start_pose_accepted", **record)
        except Exception as error:
            if validating_pose:
                self.write_json("converted-carla-spawn.json", {"valid": False, "reason": str(error)})
            self.write_json("last-selection-error.json", {"type": "start", "reason": str(error)})
            self.log("start_pose_rejected", reason=str(error))
            if self.args.phase == 'persistent':
                status = self.log_dir / 'ui-command.status'
                current = status.read_text() if status.exists() else ''
                if (not current.startswith(('RUNNING ', 'QUEUED ')) and
                        not (self.log_dir / 'ui-command.request').exists()):
                    temporary = self.log_dir / f'ui-command.status.tmp.{os.getpid()}'
                    temporary.write_text(f'REJECTED start — {error}\n')
                    os.replace(temporary, status)

    def fit_normal_road_goal(self, message, record):
        """Keep the selected lane/station while fitting an out-of-road Goal body."""
        if (self.args.carla_map_suffix != '/Town03_Opt' or
                record['validation'].get('carla_lane_type') != 'Driving'):
            return message, record
        egos = [a for a in self.world.get_actors().filter('vehicle.*')
                if a.attributes.get('role_name') == 'ego_vehicle']
        if len(egos) != 1 or egos[0].type_id != 'vehicle.ford.crown':
            return message, record
        import yaml
        from road_goal_alignment import fit_road_goal
        info = yaml.safe_load((Path(__file__).resolve().parents[2] /
            'config/vehicles/ford_crown/vehicle_info.param.yaml').read_text())['/**']['ros__parameters']
        wp = self.carla_map.get_waypoint(carla.Location(
            x=record['ros']['x'], y=-record['ros']['y'], z=.5),
            project_to_road=True, lane_type=carla.LaneType.Driving)
        if wp is None:
            raise ValueError('Goal lane center is unavailable')
        expected = record['validation']
        if (wp.road_id, wp.lane_id) != (expected['carla_road_id'], expected['carla_lane_id']):
            raise ValueError('Goal lane identity changed during footprint check')
        center = dict(x=wp.transform.location.x, y=-wp.transform.location.y,
                      yaw_rad=-math.radians(wp.transform.rotation.yaw))
        fitted, adjustment = fit_road_goal(record['ros'], center,
            [polygon for _, polygon in self.lanelets.lanelets], info)
        if adjustment is None:
            return message, record
        candidate = deepcopy(message)
        candidate.pose.position.x = fitted['x']; candidate.pose.position.y = fitted['y']
        for key,value in fitted['quaternion'].items():
            setattr(candidate.pose.orientation,key,value)
        result = self.validate(candidate.pose, 'goal')
        if result['validation']['lanelet_id'] != expected['lanelet_id']:
            raise ValueError('Goal footprint correction would change the selected lane')
        result['requested_goal'] = record.get('requested_goal', record['ros'])
        if 'goal_surface_adjustment' in record:
            result['goal_surface_adjustment'] = record['goal_surface_adjustment']
        result['goal_adjustment'] = adjustment
        self.log('goal_footprint_aligned', requested_goal=record['ros'],
                 goal=result['ros'], **adjustment)
        return candidate, result

    def on_rviz_goal(self, message: PoseStamped):
        self.on_goal(message, rviz_goal=True)

    def on_goal(self, message: PoseStamped, force_goal_modification=False, allow_same_lane=False,
                passenger_goal=False, *, rviz_goal=False):
        adapter = getattr(self, 'gui_mode_adapter', None)
        if adapter is not None:
            adapter.cancel_pending_drive('new Goal received')
        transport = getattr(self,'initial_transport_future',None)
        if transport is not None and not transport.done() and not force_goal_modification and not passenger_goal:
            self.queued_dijkstra_goal = (deepcopy(message), rviz_goal)
            self.initial_queue_epoch = self.mode_coordinator.snapshot()['epoch']
            self.write_json('route-response.json',dict(success=False,code=-1,
                message='newer Goal queued; earlier Route outcome pending',
                iteration=self.iteration_state().get('iteration'),goal_generation=self.goal_generation))
            self.log('initial_goal_queued',supersedes_generation=self.goal_generation)
            return
        if (getattr(self,'initial_route',None) is not None and not force_goal_modification
                and not passenger_goal):
            if self.pending_route_phase != 'dijkstra_prepare':
                # One transport at a time. Newer selections replace the queued one;
                # no old transport can later overwrite an already submitted new Goal.
                self.queued_dijkstra_goal = (deepcopy(message), rviz_goal)
                self.initial_queue_epoch = self.mode_coordinator.snapshot()['epoch']
                self.write_json('route-response.json',dict(success=False,code=-1,
                    message='newer Goal queued; previous request cannot authorize Drive',
                    iteration=self.iteration_state().get('iteration'),goal_generation=self.goal_generation))
                self.log('initial_goal_queued',supersedes_generation=self.goal_generation)
                return
            self.finish_initial_route('SUPERSEDED_BY_NEW_GOAL')
        port=getattr(self,'passenger_port',None)
        if not passenger_goal and port is not None and port.request:
            key=port.request['request_id'];self.passenger_search_cancel.set();port.cancel(key,'USER_GOAL_CHANGED')
            self.passenger_cleanup=self.passenger_actor_id is not None and not getattr(self,'passenger_removal_accepted',False)
            if self.passenger_drive_queued:
                self.gui_mode_adapter.stop(ChangeOperationMode.Request(),ChangeOperationMode.Response())
        profile=(getattr(getattr(self,'gui_weather_runtime',None),'forward',None) or {})
        if not passenger_goal and any(p.get('stop_goal_window') and p.get('write_sent')
                                      for p in profile.get('parameters',[])):
            reason='Passenger Goal search settings are being restored; retry Goal after HOLD'
            self.write_json('last-selection-error.json',dict(type='goal',reason=reason))
            self.log('goal_pose_rejected',reason=reason)
            return
        selection_id = time.time_ns()
        raw_goal = goal_input_record(message)
        if raw_goal is not None:
            self.write_json("last-goal-input.json", {"selection_id": selection_id,
                "received_wall": time.time(), "requested_goal": raw_goal})
            self.log("goal_pose_received", selection_id=selection_id, requested_goal=raw_goal)
        self._same_goal_route_preview = None
        self.write_json("same-goal-route-preview.json", {
            "status": "CLEARED", "wall": time.time(),
            "goal_generation": self.goal_generation + 1,
        })
        try:
            self.assert_no_rain_autonomous_inflight()
            if not force_goal_modification and self.args.phase == "persistent":
                self.assert_stable_mission_stop()
        except RuntimeError as error:
            failure = goal_error_record(error, message, selection_id)
            self.write_json("last-selection-error.json", failure)
            self.log("goal_pose_rejected", **failure)
            return
        # An RViz/user Goal is a normal road mission. Never let the persistent
        # offset from an earlier rain pull-over bend this route through a
        # shoulder. Internal rain goals explicitly set force_goal_modification.
        if not force_goal_modification:
            self.publish_lateral_offset(0.0, "manual_goal")
        state = self.iteration_state()
        persistent_ready = self.args.phase == "persistent" and state.get("phase") in {
            "READY_FOR_GOAL",
            "ROUTE_SET",
            "DRIVING",
            "STOPPED",
            "GOAL_RECEIVED",
            "ARRIVED_STOP_REQUESTED",
        }
        if self.args.phase != "active" and not persistent_ready:
            self.log("goal_pose_rejected", reason="run interactive_demo.sh apply before selecting a goal")
            return
        # Validation can reject a Goal before it is assigned a generation. Keep
        # that expected failure from escaping the callback's error handler and
        # terminating the manager (which would also stop Start/Goal reception).
        generation = None
        try:
            if self.args.phase == "persistent" and state.get("phase") != "READY_FOR_GOAL":
                mode = self.operation_mode[0] if self.operation_mode is not None else None
                egos = [
                    actor
                    for actor in self.world.get_actors().filter("vehicle.*")
                    if actor.attributes.get("role_name") == "ego_vehicle"
                ]
                if mode != OperationModeState.STOP or len(egos) != 1:
                    raise RuntimeError("new Goal requires STOP mode and exactly one Ego")
                velocity = egos[0].get_velocity()
                speed = math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)
                if speed >= 0.1:
                    raise RuntimeError(f"new Goal requires physical stop; Ego speed is {speed:.3f} m/s")
            self.require_map_frame(message.header)
            try:
                record = self.validate(message.pose, "goal")
            except ValueError as error:
                projection = None if force_goal_modification else project_zero_height_rviz_goal(
                    message, error, allow_parking=rviz_goal)
                if projection is None:
                    raise
                candidate, adjustment = projection
                record = self.validate(candidate.pose, "goal")
                eligible = {str(r['lanelet_id']) for r in error.validation_diagnostics['rejected']
                            if r.get('reason') == 'GOAL_SURFACE_MISMATCH'}
                if (str(record['validation']['lanelet_id']) not in eligible or
                        record['validation']['carla_road_id'] != adjustment['carla_road_id'] or
                        record['validation']['carla_lane_id'] != adjustment['carla_lane_id'] or
                        (adjustment['source']=='LANELET_PARKING_SURFACE' and
                         record['validation']['carla_lane_type']!='Parking')):
                    raise ValueError('Goal surface projection changed the verified lane identity')
                record['requested_goal'] = {**record['ros'], 'z': 0.0}
                record['goal_surface_adjustment'] = adjustment
                message = candidate
                self.log('goal_surface_projected', selection_id=selection_id,
                         requested_goal=raw_goal, goal=record['ros'], adjustment=adjustment)
            if not force_goal_modification:
                message, record = self.fit_normal_road_goal(message, record)
            start_lanelet, goal_lanelet, route_distance = self.validate_goal_route(
                record, allow_same_lane=allow_same_lane
            )
            initial_dijkstra = (getattr(self,'initial_dijkstra_enabled',False)
                and self.args.carla_map_suffix == '/Town03_Opt' and self.args.phase == 'persistent'
                and not force_goal_modification and not passenger_goal
                and record['validation'].get('carla_lane_type') == 'Driving')
            passenger_early_waypoint = False
            waypoint = None if initial_dijkstra else self.town03_roundabout_waypoint(start_lanelet, goal_lanelet)
            if waypoint is None and not initial_dijkstra:
                approach = ((rviz_goal or passenger_goal)
                            and record['validation'].get('carla_lane_type') == 'Parking')
                if approach:
                    pickup_stop = getattr(self, 'passenger_departure_stop', None) if passenger_goal else None
                    departure_shoulder = (
                        pickup_stop[0].lanelet_id if pickup_stop
                        and self.passenger_leg in ('waypoint','dropoff')
                        and pickup_stop[0].stop_strategy == 'SHOULDER_STOP' else None
                    )
                    try:
                        waypoint = self.town03_preemptive_lane_change_waypoint(
                            start_lanelet, goal_lanelet, record, route_distance, shoulder_approach=True,
                            departure_shoulder=departure_shoulder,
                        )
                    except (ValueError, RuntimeError) as error:
                        self.log('shoulder_early_lane_change_unavailable', reason=str(error))
                    passenger_early_waypoint = passenger_goal and waypoint is not None
                    if passenger_goal and waypoint is None:
                        waypoint = self.town03_preemptive_lane_change_waypoint(
                            start_lanelet, goal_lanelet, record, route_distance
                        )
                else:
                    waypoint = self.town03_preemptive_lane_change_waypoint(
                        start_lanelet, goal_lanelet, record, route_distance
                    )
            if waypoint is None and not initial_dijkstra:
                waypoint = self.town03_goal_lanelet_route_waypoint(
                    start_lanelet, goal_lanelet, record
                )
            if not self.mission_planner_route.wait_for_service(timeout_sec=1.0):
                raise RuntimeError(
                    "Autoware mission planner is not available "
                    "(/planning/set_lanelet_route has no server); restart the interactive session"
                )
            if not force_goal_modification:
                self.invalidate_rain_mission("new_goal")
            from route_ownership import RouteOwnership
            if not force_goal_modification:
                RouteOwnership(self.mode_coordinator).selection('USER_GOAL_CHANGED',self.goal_generation+1,invalidate_mode=False)
            self.goal_generation += 1
            generation = self.goal_generation
            if self._same_goal_route_preview is not None:
                self._same_goal_route_preview["goal_generation"] = generation
                self._same_goal_route_preview["wall"] = time.time()
                self._same_goal_route_preview["status"] = "PREVIEW"
                self.write_json("same-goal-route-preview.json", self._same_goal_route_preview)
            else:
                self.write_json("same-goal-route-preview.json", {
                    "status": "CLEARED", "wall": time.time(),
                    "goal_generation": generation,
                })
            self.route_waypoints_by_generation[generation] = [waypoint] if waypoint else []
            self.passenger_early_waypoint_generation = generation if passenger_early_waypoint else None
            self.passenger_early_waypoint_goal = deepcopy(message) if passenger_early_waypoint else None
            allow_modification = (
                force_goal_modification or
                (not rviz_goal and record["validation"].get("carla_lane_type") == "Parking")
            )
            self.route_allow_modification_by_generation[generation] = allow_modification
            self.route_selected_lanelet_by_generation[generation] = goal_lanelet
            if passenger_goal and getattr(self,'passenger_leg',None)=='pickup':
                from route_ownership import _plain
                if not hasattr(self,'route_pickup_context_by_generation'):self.route_pickup_context_by_generation={}
                call=self.passenger_port.request
                pickup_epoch=self.passenger_expected_epoch+1
                if self.mode_coordinator.ticket()!=pickup_epoch:
                    raise RuntimeError('PICKUP_STOP_EPOCH_CHANGED_BEFORE_ROUTE')
                self.route_pickup_context_by_generation[generation]=dict(request_id=call['request_id'],
                    generation=generation,epoch=pickup_epoch,
                    pickup_map=[call['pickup'][k]for k in ('x','y','z')],
                    selected_goal=_plain(message.pose),selected_goal_lanelet=int(goal_lanelet))
            iteration = state.get("iteration") if self.args.phase == "persistent" else None
            self.write_json("selected-goal-pose.json", {"valid": True, "iteration": iteration, "goal_generation": generation, "selected_goal": record["ros"], "validation": record["validation"],
                **{k:record[k] for k in ('requested_goal','goal_adjustment','goal_surface_adjustment') if k in record}})
            self.write_json(
                "route-request.json",
                {
                    "service": "/api/routing/set_route" if initial_dijkstra else "/api/routing/set_route_points",
                    "phase": "dijkstra_prepare" if initial_dijkstra else "route_pending",
                    "allow_goal_modification": allow_modification,
                    "goal": record["ros"],
                    "waypoints": [{"x": pose.position.x, "y": pose.position.y}
                                  for pose in self.route_waypoints_by_generation[generation]],
                    "iteration": iteration,
                    "goal_generation": generation,
                },
            )
            self.write_json(
                "route-response.json",
                {"success": False, "code": -1, "message": "route request pending", "iteration": iteration,
                 "goal_generation": generation},
            )
            state_fields = {"goal_generation": generation}
            if not force_goal_modification:
                state_fields.update(rain=False, rain_parking=False, route_error=None)
            self.update_iteration_state("GOAL_RECEIVED", **state_fields)
            self.log(
                "goal_pose_accepted",
                generation=generation,
                route_check={"start_lanelet": start_lanelet, "goal_lanelet": goal_lanelet,
                             "carla_forward_distance_m": route_distance},
                **record,
            )
            if initial_dijkstra:
                self.begin_initial_route(message,record,generation)
                return
            if (self.route_state == RouteState.UNSET and
                    not self.route_outcome_unknown):
                self.request_route(message, generation)
            else:
                if not self.clear_route.wait_for_service(timeout_sec=2.0):
                    raise RuntimeError("/api/routing/clear_route is unavailable")
                # Cover clear_route as well as set_route_points with the same
                # generation fence and finite watchdog. If the old Route outcome
                # is unknown, this asynchronous clear is the first half of the
                # replacement transaction and must not lock Start/Goal forever.
                self.pending_goal_since = time.monotonic()
                self.pending_goal_generation = generation
                self.pending_route_phase = "clear_route"
                self.route_transition_inflight = True
                try:
                    from route_ownership import send_route
                    context=getattr(self,'route_pickup_context_by_generation',{}).get(generation)
                    future = send_route(self.mode_coordinator,'passenger' if context else 'gui',lambda:self.clear_route.call_async(ClearRoute.Request()),
                                        generation=generation,action='clear',pickup_context=context,
                                        mission_id=context['request_id'] if context else None,
                                        expected_epoch=context['epoch'] if context else None)
                except Exception:
                    self.route_outcome_unknown = True
                    raise
                self.log("clear_route_dispatched", generation=generation,
                         iteration=iteration)
                future.add_done_callback(lambda done: self.after_clear(done, message, generation))
        except Exception as error:
            failed_phase = getattr(self, "pending_route_phase", None)
            self.route_transition_inflight = False
            self.pending_goal_since = None
            self.pending_goal_generation = None
            self.pending_route_phase = None
            self.update_same_goal_route_preview(
                "ROUTE_REJECTED", route_response_message=str(error))
            failure = {"success": False, "code": -1, "message": str(error),
                       "iteration": state.get("iteration")}
            if generation is not None:
                failure["goal_generation"] = generation
            if failed_phase:
                failure.update(outcome="UNKNOWN_EXCEPTION", phase=failed_phase)
                self.route_outcome_unknown = True
            self.write_json("route-response.json", failure)
            selection_failure = goal_error_record(error, message, selection_id)
            self.write_json("last-selection-error.json", selection_failure)
            self.pending_goal_since = None
            self.pending_goal_generation = None
            self.update_iteration_state("READY_FOR_GOAL", route_error=str(error))
            self.log("goal_pose_rejected", **selection_failure)

    def after_clear(self, future, message, generation):
        expired_generation = getattr(self, "expired_route_generation", None)
        if generation != self.goal_generation or generation == expired_generation:
            self.log("stale_route_clear_response_ignored", generation=generation,
                     reason=("newer_goal_or_start_selected"
                             if generation != self.goal_generation else "request_timed_out"))
            return
        self.route_transition_inflight = False
        if getattr(self, "pending_goal_generation", None) == generation:
            self.pending_goal_generation = None
        if getattr(self, "pending_route_phase", None) == "clear_route":
            self.pending_route_phase = None
        self.pending_goal_since = None
        try:
            response = future.result()
            if not response.status.success:
                raise RuntimeError(f"clear route failed: {response.status.code} {response.status.message}")
            self.route_outcome_unknown = False
            self.log("route_cleared", generation=generation,
                     code=response.status.code, message=response.status.message)
            self.request_route(message, generation)
        except Exception as error:
            # A missing/exceptional clear response does not establish which
            # Route is active. Keep later requests on the explicit clear path.
            self.route_outcome_unknown = True
            self.update_same_goal_route_preview(
                "ROUTE_REJECTED", route_response_message=str(error))
            self.write_json("route-response.json", {
                "success": False, "code": -1, "message": str(error),
                "outcome": "UNKNOWN_EXCEPTION", "phase": "clear_route",
                "iteration": self.iteration_state().get("iteration"),
                "goal_generation": generation,
            })
            self.update_iteration_state("READY_FOR_GOAL", route_error=str(error))
            self.log("route_request_failed", generation=generation, reason=str(error))

    def on_initial_native_route(self, message):
        self.initial_route_observed = message
        self.initial_route_observed_at = time.monotonic()
        self.log('native_route_observed',generation=self.goal_generation,
                 route_uuid=bytes(message.uuid.uuid).hex(),
                 preferred_lanelets=[s.preferred_primitive.id for s in message.segments])

    def begin_initial_route(self, message, record, generation):
        import hashlib,uuid
        token = uuid.uuid4().hex
        self.initial_route = dict(token=token,generation=generation,message=deepcopy(message),
            epoch=self.mode_coordinator.snapshot()['epoch'],goal=record['ros'],
            map_sha256=hashlib.sha256(Path(self.args.map_path).read_bytes()).hexdigest())
        self.pending_goal_generation = generation
        self.pending_goal_since = time.monotonic()
        self.pending_route_phase = 'dijkstra_prepare'
        self.route_transition_inflight = True
        self.write_json('dijkstra-initial-request.json',dict(state='PREPARING',token=token,
            deadline=time.time()+8.,iteration=self.iteration_state().get('iteration'),
            goal_generation=generation,goal=record['ros'],map_sha256=self.initial_route['map_sha256']))
        status_path = self.log_dir/'ui-command.status'
        status = status_path.read_text() if status_path.exists() else ''
        if not status.startswith(('RUNNING ','QUEUED ')):
            status_path.write_text('ROUTE PENDING — Dijkstra calculation and Native validation\n')
        self.log('initial_dijkstra_requested',generation=generation,token=token)

    def finish_initial_route(self, reason, success=False, route_uuid=None):
        context = self.initial_route
        if context is None:
            return
        if not success:
            self.expired_route_generation = context['generation']
        self.write_json('dijkstra-initial-request.json',dict(token=context['token'],
            state='APPLIED' if success else 'FAILED',reason=reason))
        result = dict(success=success,code=0 if success else -1,message=reason,
            iteration=self.iteration_state().get('iteration'),goal_generation=context['generation'],
            initial_dijkstra=True,route_applied=success,route_uuid=route_uuid)
        if self.queued_dijkstra_goal is not None:
            result.update(success=False,route_applied=False,message='superseded by queued Goal')
        self.write_json('route-response.json',result)
        self.update_iteration_state('ROUTE_SET' if result['success'] else 'READY_FOR_GOAL',
            goal_generation=context['generation'],route_error=None if success else reason)
        self.log('initial_dijkstra_applied' if success else 'initial_dijkstra_failed',
            token=context['token'],**result)
        if result['success']:
            status_path = self.log_dir/'ui-command.status'
            status = status_path.read_text() if status_path.exists() else ''
            if not status.startswith(('RUNNING ','QUEUED ')):
                status_path.write_text('READY — Dijkstra Route applied; press Drive\n')
        if not success:
            self.write_json('last-selection-error.json',dict(type='goal',reason=reason))
            status_path = self.log_dir/'ui-command.status'
            status = status_path.read_text() if status_path.exists() else ''
            if not status.startswith(('RUNNING ','QUEUED ')):
                status_path.write_text('REJECTED goal — '+reason+'\n')
        self.initial_route = None
        self.pending_goal_since = self.pending_goal_generation = self.pending_route_phase = None
        self.route_transition_inflight = False

    def poll_initial_route(self):
        if self.initial_route is None:
            if (self.queued_dijkstra_goal is not None and not self.route_transition_inflight
                    and getattr(self,'initial_transport_future',None) is None):
                (message,rviz_goal),self.queued_dijkstra_goal = self.queued_dijkstra_goal,None
                if self.mode_coordinator.snapshot()['epoch'] == self.initial_queue_epoch:
                    self.on_goal(message, rviz_goal=rviz_goal)
                else:
                    self.log('initial_queued_goal_cancelled',reason='STOP epoch changed')
            return
        context = self.initial_route
        try:
            if (context['generation'] != self.goal_generation or
                    context['epoch'] != self.mode_coordinator.snapshot()['epoch']):
                self.queued_dijkstra_goal = None
                raise RuntimeError('INITIAL_GOAL_OR_STOP_EPOCH_SUPERSEDED')
            if self.pending_goal_since is None or time.monotonic()-self.pending_goal_since > 8.:
                self.route_outcome_unknown = self.pending_route_phase != 'dijkstra_prepare'
                raise RuntimeError('INITIAL_ROUTE_TIMEOUT: '+str(self.pending_route_phase))
            if self.pending_route_phase == 'dijkstra_prepare':
                path = self.log_dir/'dijkstra-initial-response.json'
                if not path.exists():
                    return
                response = json.loads(path.read_text())
                if response.get('token') != context['token']:
                    return  # A prior Goal's late helper result cannot submit this Goal.
                if response.get('state') != 'READY':
                    raise RuntimeError(response.get('reason','INITIAL_NATIVE_VALIDATION_FAILED'))
                if any(response.get(k) != v for k,v in (
                        ('goal_generation',context['generation']),
                        ('iteration',self.iteration_state().get('iteration')),
                        ('map_sha256',context['map_sha256']))):
                    raise RuntimeError('INITIAL_NATIVE_CONTEXT_CHANGED')
                self.assert_stable_mission_stop()
                context['native'] = response
                self.log('initial_native_validated',generation=context['generation'],
                    token=context['token'],lanelets=response['lanelets'])
                if self.route_state == RouteState.UNSET and not self.route_outcome_unknown:
                    self.dispatch_initial_route(context['generation'])
                else:
                    if not self.clear_route.service_is_ready():
                        raise RuntimeError('clear_route unavailable')
                    from route_ownership import send_route
                    self.pending_goal_since = time.monotonic()
                    self.pending_route_phase = 'clear_route'
                    future = send_route(self.mode_coordinator,'gui',
                        lambda:self.clear_route.call_async(ClearRoute.Request()),
                        generation=context['generation'],action='clear',expected_epoch=context['epoch'])
                    self.log('clear_route_dispatched',generation=context['generation'])
                    future.add_done_callback(lambda done:self.after_clear(done,context['message'],context['generation']))
            elif self.pending_route_phase == 'dijkstra_verify' and context.get('api_success'):
                route = self.initial_route_observed
                expected = context['native']['lanelets']
                if (route is None or self.initial_route_observed_at <= context['sent'] or
                        self.route_state != RouteState.SET):
                    return
                actual = [s.preferred_primitive.id for s in route.segments]
                goal = context['message'].pose
                uuid = bytes(route.uuid.uuid).hex()
                q,p = route.goal_pose.orientation,goal.orientation
                if (actual != expected or uuid == context['previous_uuid'] or
                        math.hypot(route.goal_pose.position.x-goal.position.x,
                                   route.goal_pose.position.y-goal.position.y) > .05 or
                        abs(q.x*p.x+q.y*p.y+q.z*p.z+q.w*p.w) < .99999):
                    raise RuntimeError('INITIAL_NATIVE_ROUTE_APPLICATION_MISMATCH')
                self.assert_stable_mission_stop()
                self.finish_initial_route('Dijkstra Native Route applied and observed',True,uuid)
        except Exception as error:
            self.finish_initial_route(str(error))

    def dispatch_initial_route(self, generation):
        context = self.initial_route
        if context is None or context['generation'] != generation or generation != self.goal_generation:
            return
        self.assert_stable_mission_stop()
        if not self.set_segment_route.service_is_ready():
            raise RuntimeError('/api/routing/set_route unavailable')
        request = SetRoute.Request()
        request.header.frame_id = 'map'
        request.header.stamp = self.get_clock().now().to_msg()
        request.goal = deepcopy(context['message'].pose)
        request.option.allow_goal_modification = False
        for item in context['native']['segments']:
            segment = RouteSegment()
            segment.preferred = RoutePrimitive(id=int(item['preferred']),type='lane')
            segment.alternatives = [RoutePrimitive(id=int(l),type='lane')
                for l in item['primitives'] if l != item['preferred']]
            request.segments.append(segment)
        context['sent'] = time.monotonic()
        context['previous_uuid'] = (bytes(self.initial_route_observed.uuid.uuid).hex()
                                  if self.initial_route_observed is not None else None)
        self.pending_goal_since = context['sent']
        self.pending_goal_generation = generation
        self.pending_route_phase = 'dijkstra_set'
        self.route_transition_inflight = True
        self.write_json('route-request.json',dict(service='/api/routing/set_route',
            iteration=self.iteration_state().get('iteration'),goal_generation=generation,
            goal=context['goal'],lanelets=context['native']['lanelets'],token=context['token']))
        from route_ownership import send_route
        future = send_route(self.mode_coordinator,'gui',lambda:self.set_segment_route.call_async(request),
            generation=generation,goal=request.goal,request=request,expected_epoch=context['epoch'])
        self.initial_transport_future = future
        self.log('route_api_dispatched',generation=generation,service='/api/routing/set_route',token=context['token'])
        future.add_done_callback(lambda done:self.after_set_route(done,generation))

    def request_route(self, message, generation):
        if generation != self.goal_generation:
            return
        if getattr(self,'initial_route',None) is not None:
            self.dispatch_initial_route(generation)
            return
        if not self.set_route.wait_for_service(timeout_sec=2.0):
            self.route_transition_inflight = False
            reason = "set_route_points service unavailable"
            self.pending_goal_since = None
            self.pending_goal_generation = None
            self.update_same_goal_route_preview(
                "ROUTE_REJECTED", route_response_message=reason)
            self.write_json("route-response.json", {"success": False, "code": -1, "message": reason,
                                                     "goal_generation": generation})
            self.update_iteration_state("READY_FOR_GOAL", route_error=reason)
            self.log("route_request_failed", generation=generation, reason=reason)
            return
        request = SetRoutePoints.Request()
        request.header.frame_id = "map"
        request.header.stamp = self.get_clock().now().to_msg()
        request.option.allow_goal_modification = self.route_allow_modification_by_generation.get(
            generation, False
        )
        request.goal = message.pose
        request.waypoints = self.route_waypoints_by_generation.get(generation, [])
        self.pending_goal_since = time.monotonic()
        self.pending_goal_generation = generation
        self.pending_route_phase = "set_route_points"
        self.route_transition_inflight = True
        try:
            from route_ownership import send_route
            context=getattr(self,'route_pickup_context_by_generation',{}).get(generation)
            future = send_route(self.mode_coordinator,'passenger' if context else 'gui',lambda:self.set_route.call_async(request),
                                generation=generation,goal=request.goal,request=request,pickup_context=context,
                                mission_id=context['request_id'] if context else None,
                                expected_epoch=context['epoch'] if context else None,
                                selected_goal_lanelet=self.route_selected_lanelet_by_generation.get(generation))
        except Exception:
            self.route_transition_inflight = False
            self.pending_goal_since = None
            self.pending_goal_generation = None
            self.pending_route_phase = None
            self.route_outcome_unknown = True
            self.update_same_goal_route_preview(
                "ROUTE_REJECTED", route_response_message="set_route_points call failed")
            raise
        self.update_same_goal_route_preview("ROUTE_REQUESTED")
        self.log("route_api_dispatched", generation=generation,
                 iteration=self.iteration_state().get("iteration"),
                 service="/api/routing/set_route_points")
        future.add_done_callback(lambda done: self.after_set_route(done, generation))

    def after_set_route(self, future, generation):
        if future is getattr(self,'initial_transport_future',None):
            self.initial_transport_future = None
        expired_generation = getattr(self, "expired_route_generation", None)
        if generation==self.goal_generation and generation==expired_generation:
            state=self.mode_coordinator.snapshot()
            ownership=state.get('route_ownership') or {}
            lease=ownership.get('lease') or {}
            receipt=ownership.get('pending') or {}
            route=getattr(self,'initial_route_observed',None)
            uuid=list(route.uuid.uuid) if route is not None else []
            if (self.route_state==RouteState.SET and any(uuid)
                    and uuid==ownership.get('route_uuid') and lease.get('phase')=='ACTIVE'
                    and lease.get('epoch')==state['epoch'] and lease.get('generation')==generation
                    and receipt.get('token') is not None
                    and receipt['token']==getattr(future,'token',None)
                    and receipt.get('owner')=='gui' and receipt.get('family')=='normal'
                    and receipt.get('action')=='set' and receipt.get('revision')==lease.get('revision')
                    and receipt.get('mission_id')==lease.get('mission_id')
                    and receipt.get('epoch')==state['epoch'] and receipt.get('generation')==generation
                    and receipt.get('observed_uuid')==uuid):
                try:
                    accepted=future.result().status.success
                except Exception:
                    accepted=False
                if accepted:
                    self.expired_route_generation=None
                    expired_generation=None
                    self.log('late_route_response_reconciled',generation=generation,
                             route_uuid=bytes(uuid).hex())
        if (generation != self.goal_generation or generation == expired_generation):
            # Resolve the ownership receipt, but never publish stale success/Drive permission.
            try:
                future.result()
            except Exception as error:
                self.log('stale_route_receipt_unconfirmed',generation=generation,reason=str(error))
            self.log("stale_route_response_ignored", generation=generation,
                     reason=("newer_goal_or_start_selected"
                             if generation != self.goal_generation else "request_timed_out"))
            return
        self.route_transition_inflight = False
        if getattr(self, "pending_goal_generation", None) == generation:
            self.pending_goal_generation = None
        self.pending_goal_since = None
        self.pending_route_phase = None
        try:
            response = future.result()
            status = response.status
            self.route_outcome_unknown = False
            self.pending_goal_since = None
            if getattr(self, "pending_goal_generation", None) == generation:
                self.pending_goal_generation = None
            self.update_same_goal_route_preview(
                "ROUTE_ACCEPTED" if status.success else "ROUTE_REJECTED",
                route_response_code=status.code,
                route_response_message=status.message,
            )
            state = self.iteration_state()
            result = {"success": status.success, "code": status.code, "message": status.message,
                      "iteration": state.get("iteration") if self.args.phase == "persistent" else None,
                      "goal_generation": generation}
            if getattr(self,'initial_route',None) is not None:
                self.log('route_api_response',generation=generation,**result)
                if not status.success:
                    self.finish_initial_route(f'NATIVE_ROUTE_REJECTED: {status.code} {status.message}')
                else:
                    self.initial_route['api_success'] = True
                    self.pending_goal_since = time.monotonic()
                    self.pending_goal_generation = generation
                    self.pending_route_phase = 'dijkstra_verify'
                    self.route_transition_inflight = True
                return
            self.write_json("route-response.json", result)
            self.log("route_api_response", generation=generation, **result)
            if status.success:
                self.update_iteration_state("ROUTE_SET", goal_generation=generation)
            else:
                # A completed API rejection is not an in-flight goal. Leaving
                # GOAL_RECEIVED here prevents the user from selecting a new Start.
                reason = f"route rejected: {status.code} {status.message}"
                self.update_iteration_state("READY_FOR_GOAL", route_error=reason)
                self.write_json("last-selection-error.json", {"type": "goal", "reason": reason})
                self.log("route_request_failed", generation=generation, reason=reason)
        except Exception as error:
            self.pending_goal_since = None
            if getattr(self, "pending_goal_generation", None) == generation:
                self.pending_goal_generation = None
            self.pending_route_phase = None
            self.route_outcome_unknown = True
            self.update_same_goal_route_preview(
                "ROUTE_REJECTED", route_response_message=str(error))
            self.write_json("route-response.json", {
                "success": False, "code": -1, "message": str(error),
                "outcome": "UNKNOWN_EXCEPTION", "phase": "set_route_points",
                "iteration": self.iteration_state().get("iteration")
                    if self.args.phase == "persistent" else None,
                "goal_generation": generation,
            })
            self.update_iteration_state("READY_FOR_GOAL", route_error=str(error))
            self.log("route_request_failed", generation=generation, reason=str(error))

    def on_route_state(self, message):
        if message.state != self.route_state:
            self.route_state = message.state
            self.log("route_state", state=message.state)
            if message.state == RouteState.ARRIVED and self.args.phase == "active":
                self.write_json("arrival.json", {"route_state": "ARRIVED", "state": message.state})
                if self.change_stop.service_is_ready():
                    future = GuardedClient(self.change_stop.client, self.mode_coordinator, 'stop', source='route_arrival').call_async(ChangeOperationMode.Request())
                    future.add_done_callback(self.after_stop)
            elif message.state == RouteState.ARRIVED and self.args.phase == "persistent":
                if self.rain_stage == "parking":
                    self.rain_stage = "done"
                iteration = self.iteration_state().get("iteration")
                generation = self.goal_generation
                self.write_json("arrival.json", {"route_state": "ARRIVED", "state": message.state,
                                                 "iteration": iteration, "goal_generation": generation})
                self.update_iteration_state("ARRIVED_STOP_REQUESTED")
                if self.change_stop.service_is_ready():
                    future = GuardedClient(self.change_stop.client, self.mode_coordinator, 'stop', source='route_arrival').call_async(ChangeOperationMode.Request())
                    future.add_done_callback(
                        lambda done, generation=generation, iteration=iteration:
                        self.after_stop(done, generation=generation, iteration=iteration))

    def after_stop(self, future, generation=None, iteration=None):
        try:
            status = future.result().status
            self.log("arrival_stop_response", success=status.success, code=status.code, message=status.message)
            # A newly selected Goal can already be clearing/setting its Route
            # after fresh physical STOP. An older arrival response must not
            # overwrite that Goal's state or a newly applied Start iteration.
            if generation is not None and (
                    generation != self.goal_generation or
                    iteration != self.iteration_state().get("iteration")):
                self.log("stale_arrival_stop_response_ignored", generation=generation,
                         iteration=iteration, current_generation=self.goal_generation)
                return
            if status.success:
                self.update_iteration_state("STOPPED", stop_service_success=True)
        except Exception as error:
            self.log("arrival_stop_failed", reason=str(error))

    def on_localization(self, message):
        if message.state != self.localization_state:
            self.localization_state = message.state
            self.log("localization_state", state=message.state)

    def on_mode(self, message):
        if getattr(self,'passenger_port',None):self.passenger_inputs.put('mode',message)
        self.operation_mode_received_at = time.monotonic()
        self.operation_mode_in_transition = message.is_in_transition
        value = (message.mode, message.is_autoware_control_enabled, message.is_autonomous_mode_available)
        if value != self.operation_mode:
            self.operation_mode = value
            self.log(
                "operation_mode",
                mode=value[0],
                autoware_control=value[1],
                autonomous_available=value[2],
            )

    def on_trajectory(self, message):
        self.last_trajectory_message = message
        points = len(message.points)
        self.last_trajectory = [(p.pose.position.x, p.pose.position.y) for p in message.points]
        self.last_trajectory_at = time.monotonic()
        if points != self.last_trajectory_points:
            self.last_trajectory_points = points
            self.log("trajectory", points=points)

    def on_odom(self, message):
        if getattr(self,'passenger_port',None):self.passenger_inputs.put('odom',message)
        now = time.monotonic()
        self.last_odom_speed = abs(float(message.twist.twist.linear.x))
        self.last_odom_received_at = now
        self.last_odom_message = message
        if now - self.last_odom_log >= 2.0:
            self.last_odom_log = now
            self.log(
                "ego_odometry",
                x=message.pose.pose.position.x,
                y=message.pose.pose.position.y,
                speed_mps=self.last_odom_speed,
            )

    def _calculate_shoulder_preview(self, pose):
        import yaml
        sys.path.insert(0, "/project/src")
        from pull_over.shoulder_segments import map_inventory
        from pull_over.directional_shoulder_geometry import direction_policy, assess_shoulder_goal
        from pull_over.automatic_selection import polygon_bounds_distance
        config_path = Path("/project/config/pull_over_selection.yaml")
        cfg = yaml.safe_load(config_path.read_text(encoding="utf-8"))
        began = time.perf_counter()
        # This read-only preview never uses historical execution evidence.
        # Load the SAME map/vehicle-keyed geometry cache directly; old-map
        # certification CSVs must neither block preview nor certify this map.
        if self.preview_inventory is None:
            self.preview_inventory = map_inventory(self.args.map_path)
        inventory = self.preview_inventory
        inventory_elapsed = time.perf_counter() - began
        direction = direction_policy({
            "min_forward_m": cfg.get("gui_min_forward_m", 10.0),
            "max_heading_difference_deg": cfg.get("gui_max_heading_difference_deg", 60.0),
            "min_right_lateral_m": cfg.get("gui_min_right_lateral_m", -2.5),
            "max_right_lateral_m": cfg.get("gui_max_right_lateral_m", 12.0),
        })
        x, y = float(pose["position"]["x"]), float(pose["position"]["y"])
        q = pose["orientation"]
        yaw = math.atan2(2.0*(q["w"]*q["z"]+q["x"]*q["y"]),
                         1.0-2.0*(q["y"]**2+q["z"]**2))
        current = (x, y, yaw)
        max_distance = float(cfg.get("gui_max_goal_distance_m", 45.0))
        # Static, already safety-screened shoulder polygons/centrelines come
        # from the versioned geometry cache. This is only a visualization
        # prefilter; Route, planner, scene and Coordinator admission are not run.
        by_segment = {}
        for lanelet_id, row in inventory.rows.items():
            if not row.get("geometry_valid") or not row.get("valid_indices") or not row.get("adjacent_roads"):
                continue
            if polygon_bounds_distance((x, y), row.get("polygon", [])) > max_distance:
                continue
            centre = row["centre"]
            options = []
            for idx in row["valid_indices"]:
                if idx <= 0 or idx >= len(centre)-1: continue
                a, b = centre[idx-1], centre[idx+1]
                goal = (float(centre[idx][0]), float(centre[idx][1]),
                        math.atan2(b[1]-a[1], b[0]-a[0]))
                distance = math.hypot(goal[0]-x, goal[1]-y)
                if distance > max_distance: continue
                evidence = assess_shoulder_goal(current, goal, direction)
                if evidence.get("eligible"): options.append((distance, goal))
            if not options: continue
            distance, goal = min(options, key=lambda item: item[0])
            segment = row.get("segment_id", str(lanelet_id))
            candidate = {"id": row["candidate_id"], "distance_m": round(distance, 2),
                         "goal_xy": [round(goal[0], 3), round(goal[1], 3)],
                         "lanelet_id": int(lanelet_id)}
            if segment not in by_segment or distance < by_segment[segment][0]:
                by_segment[segment] = (distance, candidate)
        candidates = [entry[1] for entry in sorted(by_segment.values(), key=lambda item: item[0])[:12]]
        return {"candidates": candidates, "candidate_count": len(candidates),
                "search_elapsed_s": round(time.perf_counter() - began, 4),
                "selector_timings_s": {"map_inventory_s": round(inventory_elapsed, 6),
                    "preview_pose_filter_s": round(time.perf_counter()-began-inventory_elapsed, 6)},
                "search_completed_at": time.time(), "search_pose": pose,
                "map_sha256": inventory.sha256, "vehicle_sha256": inventory.vehicle_sha256,
                "geometry_only": True}

    def _publish_shoulder_preview_markers(self, candidates):
        from geometry_msgs.msg import Point
        now = self.get_clock().now().to_msg()
        array = MarkerArray()
        clear = Marker(); clear.action = Marker.DELETEALL; array.markers.append(clear)
        if self.preview_inventory is not None:
            for item in candidates[:3]:
                row = self.preview_inventory.rows.get(item["id"].removeprefix("SH-"))
                if not row: continue
                polygon = row.get("polygon", [])
                if len(polygon) < 3: continue
                line = Marker(); line.header.frame_id = "map"; line.header.stamp = now
                line.ns = "shoulder_preview_candidates"; line.id = int(row["lanelet_id"])
                line.type = Marker.LINE_STRIP; line.action = Marker.ADD
                line.scale.x = 0.24; line.color.r = 1.0; line.color.g = 0.78
                line.color.b = 0.05; line.color.a = 0.95
                for x, y in [*polygon, polygon[0]]:
                    point = Point(); point.x = float(x); point.y = float(y); point.z = 0.25
                    line.points.append(point)
                line.lifetime.sec = 2
                array.markers.append(line)
        self.preview_markers.publish(array)

    def refresh_shoulder_preview(self):
        if self.preview_executor is None: return
        now = time.monotonic()
        pose_msg = self.last_odom_message
        odom_fresh = pose_msg is not None and self.last_odom_received_at is not None and now - self.last_odom_received_at <= 1.5
        if self.preview_future is not None and self.preview_future.done():
            try:
                self.preview_last_result = self.preview_future.result()
                self.log("shoulder_preview_completed", candidate_count=self.preview_last_result["candidate_count"],
                         elapsed_s=self.preview_last_result["search_elapsed_s"],
                         selector_timings_s=self.preview_last_result["selector_timings_s"])
            except Exception as error:
                self.preview_last_result = {"error": str(error), "candidate_count": 0,
                                            "candidates": [], "search_elapsed_s": None,
                                            "search_completed_at": time.time()}
                self.log("shoulder_preview_failed", reason=str(error))
            self.preview_future = None
        try:
            weather = self.world.get_weather()
            weather_state = "RAIN" if weather.precipitation >= self.args.rain_threshold else "NORMAL"
        except Exception:
            weather_state = "UNKNOWN"
        coordinator = self.mode_coordinator.snapshot()
        mode_auto = (self.operation_mode is not None and
                     self.operation_mode[0] == OperationModeState.AUTONOMOUS and
                     not self.operation_mode_in_transition and
                     # ADAPI mode is latched/change-driven, not a heartbeat.
                     # Use the existing periodic native debug input instead.
                     self.mode_debug is not None and not self.mode_debug.in_transition and
                     self.mode_debug_received_at is not None and now - self.mode_debug_received_at <= 1.5)
        driving = (odom_fresh and self.route_state == RouteState.SET and mode_auto and
                   coordinator.get("state") == "DRIVING")
        if driving and self.preview_future is None:
            p = pose_msg.pose.pose; x = float(p.position.x); y = float(p.position.y)
            q = p.orientation
            yaw = math.atan2(2.0 * (q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))
            moved = (self.preview_last_pose is None or math.hypot(x-self.preview_last_pose[0], y-self.preview_last_pose[1]) >= 0.75 or
                     abs((yaw-self.preview_last_pose[2]+math.pi)%(2*math.pi)-math.pi) >= math.radians(10))
            if moved or now - self.preview_last_started >= 3.0:
                pose = {"position": {"x": x, "y": y},
                        "orientation": {"x": q.x, "y": q.y, "z": q.z, "w": q.w}}
                self.preview_last_pose = (x, y, yaw); self.preview_last_started = now
                self.preview_future = self.preview_executor.submit(self._calculate_shoulder_preview, pose)
        result = self.preview_last_result or {}
        search_status = ('INPUT_UNAVAILABLE' if not odom_fresh else
            'RUNNING' if self.preview_future is not None else
            'WAITING_FOR_DRIVING' if not driving else
            'ERROR' if result.get('error') else
            ('COMPLETE_WITH_CANDIDATES' if result.get('candidate_count') else 'COMPLETE_NO_CANDIDATES')
            if result else 'WAITING_FOR_DRIVING')
        state = "NORMAL_DRIVING" if driving else ("IDLE" if odom_fresh else "STATUS_STALE")
        selected = result.get("candidates", [{}])[0].get("id", "") if result.get("candidates") else ""
        status = {"scope": "NORMAL_MONITOR", "mission_id": "NORMAL_MONITOR",
                  "epoch": int(coordinator.get("epoch", -1)),
                  "coordinator_epoch": int(coordinator.get("epoch", -1)),
                  "wall": time.time(), "current_state": state,
                  "weather": weather_state, "selected_shoulder": selected,
                  "candidate_count": result.get("candidate_count", 0),
                  "search_elapsed_s": result.get("search_elapsed_s"),
                  "parking_status": "N/A", "recovery_status": "N/A",
                  "route_status": "N/A", "path_status": "N/A",
                  "drive_status": "N/A", "coordinator_state": coordinator.get("state", "UNKNOWN"),
                  "failure_reason": result.get("error", ""),
                  "candidate_geometry_only": True,
                  "candidate_computation_complete": self.preview_last_result is not None,
                  "search_status": search_status,
                  "search_completed_at": result.get("search_completed_at"),
                  "search_pose": result.get("search_pose"),
                  "map_sha256": result.get("map_sha256"),
                  "preview_running": self.preview_future is not None}
        self.write_json("pull-over-monitor-status.json", status)
        self._publish_shoulder_preview_markers(result.get("candidates", []) if driving else [])

    def destroy_node(self):
        front = getattr(self, 'front_vehicle_adapter', None)
        if front is not None:
            front.close()
        if self.preview_executor is not None:
            self.preview_executor.shutdown(wait=False, cancel_futures=True)
        return super().destroy_node()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--passenger-simple",action="store_true",help="Reuse normal Goal and GUI Drive for Passenger Call")
    parser.add_argument("--phase", required=True, choices=("select-start", "active", "persistent"))
    parser.add_argument("--log-dir", required=True)
    parser.add_argument("--map-path", default="/home/aw/autoware_map/Town01/lanelet2_map.osm")
    parser.add_argument("--carla-map-suffix", default="/Town01")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--max-lane-distance", type=float, default=2.0)
    parser.add_argument("--max-lanelet-distance", type=float, default=1.0)
    parser.add_argument("--max-heading-error", type=float, default=60.0)
    parser.add_argument("--rain-parking-geometry")
    parser.add_argument("--rain-threshold", type=float, default=10.0)
    parser.add_argument('--front-vehicle-response-config',
                        help='optional policy YAML; enabled:false leaves normal execution unchanged')
    parser.add_argument("--rain-parking-max-distance", type=float, default=30.0)
    parser.add_argument("--rain-parking-max-heading-error", type=float, default=10.0)
    parser.add_argument(
        "--disable-same-goal-lane-change-fallback", action="store_false",
        dest="enable_same_goal_lane_change_fallback", default=True,
        help=("disable the fail-closed Native Lanelet2 alternate-route "
              "waypoint used only when the selected route has a terminal "
              "lane change and no earlier legal transition"),
    )
    args = parser.parse_args()
    rclpy.init()
    node = InteractivePoseManager(args)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
