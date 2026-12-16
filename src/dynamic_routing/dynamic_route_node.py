#!/usr/bin/env python3
"""INPUT -> Graph -> Costs -> Dijkstra -> RViz -> optional validated reroute."""

from __future__ import annotations

import argparse
import copy
import json
import math
import os
from pathlib import Path
import signal
from uuid import uuid4
from time import perf_counter, time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray
from autoware_planning_msgs.msg import LaneletRoute
import yaml

from dynamic_routing.cost_model import CostModel
from dynamic_routing.route_geometry import length as geometry_length
from dynamic_routing.route_query import RouteQuery
from dynamic_routing.route_geometry import route_lines
from rcl_interfaces.srv import GetParameters
from dynamic_routing.map_repairs import prepare_town03_map, validate_repaired_graph
from dynamic_routing.lanelet_graph import (
    LaneletGraph, dijkstra, route_cost,
)
from dynamic_routing.visualization import (
    alternative_markers, clear, cost_label_markers, graph_markers, road_cost_markers,
    route_markers, road_hover_info,
)

from dynamic_routing.road_network import (
    load_road_metadata, build_road_network, public_network, road_edge_costs,
    route_contributions, road_sequence, second_road_path, road_path_signature,
    simplify_display, display_route_sections, audit_connectivity,
)


def read_json(path: Path, default):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (FileNotFoundError, json.JSONDecodeError):
        return default


def write_json_atomic(path: Path, value, *, sort_keys=False):
    """Publish panel input files atomically so readers never cache partial JSON."""
    temporary = path.with_name(f"{path.name}.tmp.{os.getpid()}")
    temporary.write_text(json.dumps(value, sort_keys=sort_keys) + "\n", encoding="utf-8")
    temporary.replace(path)


def initial_native_preferred_path(witness, segments):
    """Native may fold a legal lateral pair into one corridor segment.

    Require the original, already Native-validated witness to cover EVERY
    segment in order. Never accept a missing lane, reordered road, extra
    segment, changed terminal lane, or a preferred lane outside its corridor.
    """
    if not witness or not segments:
        raise ValueError('INITIAL_NATIVE_EMPTY_PATH')
    preferred = [int(s['preferred']) for s in segments]
    members = [set(map(int,s['primitives'])) for s in segments]
    if (any(p not in group for p,group in zip(preferred,members)) or
            witness[0] not in members[0] or witness[-1] != preferred[-1]):
        raise ValueError('INITIAL_NATIVE_ENDPOINT_OR_PREFERRED_DIFFERS')

    # Each lane in the Native-validated path must map to exactly one corridor
    # section. Choose the lane the witness exits that section on, so a legal
    # lateral pair is represented by its destination lane in the same section.
    section_by_lane = {}
    for index, group in enumerate(members):
        for lane in group:
            section_by_lane.setdefault(lane, []).append(index)
    aligned = []
    previous = -1
    for lane in witness:
        sections = section_by_lane.get(lane, [])
        if len(sections) != 1 or sections[0] not in (previous, previous+1):
            raise ValueError('INITIAL_NATIVE_WITNESS_ORDER_DIFFERS')
        index = sections[0]
        if index == previous:
            aligned[-1] = lane
        else:
            aligned.append(lane)
        previous = index
    if len(aligned) != len(segments):
        raise ValueError('INITIAL_NATIVE_EXTRA_OR_MISSING_SEGMENT')
    return aligned


from dynamic_routing.road_network import directed_road_signature, active_route_witness


def correlated_mission_state(iteration, selection, response):
    """HOLD shell state may omit generation; require BOTH accepted Goal records.

    Never rewrite session files or borrow a generation from a different Start,
    a pending/rejected request, or an explicitly different current generation.
    """
    current = dict(iteration)
    generation = selection.get('goal_generation')
    if (current.get('goal_generation') is None and
            current.get('iteration') is not None and selection.get('valid') and
            response.get('success') and isinstance(generation, int) and generation > 0 and
            selection.get('iteration') == current['iteration'] == response.get('iteration') and
            generation == response.get('goal_generation')):
        current['goal_generation'] = generation
    return current


class DynamicRouteNode(Node):
    def __init__(self, args):
        super().__init__("experimental_dynamic_route",
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.log_dir = Path(args.log_dir)
        self.source_map_path = args.map_path
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.config = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))["dynamic_routing"]
        original_graph = LaneletGraph(args.map_path)
        map_path = args.map_path
        self.map_repairs = {'applied': False}
        if self.config.get('repair_verified_town03_gaps', False):
            map_path, self.map_repairs = prepare_town03_map(args.map_path, self.log_dir, original_graph)
        self.graph = LaneletGraph(map_path) if map_path != args.map_path else original_graph
        # The repaired graph supplies the existing road diagram, but route
        # searches must use the active Autoware map, not experimental edges.
        # Otherwise the displayed optimum can be impossible to apply.
        self.excluded_transitions = {tuple(pair) for pair in self.config.get('excluded_transitions', [])}
        self.search_graph = copy.copy(original_graph)
        self.search_graph.edges = {a:[b for b in targets if (a,b) not in self.excluded_transitions]
                                   for a,targets in original_graph.edges.items()}
        original_network = None
        if map_path != args.map_path:
            self.map_repairs['added_connections'] = validate_repaired_graph(
                original_graph, self.graph, self.map_repairs)
        started = perf_counter()
        metadata = load_road_metadata(self.graph, map_path, self.log_dir / "road-metadata.json")
        if map_path != args.map_path:
            original_network = build_road_network(original_graph,
                {lane: info for lane, info in metadata.items() if lane in original_graph.lanelets})
        self.road_view = build_road_network(self.graph, metadata, original_network)
        self.display_view = simplify_display(self.graph, self.road_view, metadata)
        self.graph_audit = audit_connectivity(self.graph, self.road_view, self.display_view)
        (self.log_dir / "graph_audit.json").write_text(json.dumps(self.graph_audit, indent=2))
        write_json_atomic(self.log_dir / "display_network.json", {
            key: self.display_view[key] for key in ("nodes", "edges", "region_lanes", "sectors", "ports", "center", "junctions")
        }, sort_keys=True)
        self.road_generation_ms = (perf_counter() - started) * 1000
        (self.log_dir / "road_network.json").write_text(
            json.dumps(public_network(self.road_view), sort_keys=True) + "\n")
        self.overrides = {}
        self.costs = CostModel(self.config, {
            lane: geometry_length(self.road_view['edges'][edge]['line'])
            for lane, edge in self.road_view['lane_to_edge'].items() if edge is not None})
        self.ego_xy = None
        self.ego_yaw = None
        self.ego_z = None
        self.goal_yaw = None
        self.goal_z = None
        self.ego_at = 0.0
        self.home_xy = None
        self.autoware_route_uuid = ''
        self.bpp_profile = None
        self.bpp_profile_at = 0.0
        self.profile_future = None
        self.last_profile_query = 0.0
        self.profile_client = self.create_client(GetParameters,
            '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/get_parameters')
        self.alternative_route = []
        self.route_query = None
        self.active_query_cache = None
        self.route = []
        self.reference_route = []
        self.autoware_route = []
        self.route_start_goal = None
        self.fingerprint = None
        self.last_total_cost = None
        self.latest_status = None
        self.last_status_heartbeat = 0.0
        self.previous_edge_costs = {}
        self.previous_road_costs = {}
        self.last_ground_truth_time = 0.0
        self.ground_truth_counts = None
        self.ground_truth_sample_at = None
        self.ground_truth = None
        use_ground_truth = (args.ground_truth if args.ground_truth is not None
                            else self.config.get('traffic_source','manual') == 'carla')
        if use_ground_truth:
            from dynamic_routing.ground_truth import CarlaVehicleCounts
            self.ground_truth = CarlaVehicleCounts(self.search_graph)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.graph_pub = self.create_publisher(
            MarkerArray, "/experimental/dynamic_routing/graph", latched)
        self.lane_graph_pub = self.create_publisher(
            MarkerArray, "/experimental/dynamic_routing/lanelet_graph", latched)
        self.route_pub = self.create_publisher(
            MarkerArray, "/experimental/dynamic_routing/optimal_route", latched)
        self.alternative_pub = self.create_publisher(
            MarkerArray, "/experimental/dynamic_routing/alternative_route", latched)
        self.lane_route_pub = self.create_publisher(
            MarkerArray, "/experimental/dynamic_routing/lanelet_route", latched)
        self.cost_pub = self.create_publisher(
            MarkerArray, "/experimental/dynamic_routing/cost_labels", latched)
        self.all_cost_pub = self.create_publisher(
            MarkerArray, "/experimental/dynamic_routing/edge_cost_labels", latched)
        self.status_pub = self.create_publisher(
            String, "/experimental/dynamic_routing/status", latched)
        self.hover_pub = self.create_publisher(
            String, "/experimental/dynamic_routing/road_info", latched)
        from dynamic_routing.autoware_reroute import AutowareReroute
        # Installed RouteHandler checks the live map before every API request.
        # A corrected disk map is a candidate source, not proof of planner readiness.
        self.reroute = AutowareReroute(self, original_graph, self.config['reroute'], self.log_dir)
        self.initial_context = None
        self.create_subscription(String, '/experimental/dynamic_routing/segment_response',
                                 self.on_initial_segments, latched)
        self.reroute.road_signature = lambda lanes: road_path_signature(lanes,self.road_view,self.display_view)
        self.create_subscription(Odometry, "/localization/kinematic_state", self.on_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(LaneletRoute, "/planning/mission_planning/route",
                                 self.on_autoware_route, latched)
        self.create_timer(self.config["update_period_s"], self.refresh)
        self.log_event("graph_generated", lanelets=len(self.graph.lanelets),
                       edges=sum(map(len, self.graph.edges.values())),
                       graph_generation_ms=round(self.graph.generation_ms, 3),
                       road_nodes=len(self.display_view["nodes"]),
                       road_edges=len(self.display_view["edges"]),
                       source_road_nodes=len(self.road_view["nodes"]),
                       source_road_edges=len(self.road_view["edges"]),
                       uncertain_lanelets=self.road_view["uncertain_lanelets"],
                       source="EXPERIMENTAL GROUND-TRUTH MODE" if use_ground_truth else "manual")
        self.graph_pub.publish(graph_markers(
            self.graph, self.costs, self.get_clock().now().to_msg(), self.display_view))
        from dynamic_routing.map_repairs import sha256
        (self.log_dir / "ready.json").write_text(json.dumps({
            "pid": os.getpid(), "search_map_path": args.map_path,
            "search_map_sha256": sha256(args.map_path),
        }))

    def on_odom(self, message):
        position = message.pose.pose.position
        self.ego_xy = (position.x, position.y)
        q = message.pose.pose.orientation
        self.ego_yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.ego_z = position.z
        self.ego_at = time()

    def on_autoware_route(self, message):
        route_uuid = bytes(message.uuid.uuid).hex()
        if route_uuid != self.autoware_route_uuid:
            # Drop latched geometry immediately, before the next search/JSON
            # heartbeat. A new Native route must not inherit the old drawing.
            empty = MarkerArray(markers=[clear('map', self.get_clock().now().to_msg())])
            self.alternative_pub.publish(empty)
        self.autoware_route_uuid = route_uuid
        self.autoware_route = [int(segment.preferred_primitive.id)
                               for segment in message.segments]

    def log_event(self, event, **fields):
        record = {"time": time(), "event": event, **fields}
        with (self.log_dir / "events.jsonl").open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(record, sort_keys=True) + "\n")
        self.get_logger().info(json.dumps(record, sort_keys=True))

    def on_initial_segments(self, message):
        result = json.loads(message.data)
        if self.initial_context and result.get('token') == self.initial_context['native_token']:
            self.initial_context['native'] = result

    def search_initial_route(self, start_xy, goal_xy, start_id, goal_id):
        query = RouteQuery(self.search_graph,self.road_view,self.costs,start_id,goal_id,
            start_xy,goal_xy,self.bpp_profile,
            **{k:v for k,v in self.config.get('spatial_search',{}).items()
               if k in ('max_states','max_seconds')})
        path,cost,elapsed = query.search(self.search_graph,start_id,goal_id,goal_directed=True)
        if not path:
            raise ValueError('INITIAL_DIJKSTRA_'+query.diagnostics.get('reason','NO_ROUTE'))
        if any((a,b) not in self.reroute.live_edges for a,b in zip(path,path[1:])):
            raise ValueError('INITIAL_CONNECTION_ABSENT_FROM_LIVE_NATIVE_GRAPH')
        return path,cost,elapsed

    def request_initial_native(self, context):
        """Each path gets its own token, so a late answer cannot approve another path."""
        context.pop('native',None)
        context['native_token'] = str(uuid4())
        self.reroute.pub.publish(String(data=json.dumps(dict(token=context['native_token'],
            lanelets=context['path'],blocked=sorted(self.costs.blocked)))))

    def prepare_initial_route(self):
        """Read-only first-Goal preparation; never calls a Route/Drive service."""
        if not self.config.get('initial_goal_dijkstra', False):
            return False
        # Build while the simulator/Autoware are starting, rather than after Goal.
        if not self.reroute.helper_map_ready:
            self.reroute.ensure_helper()
        request = read_json(self.log_dir.parent/'dijkstra-initial-request.json', {})
        if request.get('state') != 'PREPARING':
            return False
        selected = read_json(self.log_dir.parent/'selected-goal-pose.json', {})
        if any(request.get(k) != selected.get(k) for k in ('iteration','goal_generation')):
            return True
        token = request['token']
        try:
            if time() > request['deadline']:
                raise ValueError('INITIAL_DIJKSTRA_PREPARATION_TIMEOUT')
            if self.initial_context and self.initial_context['token'] == token:
                context = self.initial_context
            else:
                if (self.ego_xy is None or time()-self.ego_at > self.config['reroute']['localization_timeout_s']
                        or self.bpp_profile is None or not self.reroute.helper_map_ready):
                    return True
                if self.ground_truth and (self.ground_truth_sample_at is None or
                        time()-self.ground_truth_sample_at > self.config.get('ground_truth_timeout_s',6.)):
                    return True
                from dynamic_routing.map_repairs import sha256
                if sha256(self.source_map_path) != request['map_sha256']:
                    raise ValueError('INITIAL_ROUTE_MAP_CHANGED')
                goal = request['goal']; goal_xy = (goal['x'],goal['y'])
                maximum = self.config['nearest_lane_max_distance_m']
                start_id = self.search_graph.nearest(*self.ego_xy,maximum,yaw=self.ego_yaw,z=self.ego_z)
                goal_id = self.search_graph.nearest(*goal_xy,maximum,yaw=goal['yaw_rad'],z=goal['z'])
                if start_id is None or goal_id is None:
                    raise ValueError('INITIAL_ROUTE_ENDPOINT_NOT_ON_NATIVE_ROAD')
                path,cost,elapsed = self.search_initial_route(self.ego_xy,goal_xy,start_id,goal_id)
                context = dict(token=token,path=path,goal_xy=goal_xy,cost=cost,
                    start_xy=self.ego_xy,cost_fingerprint=self.costs.fingerprint())
                self.initial_context = context
                self.log_event('initial_dijkstra_calculated',goal_generation=request['goal_generation'],
                    token=token,lanelets=path,cost=cost,ms=elapsed)
                self.request_initial_native(context)
            status = dict(self.latest_status or {})
            status.update(goal_generation=request['goal_generation'],mission_iteration=request['iteration'],
                route_lanelets=context['path'],route_status='AVAILABLE',candidate_state='CALCULATED',
                display_goal_xy=list(context['goal_xy']),remaining_start_xy=list(context['start_xy']),
                display_route_polylines=route_lines(self.graph,self.display_view,context['path'],
                    self.costs,context['start_xy'],context['goal_xy']),display_alternative_polylines=[],
                application_state={'state':'INITIAL NATIVE VALIDATION; NOT APPLIED'},
                mission_route_confirmed=False,autoware_route_uuid=self.autoware_route_uuid)
            self.write_status(status)
            native = context.get('native')
            if native is None:
                return True
            if 'error' in native:
                raise ValueError('INITIAL_NATIVE_REJECTED: '+native['error'])
            if self.costs.fingerprint() != context['cost_fingerprint']:
                # Cars moving anywhere on the map change the costs. Search again; only
                # another path, or another set of closed roads, needs a new validation.
                # The request deadline bounds the repetition.
                path,cost,_ = self.search_initial_route(context['start_xy'],context['goal_xy'],
                    context['path'][0],context['path'][-1])
                fingerprint = self.costs.fingerprint()
                same = path == context['path'] and fingerprint[0] == context['cost_fingerprint'][0]
                context.update(path=path,cost=cost,cost_fingerprint=fingerprint)
                self.log_event('initial_dijkstra_costs_changed',token=token,
                    same_route=same,lanelets=path,cost=cost)
                if not same:
                    self.request_initial_native(context)
                    return True
            segments = native.get('segments',[])
            preferred = initial_native_preferred_path(context['path'],segments)
            segments = [dict(segment, preferred=lane) for segment, lane in zip(segments, preferred)]
            response = dict(token=token,state='READY',goal_generation=request['goal_generation'],
                iteration=request['iteration'],map_sha256=request['map_sha256'],
                segments=segments,lanelets=preferred,witness_lanelets=context['path'],cost=context['cost'])
            write_json_atomic(self.log_dir.parent/'dijkstra-initial-response.json',response)
        except Exception as error:
            write_json_atomic(self.log_dir.parent/'dijkstra-initial-response.json',
                dict(token=token,state='FAILED',reason=str(error)))
            status = dict(self.latest_status or {})
            status.update(candidate_state='UNAVAILABLE',route_status='NO ROUTE',
                display_route_polylines=[],display_alternative_polylines=[],
                application_state={'state':'INITIAL ROUTE FAILED','reason':str(error)})
            self.write_status(status)
            self.log_event('initial_dijkstra_failed',token=token,reason=str(error))
        return True

    def write_status(self, value):
        snapshot = dict(value)
        snapshot['updated_at'] = time()
        self.latest_status = snapshot
        self.last_status_heartbeat = time()
        message = json.dumps(snapshot, sort_keys=True)
        self.status_pub.publish(String(data=message))
        target = self.log_dir / "status.json"
        temporary = target.with_name(f"status.json.tmp.{os.getpid()}")
        temporary.write_text(message + "\n", encoding="utf-8")
        temporary.replace(target)

    def read_positions(self):
        start = self.ego_xy
        selected_start = read_json(self.log_dir.parent / "selected-start-pose.json", {})
        if start is None and selected_start.get("valid"):
            pose = selected_start["selected_start"]
            start = (pose["x"], pose["y"])
        selected_goal = read_json(self.log_dir.parent / "selected-goal-pose.json", {})
        current_iteration = read_json(self.log_dir.parent / "iteration-state.json", {})
        goal = None
        if (selected_goal.get("valid") and selected_goal.get("iteration") ==
                current_iteration.get("iteration")):
            pose = selected_goal["selected_goal"]
            goal = (pose["x"], pose["y"])
            self.goal_yaw = pose.get('yaw_rad')
            self.goal_z = pose.get('z')
        return start, goal

    def read_route_waypoints(self, start_id):
        """Reuse accepted Interactive Driving waypoints without writing its route."""
        parent = self.log_dir.parent
        request = read_json(parent / "route-request.json", {})
        response = read_json(parent / "route-response.json", {})
        iteration = read_json(parent / "iteration-state.json", {})
        if (not response.get("success") or
                request.get("iteration") != iteration.get("iteration") or
                response.get("goal_generation") != request.get("goal_generation")):
            return []
        maximum = self.config["nearest_lane_max_distance_m"]
        waypoints = []
        for pose in request.get("waypoints", []):
            lane_id = self.search_graph.nearest(pose["x"], pose["y"], maximum)
            if lane_id is None:
                self.log_event("waypoint_unmatched", x=pose["x"], y=pose["y"])
                return []
            if (start_id in self.autoware_route and lane_id in self.autoware_route and
                    self.autoware_route.index(start_id) >= self.autoware_route.index(lane_id)):
                continue
            if not waypoints or waypoints[-1] != lane_id:
                waypoints.append(lane_id)
        return waypoints

    def update_bpp_profile(self):
        if self.bpp_profile_at and time()-self.bpp_profile_at > 60:
            self.bpp_profile = None
        names = {
            'min_velocity_mps': 'lane_change.trajectory.min_lane_changing_velocity',
            'max_lateral_accel_mps2': 'lane_change.lateral_acceleration.max_values',
            'max_lateral_jerk_mps3': 'lane_change.trajectory.lateral_jerk',
            'finish_buffer_m': 'lane_change.lane_change_finish_judge_buffer',
            'min_prepare_duration_s': 'lane_change.trajectory.min_prepare_duration',
        }
        if self.profile_future is not None and self.profile_future.done():
            try:
                values = self.profile_future.result().values
                profile = {key: (max(value.double_array_value) if value.double_array_value
                                  else value.double_value) for key,value in zip(names, values)}
                if len(profile) != len(names) or any(not math.isfinite(v) or v < 0 for v in profile.values()):
                    raise ValueError('Incomplete/nonfinite BPP profile')
                self.bpp_profile = profile
                self.bpp_profile_at = time()
                write_json_atomic(self.log_dir/'bpp_route_feasibility_profile.json', profile)
            except Exception as error:
                self.bpp_profile = None
                self.log_event('bpp_profile_unavailable', reason=str(error))
            self.profile_future = None
        if self.profile_future is None and time()-self.last_profile_query > 30 and self.profile_client.service_is_ready():
            request = GetParameters.Request(); request.names = list(names.values())
            self.profile_future = self.profile_client.call_async(request)
            self.last_profile_query = time()

    def update_costs(self):
        if self.ground_truth and time() - self.last_ground_truth_time >= self.config["ground_truth_period_s"]:
            try:
                self.ground_truth_counts = self.ground_truth.read()
                self.ground_truth_sample_at = time()
                write_json_atomic(self.log_dir/'traffic-observation.json', self.ground_truth.last_observation)
            except Exception as error:
                self.log_event("ground_truth_error", reason=str(error))
            self.last_ground_truth_time = time()
        overrides = read_json(self.log_dir / "overrides.json", {})
        self.overrides = overrides
        # Road controls affect every member lanelet, while the actual graph stays intact.
        expanded = dict(overrides)
        expanded["blocked_lanelets"] = list(overrides.get("blocked_lanelets", []))
        expanded["traffic_counts"] = dict(overrides.get("traffic_counts", {}))
        def members(edge_id):
            edge = self.display_view["edges"].get(int(edge_id), self.road_view["edges"].get(int(edge_id), {}))
            return edge.get("state_lanelets", edge.get("lanelets", []))
        for edge_id in overrides.get("blocked_roads", []):
            expanded["blocked_lanelets"].extend(members(edge_id))
        for edge_id, count in overrides.get("road_traffic_counts", {}).items():
            for lane in members(edge_id):
                expanded["traffic_counts"][str(lane)] = count
        if self.ground_truth_sample_at is not None and time()-self.ground_truth_sample_at > self.config.get('ground_truth_timeout_s',6.):
            self.ground_truth_counts = None
        if 'cost_weights' in self.config:
            expanded['road_traffic_overrides'] = {str(lane):count
                for edge_id,count in overrides.get('road_traffic_counts',{}).items()
                for lane in members(edge_id)}
            # Do not charge one explicit road total repeatedly for every lane.
            expanded['traffic_counts'] = dict(overrides.get('traffic_counts',{}))
        self.costs.update(expanded, self.ground_truth_counts)

    def refresh(self):
        began = perf_counter()
        self.update_costs()
        self.update_bpp_profile()
        if self.prepare_initial_route():
            return
        start_xy, goal_xy = self.read_positions()
        maximum = self.config["nearest_lane_max_distance_m"]
        start_id = self.search_graph.nearest(*start_xy, maximum, yaw=self.ego_yaw, z=self.ego_z) if start_xy else None
        goal_id = self.search_graph.nearest(*goal_xy, maximum, yaw=self.goal_yaw, z=self.goal_z) if goal_xy else None
        waypoint_ids = (self.read_route_waypoints(start_id)
                        if goal_id is not None and self.config.get('respect_interactive_waypoints',False) else [])
        preview = self.overrides.get("preview")
        reroute_enabled = bool(self.overrides.get(
            'enable_dynamic_reroute', self.config.get('enable_dynamic_reroute_by_default', False)))
        if preview:
            start_id, goal_id = preview["start"], preview["goal"]
            start_xy = self.graph.lines[start_id][0][:2]
            goal_xy = self.graph.lines[goal_id][-1][:2]
            waypoint_ids = preview.get("waypoints", [])
        selected_start = read_json(self.log_dir.parent/'selected-start-pose.json', {})
        home = selected_start.get('selected_start', {}) if selected_start.get('valid') else {}
        self.home_xy = (home['x'],home['y']) if 'x' in home and 'y' in home else start_xy
        traffic_fresh = self.ground_truth is None or (self.ground_truth_sample_at is not None and
            time()-self.ground_truth_sample_at <= self.config.get('ground_truth_timeout_s',6.))
        spatial = self.config.get('spatial_search', {})
        step = max(.1,float(spatial.get('reevaluate_distance_m',2.)))
        position_key = tuple(round(v/step) for v in start_xy) if start_xy else None
        mission = correlated_mission_state(
            read_json(self.log_dir.parent/'iteration-state.json', {}),
            read_json(self.log_dir.parent/'selected-goal-pose.json', {}),
            read_json(self.log_dir.parent/'route-response.json', {}))
        mission_key = (mission.get('iteration'),mission.get('goal_generation'))
        pose_fresh = bool(self.ego_at and time()-self.ego_at < 2.)
        signature = (pose_fresh,mission_key,self.autoware_route_uuid,position_key, tuple(sorted((self.bpp_profile or {}).items())), traffic_fresh,
                     start_id, goal_id, tuple(waypoint_ids), self.costs.fingerprint(),
                     tuple(self.autoware_route), reroute_enabled,
                     tuple(self.overrides.get('blocked_roads',[])),
                     tuple(sorted(self.overrides.get('road_traffic_counts',{}).items())))
        stamp = self.get_clock().now().to_msg()
        recalculated = signature != self.fingerprint
        if recalculated:
            calculation_started_at = time()
            self.log_event('route_calculation_started', mission=list(mission_key),
                           route_uuid=self.autoware_route_uuid, start_lanelet=start_id,
                           goal_lanelet=goal_id)
            empty = MarkerArray(markers=[clear('map', stamp)])
            self.alternative_pub.publish(empty)
            previous_route = self.route[:]
            previous_cost = route_cost(self.graph, previous_route, self.costs)
            query = (RouteQuery(self.search_graph,self.road_view,self.costs,start_id,goal_id,
                     start_xy,goal_xy,self.bpp_profile,
                     max_states=spatial.get('max_states',30000),
                     max_seconds=spatial.get('max_seconds',.35))
                     if start_id is not None and goal_id is not None else None)
            self.route_query = query
            search_costs = query if query is not None else self.costs
            candidate, candidate_cost, dijkstra_ms = (
                query.search(self.search_graph, start_id, goal_id, waypoint_ids, goal_directed=True)
                if query is not None else ([], math.inf, 0.0)
            )
            primary_diagnostics = dict(query.diagnostics) if query else {}
            base_costs = CostModel(self.config)
            self.reference_route = (
                dijkstra(self.search_graph, start_id, goal_id, base_costs)[0]
                if start_id is not None and goal_id is not None else []
            )
            # Always show the current minimum; reroute safety is handled separately.
            self.route, total_cost = candidate, candidate_cost
            self.route_start_goal = (start_id, goal_id, tuple(waypoint_ids))
            self.fingerprint = signature
            edge_costs = self.costs.edge_costs(self.graph)
            changed_entry_costs = {
                lane_id: {"before": self.previous_edge_costs[lane_id],
                          "after": cost}
                for lane_id, cost in edge_costs.items()
                if lane_id in self.previous_edge_costs and
                cost != self.previous_edge_costs[lane_id]
            }
            self.graph_pub.publish(graph_markers(self.graph, self.costs, stamp, self.display_view))
            self.lane_graph_pub.publish(graph_markers(self.graph, self.costs, stamp))
            road_costs = road_edge_costs(self.graph, self.road_view, self.costs)
            contributions = route_contributions(self.graph, self.road_view, self.route, self.costs)
            if query: query.annotate(contributions,self.route)
            (self.log_dir / "road_costs.json").write_text(json.dumps(road_costs, sort_keys=True) + "\n")
            (self.log_dir / "edge_costs.json").write_text(
                json.dumps(edge_costs, sort_keys=True) + "\n", encoding="utf-8")
            # Rank DISTINCT road sequences under the same Lanelet2 restrictions.
            # Lane variations are one route; outside-road return trips are omitted.
            alternative_diagnostics = {}
            alternative, alternative_cost = second_road_path(
                self.search_graph, self.road_view, self.route, search_costs, via=waypoint_ids,
                display_view=self.display_view, diagnostics=alternative_diagnostics,
                max_candidates=self.config.get('alternative_max_candidates', 256),
                quality_policy=self.config.get('alternative_quality_filter'),
                max_seconds=self.config.get('display_alternative_max_seconds'))
            if (alternative and
                    (any(lane_id in self.costs.blocked for lane_id in alternative) or
                     any(target not in self.graph.edges[source]
                         for source, target in zip(alternative, alternative[1:])))):
                alternative, alternative_cost = [], math.inf
            alternative_contributions = route_contributions(
                self.graph, self.road_view, alternative, self.costs)
            display_contributions = display_route_sections(self.graph, self.display_view, self.route, self.costs)
            display_alternative_contributions = display_route_sections(self.graph, self.display_view, alternative, self.costs)
            self.alternative_route = alternative
            if query:
                query.annotate(alternative_contributions,alternative)
                query.annotate(display_contributions,self.route)
                query.annotate(display_alternative_contributions,alternative)
            metrics = query.summary(self.route) if query else {}
            display_costs = road_edge_costs(self.graph, self.display_view, self.costs)
            write_json_atomic(self.log_dir / "display_costs.json", display_costs, sort_keys=True)
            self.hover_pub.publish(String(data=json.dumps(road_hover_info(
                self.display_view, display_costs, display_contributions))))
            self.all_cost_pub.publish(road_cost_markers(
                self.display_view, display_costs, stamp, display_contributions,
                self.config.get("visualization", {}), display_alternative_contributions, (start_xy, goal_xy)))
            alternative_unverified = any(a == 2346 and b == 11640
                                         for a, b in zip(alternative, alternative[1:]))
            blocked_edges = [[source, target] for source, targets in self.graph.edges.items()
                             for target in targets if target in self.costs.blocked]
            congested = self.costs.congested()
            congested_edges = [[source, target] for source, targets in self.graph.edges.items()
                               for target in targets if target in congested]
            distance_cost = metrics.get('distance_m') or 0.
            dynamic_penalty = (metrics.get('traffic_cost') or 0.)+(metrics.get('lane_change_cost') or 0.)
            unsafe_fork = any(a == 2346 and b == 11640
                              for a, b in zip(self.route, self.route[1:]))
            reference_unsafe_fork = any(a == 2346 and b == 11640
                                        for a, b in zip(self.reference_route,
                                                        self.reference_route[1:]))
            status = {
                'mission_iteration': mission_key[0],
                'goal_generation': mission_key[1],
                'candidate_route_uuid': self.autoware_route_uuid,
                'calculation_started_at': calculation_started_at,
                'calculation_completed_at': time(),
                "mode": "EXPERIMENTAL GROUND-TRUTH MODE" if self.ground_truth else "MANUAL COST MODE",
                # Keep observed vehicle counts separate from manual traffic-cost
                # overrides. The RViz tooltip may show counts only when this
                # passive CARLA sample is recent and explicitly identified.
                "vehicle_count_source": "CARLA_GROUND_TRUTH"
                    if self.ground_truth_counts is not None else "UNAVAILABLE",
                "vehicle_count_sample_at": self.ground_truth_sample_at,
                "vehicle_counts_by_lanelet": self.ground_truth_counts,
                "traffic_cost_by_lanelet": {lane: self.costs.components(lane)[0]
                                            for lane in self.ground_truth_counts or {}},
                "autoware_reroute_enabled": reroute_enabled,
                "autoware_reroute_status_file": "reroute_status.json",
                "start_lanelet": start_id,
                "goal_lanelet": goal_id,
                # Exact endpoint poses make the embedded RViz map match the
                # coordinates used by route_markers; these are display metadata
                # only and do not affect route search or costs.
                "display_start_xy": list(self.home_xy) if self.home_xy is not None else None,
                "remaining_start_xy": list(start_xy) if start_xy is not None else None,
                "display_route_polylines": route_lines(self.graph,self.display_view,self.route,self.costs,start_xy,goal_xy),
                "display_alternative_polylines": route_lines(self.graph,self.display_view,alternative,self.costs,start_xy,goal_xy),
                "route_geometry_schema": 1,
                "route_road_signature": road_path_signature(self.route,self.road_view,self.display_view),
                "autoware_road_signature": road_path_signature(self.autoware_route,self.road_view,self.display_view),
                "autoware_route_uuid": self.autoware_route_uuid,
                "spatial_search": primary_diagnostics,
                "traffic_cost_confirmed": traffic_fresh,
                "vehicle_count": metrics.get('vehicle_count'),
                "lane_change_count": metrics.get('lane_changes'),
                "lane_change_cost": metrics.get('lane_change_cost'),
                "traffic_cost": metrics.get('traffic_cost'),
                "cost_weights": self.config.get('cost_weights',{}),
                "display_goal_xy": list(goal_xy) if goal_xy is not None else None,
                "route_lanelets": self.route,
                "route_waypoint_lanelets": waypoint_ids,
                "reference_shortest_lanelets": self.reference_route,
                "autoware_preferred_lanelets": self.autoware_route,
                "route_source": "DIJKSTRA_VIA_ACCEPTED_WAYPOINTS" if waypoint_ids else "DIJKSTRA",
                "total_cost": round(total_cost, 3) if math.isfinite(total_cost) and traffic_fresh else None,
                "route_status": ("AVAILABLE" if self.route else
                                 "SEARCH LIMIT" if not primary_diagnostics.get("search_complete", True) else
                                 "NO ROUTE" if start_id is not None and goal_id is not None
                                 else "WAITING FOR START AND GOAL"),
                "previous_total_cost": self.last_total_cost,
                "changed_entry_costs": changed_entry_costs,
                "changed_road_costs": {
                    edge: {"before": self.previous_road_costs[edge], "after": value}
                    for edge, value in road_costs.items()
                    if edge in self.previous_road_costs and value != self.previous_road_costs[edge]
                },
                "alternative_route": alternative,
                "alternative_kind": "SECOND_DISTINCT_ROAD_PATH",
                "route_road_signature": road_path_signature(self.route, self.road_view, self.display_view),
                "alternative_road_signature": road_path_signature(alternative, self.road_view, self.display_view),
                "shared_route_lanelets": [lane for lane in self.route if lane in alternative],
                "shared_route_transitions": [list(pair) for pair in zip(self.route, self.route[1:])
                                             if pair in set(zip(alternative, alternative[1:]))],
                "alternative_cost": (round(alternative_cost, 3)
                                     if math.isfinite(alternative_cost) and traffic_fresh else None),
                "alternative_status": ("AVAILABLE" if alternative else
                                       "NO ALTERNATIVE ROUTE" if alternative_diagnostics.get("search_complete", True)
                                       else "ALTERNATIVE SEARCH LIMIT"),
                "alternative_diagnostics": alternative_diagnostics,
                "alternative_contains_unverified_town03_fork": alternative_unverified,
                "costed_edges": sum(map(len, self.graph.edges.values())),
                "road_segments_displayed": len(self.display_view["edges"]),
                "road_nodes_displayed": len(self.display_view["nodes"]),
                "display_edges": len(self.display_view["edges"]),
                "display_cost_directions": sum(len(value["directions"]) for value in display_costs.values()),
                "source_road_nodes": len(self.road_view["nodes"]),
                "source_road_edges": len(self.road_view["edges"]),
                "display_cost_contributions": display_contributions,
                "display_alternative_contributions": display_alternative_contributions,
                "display_cost_sum": sum(item["total"] for item in display_contributions),
                "cost_unit": "m-equivalent; D + alpha*N/max(L,Lmin) + beta*M",
                "map_repairs": {key: value for key, value in self.map_repairs.items()
                                if key not in ('joins', 'lane_changes', 'point_aliases', 'added_connections')},
                "verified_join_count": len(self.map_repairs.get('joins', [])),
                "verified_lane_change_count": len(self.map_repairs.get('lane_changes', [])),
                "repair_evidence_file": "Town03/lanelet2_map.repairs.json",
                "route_roads": road_sequence(self.route, self.road_view),
                "alternative_roads": road_sequence(alternative, self.road_view),
                "route_cost_contributions": contributions,
                "alternative_cost_contributions": alternative_contributions,
                "route_contribution_sum": sum(item["total"] for item in contributions),
                "road_cost_directions": sum(len(value["directions"]) for value in road_costs.values()),
                "blocked_roads": self.overrides.get("blocked_roads", []),
                "road_traffic_counts": self.overrides.get("road_traffic_counts", {}),
                "preview_only": bool(preview),
                "road_generation_ms": round(self.road_generation_ms, 3),
                "distance_cost": round(distance_cost, 3),
                "dynamic_penalty": round(dynamic_penalty, 3),
                "contains_unverified_town03_fork": unsafe_fork,
                "reference_contains_unverified_town03_fork": reference_unsafe_fork,
                "blocked_lanelets": sorted(self.costs.blocked),
                "partial_obstacles": sorted(self.costs.partial_obstacles),
                "blocked_edges": blocked_edges,
                "congested_edges": congested_edges,
                "traffic_counts": self.costs.traffic_counts,
                "graph_generation_ms": round(self.graph.generation_ms, 3),
                "dijkstra_ms": round(dijkstra_ms, 3),
                "recalculation_ms": round((perf_counter() - began) * 1000, 3),
            }
            self.latest_status = status
            self.log_event("route_recalculated", previous_route=previous_route,
                           previous_cost=self.last_total_cost,
                           previous_route_cost_under_new_costs=(round(previous_cost, 3)
                               if math.isfinite(previous_cost) else None),
                           candidate_route=candidate,
                           candidate_cost=round(candidate_cost, 3) if math.isfinite(candidate_cost) else None,
                           **status)
            self.last_total_cost = status["total_cost"]
            self.previous_edge_costs = edge_costs
            self.previous_road_costs = road_costs
            self.cost_pub.publish(cost_label_markers(
                self.display_view, total_cost, alternative_cost, stamp, bool(self.route),
                status["route_status"], status["alternative_status"]))
            self.alternative_pub.publish(alternative_markers(
                self.graph, alternative, stamp, self.display_view, self.route, self.costs,
                start_xy, goal_xy))
        improvement = {'confirmed':False}
        active_path = []
        active_cost = math.inf
        active_reason = "ACTIVE_ROUTE_IDENTITY_OR_INPUT_UNCONFIRMED"
        active_native_path = []
        active_cost_rejection = None
        remaining_blocked = None
        remaining_preferred_blocked = set()
        query = self.route_query
        active = self.reroute.route
        pose_fresh = bool(self.ego_at and time()-self.ego_at < 2.)
        response = read_json(self.log_dir.parent/'route-response.json', {})
        response_current = (response.get('success') and
            response.get('goal_generation') == mission.get('goal_generation') and
            response.get('iteration') == mission.get('iteration'))
        if query and active and goal_xy is not None and pose_fresh and response_current:
            goal = active.goal_pose.position
            goal_matches = math.hypot(goal.x-goal_xy[0],goal.y-goal_xy[1]) <= self.config['reroute']['goal_match_tolerance_m']
            if goal_matches:
                active_native_path,active_reason = active_route_witness(self.search_graph,active.segments,start_id,goal_id)
                if active_native_path:
                    first = next(index for index, segment in enumerate(active.segments)
                                 if any(int(p.id) == start_id for p in segment.primitives))
                    remaining_segments = active.segments[first:]
                    remaining_blocked = {int(p.id) for segment in remaining_segments
                                         for p in segment.primitives} & self.costs.blocked
                    remaining_preferred_blocked = {
                        int(segment.preferred_primitive.id) for segment in remaining_segments
                    } & remaining_blocked
                allowed = {int(p.id) for segment in active.segments for p in segment.primitives}
                restricted = copy.copy(self.search_graph)
                restricted.edges = {a:[b for b in edges if b in allowed]
                                    for a,edges in self.search_graph.edges.items() if a in allowed}
                restricted.lanelets = {a:lane for a,lane in self.search_graph.lanelets.items() if a in allowed}
                cache_key = (self.fingerprint,tuple(sorted(allowed)),self.autoware_route_uuid)
                if self.active_query_cache is not None and self.active_query_cache[0] == cache_key:
                    _,active_path,active_cost = self.active_query_cache
                else:
                    active_path,active_cost,_ = query.search(restricted,start_id,goal_id)
                    self.active_query_cache = (cache_key,active_path,active_cost)
                if not active_path and active_native_path:
                    initial = query.initial(active_native_path[0])
                    station = initial[0] if initial else None
                    for a,b in zip(active_native_path,active_native_path[1:]):
                        item = query.extend(a,b,station) if station is not None else None
                        if item is None:
                            lateral = b not in query.following.get(a,())
                            active_cost_rejection = dict(source=a,target=b,
                                reason=('ROAD_GROUP_UNRESOLVED' if lateral and query.groups[a]!=query.groups[b]
                                        else 'POSITION_OR_CHANGE_DISTANCE_UNCONFIRMED'),
                                source_group=query.groups[a],target_group=query.groups[b],station=station)
                            break
                        station = item[0]
                candidate_cost = query.summary(self.route)['total']
                if traffic_fresh and candidate_cost is not None and (active_path or allowed & self.costs.blocked):
                    ratio = (1.-candidate_cost/active_cost) if math.isfinite(active_cost) and active_cost>0 else 1.
                    improvement = {'confirmed':True,'ratio':ratio,
                        'same_directed_roads':bool(active_native_path) and
                            directed_road_signature(self.search_graph,self.route,self.road_view,self.display_view) ==
                            directed_road_signature(self.search_graph,active_native_path,self.road_view,self.display_view),
                        'candidate_cost':candidate_cost,
                        'active_remaining_cost':active_cost if math.isfinite(active_cost) else None,
                        # Compare both routes using the same position-aware cost model.
                        # A shorter accepted route can still cost more due to a lane change.
                        'candidate_breakdown':query.summary(self.route),
                        'active_corridor_breakdown':query.summary(active_path) if active_path else None,
                        'required_improvement_ratio':self.config['reroute']['min_improvement_ratio']}
        if not improvement.get('confirmed'):
            improvement['reason'] = active_reason if not active_native_path else ('ACTIVE_ROUTE_COST_UNCONFIRMED: '+str(active_cost_rejection) if active_cost_rejection else 'ACTIVE_ROUTE_POSITION_FEASIBILITY_COST_UNCONFIRMED')
        context = {'mission':list(mission_key), 'cost_fingerprint':self.costs.fingerprint()}
        self.reroute.update(self.route, goal_xy, self.costs.blocked,
                            reroute_enabled and pose_fresh and
                            (traffic_fresh or bool(remaining_preferred_blocked)),
                            bool(preview),context=context,improvement=improvement,
                            remaining_blocked=remaining_preferred_blocked)
        # Keep the accepted route visible during search timeouts. This witness is
        # display-only when localization is stale and cannot authorize a reroute.
        display_active_path = active_native_path
        if (not display_active_path and not pose_fresh and query and active and
                goal_xy is not None and response_current and not preview):
            goal = active.goal_pose.position
            if math.hypot(goal.x-goal_xy[0], goal.y-goal_xy[1]) <= self.config['reroute']['goal_match_tolerance_m']:
                display_active_path, _ = active_route_witness(
                    self.search_graph, active.segments, start_id, goal_id)
        if self.latest_status is not None:
            blocked_road_ids = []
            if remaining_blocked:
                for road_id in self.overrides.get('blocked_roads', []):
                    edge = self.display_view['edges'].get(
                        int(road_id), self.road_view['edges'].get(int(road_id), {}))
                    if remaining_blocked.intersection(edge.get('state_lanelets', edge.get('lanelets', []))):
                        blocked_road_ids.append(int(road_id))
            self.latest_status.update(
                candidate_state='CALCULATED' if self.route else 'UNAVAILABLE',
                application_state=dict(self.reroute.status),
                route_comparison=improvement,
                active_witness_lanelets=active_native_path,
                active_cost_witness_lanelets=active_path,
                active_route_validation=active_reason,
                active_cost_rejection=active_cost_rejection,
                active_cost_validation=("CONFIRMED" if active_path else "POSITION_FEASIBILITY_OR_CORRIDOR_COST_UNCONFIRMED"),
                active_remaining_cost=active_cost if math.isfinite(active_cost) else None,
                active_remaining_blocked_lanelets=sorted(remaining_blocked) if remaining_blocked is not None else None,
                active_remaining_preferred_blocked_lanelets=sorted(remaining_preferred_blocked),
                active_remaining_blocked_roads=blocked_road_ids,
                route_directed_signature=directed_road_signature(self.search_graph,self.route,self.road_view,self.display_view),
                autoware_directed_signature=directed_road_signature(self.search_graph,active_native_path or self.autoware_route,self.road_view,self.display_view),
                autoware_road_signature=road_path_signature(active_native_path or self.autoware_route,self.road_view,self.display_view),
                autoware_route_uuid=self.autoware_route_uuid,
                active_geometry_confirmed=bool(active_native_path and pose_fresh and response_current),
                mission_route_confirmed=bool(response_current),
                display_active_route_polylines=route_lines(self.graph,self.display_view,display_active_path,None,start_xy,goal_xy),
                localization_stale=not pose_fresh and not preview,
                ego_sample_at=self.ego_at,ego_fresh=pose_fresh,
                vehicle_count_sample_at=self.ground_truth_sample_at,
                vehicle_counts_by_lanelet=self.ground_truth_counts)
        marker_path = self.route or display_active_path
        self.route_pub.publish(route_markers(
            self.graph, self.costs, marker_path, start_xy, goal_xy, stamp,
            self.display_view))
        self.lane_route_pub.publish(route_markers(
            self.graph, self.costs, marker_path, start_xy, goal_xy, stamp))
        if self.latest_status is not None:
            self.latest_status.update(
                display_route_polylines=route_lines(self.graph,self.display_view,self.route,self.costs,start_xy,goal_xy),
                display_alternative_polylines=route_lines(self.graph,self.display_view,self.alternative_route,self.costs,start_xy,goal_xy))
        if (self.latest_status is not None and
                (recalculated or time() - self.last_status_heartbeat >= 1.0)):
            self.write_status(self.latest_status)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--map-path", required=True)
    parser.add_argument("--log-dir", required=True)
    parser.add_argument("--config", default="/project/config/dynamic_routing.yaml")
    traffic = parser.add_mutually_exclusive_group()
    traffic.add_argument("--ground-truth", dest="ground_truth", action="store_true")
    traffic.add_argument("--manual-costs", dest="ground_truth", action="store_false")
    parser.set_defaults(ground_truth=None)
    args = parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = DynamicRouteNode(args)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)

    def stop_handler(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, stop_handler)
    signal.signal(signal.SIGTERM, stop_handler)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        stamp = node.get_clock().now().to_msg()
        empty = MarkerArray(markers=[clear("map", stamp)])
        node.graph_pub.publish(empty)
        node.lane_graph_pub.publish(empty)
        node.route_pub.publish(empty)
        node.alternative_pub.publish(empty)
        node.lane_route_pub.publish(empty)
        node.cost_pub.publish(empty)
        node.all_cost_pub.publish(empty)
        node.reroute.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
