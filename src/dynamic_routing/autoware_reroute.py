"""Validated candidate -> installed RouteHandler -> ADAPI -> route/trajectory check.

The initial baseline applies routes only while Ego is stopped in STOP mode.
It never changes operation mode, sends vehicle commands, or advances CARLA.
"""
import copy
import json
import math
from pathlib import Path
from time import monotonic, time
from uuid import uuid4

import lanelet2
import autoware_lanelet2_extension_python.regulatory_elements  # noqa: F401  (roundabout element)
from autoware_adapi_v1_msgs.msg import OperationModeState, RouteState, RouteSegment, RoutePrimitive
from autoware_adapi_v1_msgs.srv import SetRoute
from autoware_planning_msgs.msg import LaneletRoute, Trajectory
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String
from tier4_planning_msgs.msg import RerouteAvailability
from tier4_rtc_msgs.msg import CooperateStatusArray
from rcl_interfaces.srv import GetParameters
import sys
import os
import signal
import subprocess
import shlex
import hashlib


def candidate_error(graph, path, blocked):
    if not path:
        return 'NO ROUTE'
    if len(path) != len(set(path)):
        return 'REPEATED LANELET'
    if any(lane not in graph.lanelets for lane in path):
        return 'LANELET ABSENT FROM AUTOWARE MAP'
    if set(path) & set(blocked):
        return 'BLOCKED LANELET'
    if any(b not in graph.edges[a] for a,b in zip(path,path[1:])):
        return 'CONNECTION ABSENT FROM AUTOWARE MAP'
    return None


class AutowareReroute:
    def __init__(self, node, original_graph, settings, log_dir):
        self.node, self.graph, self.settings = node, original_graph, settings
        self.log_dir = Path(log_dir)
        self.log_dir.mkdir(parents=True,exist_ok=True)
        self.mode = self.state = self.route = self.odom = self.trajectory = None
        self.odom_time = self.trajectory_time = self.route_time = 0.0
        self.previous_speed = self.acceleration = 0.0
        self.stopped_since = 0.0
        self.key = self.token = self.failed_key = None
        self.segments = None
        self.future = None
        self.response_received = False
        self.sent = self.last_applied = 0.0
        self.applied_once = False
        self.expected = []
        self.status = {}
        self.availability = None
        self.availability_callbacks = MutuallyExclusiveCallbackGroup()
        self.rtc = {}
        self.capability = False
        self.capability_at = 0.0
        self.capability_future = None
        self.last_capability_query = 0.0
        self.last_attempt = 0.0
        self.safety_rejected_path = None
        self.submitted_context = None
        self.submitted_epoch = None
        self.road_signature = None
        self.submitted_allowed = set()
        self.submitted_route_uuid = None
        self.submitted_goal = None
        self.helper_proc = None
        self.helper_map_ready = False
        self.live_edges = None
        self.last_helper_probe = 0.
        self.helper_started_at = 0.
        sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts/run'))
        from drive_stop_coordinator import Coordinator
        self.coordinator = Coordinator(self.log_dir.parent)
        self.capability_client = node.create_client(GetParameters,
            '/planning/mission_planning/mission_planner/get_parameters')
        node.create_subscription(RerouteAvailability,
            '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/output/is_reroute_available',
            self.on_available, 1, callback_group=self.availability_callbacks)
        for side in ('left','right'):
            node.create_subscription(CooperateStatusArray,'/planning/cooperate_status/lane_change_'+side,
                lambda msg, side=side:self.on_rtc(side,msg),10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = node.create_publisher(String, '/experimental/dynamic_routing/segment_request', latched)
        self.client = node.create_client(SetRoute, '/api/routing/change_route')
        node.create_subscription(String, '/experimental/dynamic_routing/segment_response', self.on_segments, latched)
        node.create_subscription(OperationModeState, '/api/operation_mode/state', self.on_mode, latched)
        node.create_subscription(RouteState, '/api/routing/state', self.on_state, latched)
        node.create_subscription(LaneletRoute, '/planning/mission_planning/route', self.on_route, latched)
        from nav_msgs.msg import Odometry
        node.create_subscription(Odometry, '/localization/kinematic_state', self.on_odom, qos_profile_sensor_data)
        node.create_subscription(Trajectory, '/planning/trajectory', self.on_trajectory, 1)

    def ensure_helper(self):
        """Build/start only the read-only Native helper, never another RViz."""
        now=monotonic()
        subscribers=self.pub.get_subscription_count()
        if subscribers:
            if self.helper_map_ready and self.live_edges is not None:
                return True
            if now-self.last_helper_probe > 1.:
                self.pub.publish(String(data=json.dumps({'token':'native-map-audit','audit':True})))
                self.last_helper_probe=now
            self.report('VALIDATING LIVE NATIVE GRAPH')
            return False
        self.helper_map_ready=False;self.live_edges=None
        if self.helper_proc is not None:
            if self.helper_proc.poll() is None:
                self.report('NATIVE HELPER PREPARATION TIMEOUT' if now-self.helper_started_at > 60. else 'PREPARING NATIVE HELPER')
                return False
            self.report('NATIVE HELPER FAILED',exit_code=self.helper_proc.returncode)
            return False
        root=Path(__file__).resolve().parent/'rviz_hover'
        build=Path('/tmp/dynamic-routing-native-helper')
        q=shlex.quote
        command=(f'cmake -S {q(str(root))} -B {q(str(build))} && '
                 f'cmake --build {q(str(build))} --target route_segments -j2 && '
                 f'exec {q(str(build/"route_segments"))} --ros-args -p use_sim_time:=true')
        evidence={str(f.relative_to(root)):hashlib.sha256(f.read_bytes()).hexdigest()
                  for f in root.iterdir() if f.is_file()}
        (self.log_dir/'native-helper-source.json').write_text(json.dumps(evidence,indent=2))
        with (self.log_dir/'native-helper.log').open('a') as log:
            self.helper_proc=subprocess.Popen(['bash','-c',command],stdout=log,stderr=subprocess.STDOUT,
                                              start_new_session=True)
        self.helper_started_at=now
        self.report('PREPARING NATIVE HELPER')
        return False

    def close(self):
        if self.helper_proc is not None and self.helper_proc.poll() is None:
            try:
                os.killpg(self.helper_proc.pid,signal.SIGINT)
                self.helper_proc.wait(timeout=5.)
            except (ProcessLookupError,subprocess.TimeoutExpired):
                self.node.log_event('native_helper_cleanup_unconfirmed',pid=self.helper_proc.pid)
        # Existing external helpers are not owned or signalled by this node.

    def on_available(self,msg):
        self.availability = (bool(msg.availability), monotonic())

    def on_rtc(self,side,msg):
        busy = any(item.state.type in (1,2) or
                   (item.state.type == 0 and (item.requested or item.command_status.type == 1))
                   for item in msg.statuses)
        self.rtc[side] = (monotonic(),busy)

    def update_capability(self):
        now=monotonic()
        if self.capability_future is not None and self.capability_future.done():
            try:
                values=self.capability_future.result().values
                self.capability=bool(values and values[0].type == 1 and values[0].bool_value)
                self.capability_at=now
            except Exception:
                self.capability=False
            self.capability_future=None
        if self.capability_future is None and now-self.last_capability_query > 5 and self.capability_client.service_is_ready():
            request=GetParameters.Request();request.names=['allow_reroute_in_autonomous_mode']
            self.capability_future=self.capability_client.call_async(request)
            self.last_capability_query=now

    def moving_error(self):
        now=monotonic();timeout=self.settings.get('reroute_available_timeout_s',1.)
        if not self.settings.get('allow_moving_reroute',False):
            return 'MOVING REROUTE NOT ENABLED'
        if not self.capability or now-self.capability_at > 10:
            return 'PLANNER MOVING-REROUTE CAPABILITY UNCONFIRMED'
        sample = self.availability
        if sample is None:
            return 'BPP REROUTE SIGNAL NOT RECEIVED'
        allowed, received_at = sample
        if now-received_at > timeout:
            return 'BPP REROUTE SIGNAL STALE'
        if not allowed:
            return 'BPP REROUTE DENIED'
        if any(side not in self.rtc or now-self.rtc[side][0] > timeout or self.rtc[side][1]
               for side in ('left','right')):
            return 'LANE CHANGE BUSY OR RTC STATUS STALE'
        state=self.coordinator.snapshot()
        if state.get('state') != 'DRIVING' or state.get('final_stop') or state.get('pending') or state.get('drive_inhibit'):
            return 'COORDINATOR DOES NOT OWN AN ACTIVE DRIVE'
        return None

    def on_mode(self, msg): self.mode = msg
    def on_state(self, msg): self.state = msg
    def on_route(self, msg, message_info):
        from route_ownership import RouteOwnership, publisher_gid_digest
        try:RouteOwnership(self.coordinator).observe_route(msg,publisher_gid_digest(message_info))
        except RuntimeError as error:self.report('WAITING',reason='ROUTE OWNERSHIP: '+str(error))
        self.route, self.route_time = msg, monotonic()
    def on_trajectory(self, msg):
        self.trajectory, self.trajectory_time = msg, monotonic()
    def on_odom(self, msg):
        now = monotonic()
        v = msg.twist.twist.linear
        speed = math.hypot(v.x,v.y)
        self.acceleration = abs(speed-self.previous_speed)/max(now-self.odom_time, .001) if self.odom_time else 0.0
        self.stopped_since = (self.stopped_since or now) if speed <= self.settings['max_stopped_speed_mps'] else 0.0
        self.previous_speed, self.odom_time, self.odom = speed, now, msg

    def report(self, state, **details):
        value = {'state': state, **details}
        if value != self.status:
            self.status = value
            (self.log_dir/'reroute_status.json').write_text(json.dumps({'time':time(), **value},indent=2))
            sample = self.availability
            self.node.log_event(
                'autoware_reroute', **value,
                bpp_reroute_allowed=sample[0] if sample else None,
                bpp_signal_age_s=round(monotonic()-sample[1], 3) if sample else None)

    def on_segments(self, msg):
        result = json.loads(msg.data)
        if result.get('helper_ready'):
            self.helper_map_ready = False
            self.live_edges = None
            self.segments = None
            self.key = None
        if 'connections' in result:
            self.live_edges = {(int(edge['source']),int(edge['target'])) for edge in result['connections']}
            self.helper_map_ready = True
            (self.log_dir/'native-live-graph-audit.json').write_text(json.dumps(result))
        if self.token is not None and result.get('token') == self.token:
            self.segments = result

    def stable_error(self):
        now = monotonic()
        if not self.odom or now-self.odom_time > self.settings['localization_timeout_s']:
            return 'WAITING FOR FRESH LOCALIZATION'
        if not self.mode or self.mode.is_in_transition:
            return 'WAITING FOR STABLE OPERATION MODE'
        if self.mode.mode == OperationModeState.AUTONOMOUS:
            if not self.mode.is_autoware_control_enabled:
                return 'AUTOWARE CONTROL NOT ENABLED'
            error=self.moving_error()
            if error: return error
            if not self.state or self.state.state != RouteState.SET or not self.route:
                return 'WAITING FOR AUTOWARE ROUTE SET'
            return None
        if self.mode.mode != OperationModeState.STOP:
            return 'WAITING FOR STOP MODE'
        if (self.previous_speed > self.settings['max_stopped_speed_mps'] or
                self.acceleration > self.settings['max_acceleration_mps2'] or
                not self.stopped_since or now-self.stopped_since < self.settings['stable_stop_duration_s']):
            return 'WAITING FOR STABLE STOPPED EGO'
        if not self.state or self.state.state != RouteState.SET or not self.route:
            return 'WAITING FOR AUTOWARE ROUTE SET'
        return None

    def trajectory_ready(self):
        trajectory = self.trajectory
        if not trajectory or self.trajectory_time <= self.route_time or len(trajectory.points) < 2:
            return False
        def stamp(value): return value.sec+value.nanosec*1e-9
        if stamp(trajectory.header.stamp) < stamp(self.route.header.stamp):
            return False
        points = trajectory.points
        if any(not all(math.isfinite(v) for v in (p.pose.position.x,p.pose.position.y,
                p.longitudinal_velocity_mps)) for p in points):
            return False
        ego = self.odom.pose.pose.position
        first = min(range(len(points)), key=lambda i: math.hypot(
            points[i].pose.position.x-ego.x, points[i].pose.position.y-ego.y))
        allowed = {p.id for section in self.route.segments for p in section.primitives}
        lanes = [self.graph.lanelets[lane] for lane in allowed if lane in self.graph.lanelets]
        tolerance = self.settings['trajectory_corridor_tolerance_m']
        return bool(lanes) and all(min(lanelet2.geometry.distance(lane,
            lanelet2.core.BasicPoint2d(p.pose.position.x,p.pose.position.y)) for lane in lanes) <= tolerance
            for p in points[first:])

    def hold_for_block(self, context, blocked):
        """Stop when the active route runs into a blocked road with no detour."""
        key = (json.dumps((context or {}).get('mission')), tuple(sorted(blocked)))
        now = monotonic()
        if key != getattr(self, 'block_key', None):
            self.block_key, self.block_since, self.block_held = key, now, False
        if self.block_held or now-self.block_since < 3. or self.coordinator.snapshot().get('state') != 'DRIVING':
            return
        try:
            # The GUI HOLD action owns the physical STOP and its confirmation.
            with (self.log_dir.parent/'ui-command.request').open('x') as output:
                output.write('hold\n')
            self.block_held = True
        except FileExistsError:
            pass

    def update(self, path, goal_xy, blocked, enabled, preview=False, *, context=None, improvement=None,
               remaining_blocked=()):
        now = monotonic()
        self.update_capability()
        # Finish an already submitted transaction, even if the user disables rerouting.
        if self.future is not None:
            if not self.future.done():
                if now-self.sent > self.settings['response_timeout_s']:
                    self.report('RESPONSE TIMEOUT', reason='Request may still complete; awaiting service result')
                return
            try:
                response = self.future.result()
                if not self.response_received:
                    self.response_received = True
                    (self.log_dir/'reroute_response.json').write_text(json.dumps({
                        'success':response.status.success, 'code':response.status.code,
                        'message':response.status.message, 'time':time()},indent=2))
                if context is not None and self.submitted_context != context.get('mission'):
                    self.failed_key = self.key
                    self.report('SUPERSEDED RESPONSE', reason='Goal/mission changed while service was pending')
                    self.future = None
                    return
                if self.submitted_epoch is not None and self.coordinator.snapshot().get('epoch') != self.submitted_epoch:
                    self.failed_key = self.key
                    self.report('SUPERSEDED RESPONSE', reason='Coordinator epoch changed; no active-route claim')
                    self.future = None
                    return
                if not response.status.success:
                    self.failed_key = self.key
                    if response.status.message == 'New route is not safe. Reroute failed.':
                        self.safety_rejected_path = self.key[0]
                    self.report('REJECTED', code=response.status.code, reason=response.status.message)
                    self.future = None
                    return
            except Exception as error:
                self.failed_key = self.key
                self.report('SERVICE ERROR', reason=str(error))
                self.future = None
                return
            actual = [s.preferred_primitive.id for s in self.route.segments] if self.route else []
            try:
                same_roads = (self.road_signature is not None and actual and
                    self.road_signature(actual) == self.road_signature(self.expected) and
                    all(p.id in self.submitted_allowed for section in self.route.segments for p in section.primitives))
                goal = self.route.goal_pose.position if self.route else None
                goal_matches = (goal is not None and self.submitted_goal is not None and
                    math.hypot(goal.x-self.submitted_goal[0],goal.y-self.submitted_goal[1]) <= self.settings['goal_match_tolerance_m'])
                uuid_changed = (self.route is not None and tuple(self.route.uuid.uuid) != self.submitted_route_uuid)
                ready = (self.route_time > self.sent and uuid_changed and goal_matches and
                         (actual == self.expected or same_roads) and self.trajectory_ready())
            except Exception as error:
                self.report('APPLIED BUT VERIFICATION ERROR', reason=str(error))
                self.failed_key, self.future = self.key, None
                return
            if ready:
                self.report('APPLIED', preferred_lanelets=actual, trajectory_points=len(self.trajectory.points))
                self.last_applied = now
                self.applied_once = True
                self.future = None
                return
            if now-self.sent > self.settings['trajectory_timeout_s']:
                self.report('APPLIED BUT VERIFICATION FAILED', expected=self.expected, actual=actual)
                self.failed_key = self.key
                self.future = None
            return
        if not enabled:
            self.failed_key = self.key = None
            self.report('OFF')
            return
        if preview:
            self.report('PREVIEW ONLY', reason='Preview inputs cannot change the Autoware route')
            return
        error = candidate_error(self.graph,path,blocked)
        if error:
            if remaining_blocked:
                self.hold_for_block(context, blocked)
            self.report('INCOMPATIBLE CANDIDATE', reason=error)
            return
        self.block_key = None
        # A blocked road must be left whatever the cost comparison says.
        if improvement is not None and not remaining_blocked:
            if not improvement.get('confirmed'):
                self.report('WAITING',reason=(improvement or {}).get('reason','ACTIVE ROUTE COST OR INPUT FRESHNESS UNCONFIRMED'))
                return
            if improvement.get('same_directed_roads') is True:
                self.report('KEEPING ACTIVE ROUTE',reason='SAME DIRECTED ROAD PATH',**improvement)
                return
            ratio = improvement.get('ratio',0.)
            if (not math.isfinite(ratio) or ratio <= 0. or
                    ratio < self.settings.get('min_improvement_ratio',0.)):
                self.report('KEEPING ACTIVE ROUTE',reason='COST IMPROVEMENT BELOW THRESHOLD',**improvement)
                return
        if not self.ensure_helper():
            return
        if any((a,b) not in self.live_edges for a,b in zip(path,path[1:])):
            self.report('INCOMPATIBLE CANDIDATE',reason='CONNECTION ABSENT FROM LIVE AUTOWARE GRAPH')
            return
        key = (tuple(path), tuple(sorted(blocked)), tuple(goal_xy or ()),
               json.dumps(context,sort_keys=True) if context is not None else None)
        if key != self.key:
            self.key, self.token, self.segments = key, str(uuid4()), None
            self.pub.publish(String(data=json.dumps({'token':self.token,'lanelets':path,'blocked':sorted(blocked)})))
            self.segment_sent = now
        if self.failed_key == key:
            return
        error = self.stable_error()
        if error:
            self.report('WAITING', reason=error)
            return
        if not self.segments:
            if now-self.segment_sent > self.settings['response_timeout_s']:
                self.failed_key = key
                self.report('SEGMENT HELPER TIMEOUT')
            else:
                self.report('VALIDATING AUTOWARE SEGMENTS')
            return
        if 'error' in self.segments:
            self.failed_key = key
            self.report('INCOMPATIBLE CANDIDATE', reason=self.segments['error'])
            return
        self.expected = [s['preferred'] for s in self.segments['segments']]
        existing = [s.preferred_primitive.id for s in self.route.segments]
        if self.expected and self.expected[0] in existing:
            index = existing.index(self.expected[0])
            remaining = self.route.segments[index:]
            if existing[index:] == self.expected and not any(
                    p.id in blocked for s in remaining for p in s.primitives):
                if self.status.get('state') != 'APPLIED':
                    self.report('ALREADY APPLIED', preferred_lanelets=self.expected)
                return
        cooldown = self.settings['cooldown_s']
        retry_delay = cooldown
        if self.safety_rejected_path is not None and key[0] != self.safety_rejected_path:
            retry_delay = min(cooldown, self.settings.get('different_candidate_retry_s', cooldown))
        if now-self.last_applied < cooldown or now-self.last_attempt < retry_delay:
            self.report('WAITING', reason='REROUTE COOLDOWN')
            return
        goal = self.route.goal_pose.position
        if goal_xy is None or math.hypot(goal.x-goal_xy[0],goal.y-goal_xy[1]) > self.settings['goal_match_tolerance_m']:
            self.report('WAITING', reason='SELECTED GOAL AND AUTOWARE GOAL DIFFER')
            return
        if not self.client.service_is_ready():
            self.report('WAITING', reason='/api/routing/change_route unavailable')
            return
        from route_ownership import RouteOwnership
        try:ownership_epoch=self.coordinator.ticket() if RouteOwnership(self.coordinator).settings() is not None else None
        except RuntimeError as error:
            self.report('WAITING',reason='ROUTE OWNERSHIP: '+str(error))
            return
        request = SetRoute.Request()
        request.header.frame_id = 'map'
        request.header.stamp = self.node.get_clock().now().to_msg()
        request.goal = copy.deepcopy(self.route.goal_pose)
        request.option.allow_goal_modification = False
        for item in self.segments['segments']:
            segment = RouteSegment()
            segment.preferred = RoutePrimitive(id=int(item['preferred']),type='lane')
            segment.alternatives = [RoutePrimitive(id=int(lane),type='lane')
                                    for lane in item['primitives'] if lane != item['preferred']]
            request.segments.append(segment)
        (self.log_dir/'reroute_request.json').write_text(json.dumps({
            'lanelets':path, 'segments':self.segments['segments'], 'service':'/api/routing/change_route',
            'stamp_sec':request.header.stamp.sec, 'stamp_nanosec':request.header.stamp.nanosec},indent=2))
        self.sent = now
        self.response_received = False
        self.submitted_allowed = {int(lane) for item in self.segments['segments'] for lane in item['primitives']}
        self.submitted_route_uuid = tuple(self.route.uuid.uuid)
        self.submitted_goal = (request.goal.position.x, request.goal.position.y)
        self.submitted_context = context.get('mission') if context is not None else None
        self.submitted_epoch = None
        # Serialize the final ownership check with the same STOP/HOLD lock.
        # This request never enables Drive; a later STOP epoch supersedes it.
        with self.coordinator.locked() as state:
            if self.mode.mode == OperationModeState.AUTONOMOUS:
                if state.get('state') != 'DRIVING' or state.get('final_stop') or state.get('pending') or state.get('drive_inhibit'):
                    self.report('WAITING',reason='COORDINATOR CHANGED BEFORE DISPATCH')
                    return
                self.submitted_epoch = state['epoch']
            from route_ownership import send_route
            try:
                generation=(self.submitted_context[1] if isinstance(self.submitted_context,(list,tuple)) and len(self.submitted_context)>1 else None)
                authority=RouteOwnership(self.coordinator).pickup_reroute_authority(
                    state,generation,self.submitted_route_uuid,request.goal)
                route_authority=authority
                if authority:
                    request.option.allow_goal_modification=authority[
                        'point_goal_modification_allowed']
                    # The permission controls the Native request, not the
                    # ownership API. Keep only the fields accepted by the
                    # existing final route-send fence.
                    route_authority={key:value for key,value in authority.items()
                                     if key!='point_goal_modification_allowed'}
                self.future = send_route(self.coordinator,'passenger' if authority else 'dijkstra',lambda:self.client.call_async(request),
                                         state=state,goal=request.goal,action='change',request=request,
                                         source_uuid=self.submitted_route_uuid,expected_epoch=ownership_epoch,
                                         generation=generation,**(route_authority or {}))
            except RuntimeError as error:
                self.report('WAITING',reason=str(error))
                return
        self.last_attempt = now
        self.safety_rejected_path = None
        details=(dict(owner='passenger',mission_id=authority['mission_id'],generation=generation,
            source_route_uuid=bytes(self.submitted_route_uuid).hex(),selected_goal_lanelet=authority['selected_goal_lanelet']) if authority else {})
        self.report('REQUESTED', preferred_lanelets=self.expected,**details)
