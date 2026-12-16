"""Non-actuating Native manoeuvre preparation; no planner or mission FSM.

Uses current Autoware output and unchanged Pull Over validators. A request
preview is NOT a validated path, accepted Route, drive permission or legal stop.
"""
from dataclasses import dataclass
from pathlib import Path
import hashlib,math,time,uuid
from .route_contract import RouteWriteIntent,native_goal_fingerprint,native_route_preview,evaluate_route_contract
from .virtual_meeting_point_selection import actor_origin
from pull_over.geometry import footprint,contained
from pull_over.live_validation import polygons,validate_native_path,yaw
from pull_over.native_path_consistency import shoulder_path_goal_evidence,shoulder_route_goal_evidence
from pull_over.weather_execution import scene_clear
from pull_over.scene_geometry import swept_scene_clear


@dataclass(frozen=True)
class NativeManoeuvreIntent:
    binding: object  # existing CandidateBinding
    manoeuvre: str  # PULL_OVER or PULL_OUT_TO_DROPOFF
    token: str
    source_route_uuid: str
    goal_fingerprint: str
    departure: object = None  # existing completed PICKUP binding, never Goal B


@dataclass(frozen=True)
class NativePathObservation:
    binding: object
    request_token: str
    route_uuid: str
    route: object
    path: object
    objects: object
    current_pose: object
    response_success: bool
    requested_at: float
    response_at: float
    route_received_at: float
    path_received_at: float
    objects_received_at: float
    current_pose_received_at: float
    sim_time: float
    request_sim_time: float
    current_pose_frame: str
    planner_inputs: object = None


@dataclass(frozen=True)
class PullOutGeometryEvidence:
    intent: NativeManoeuvreIntent
    route_uuid: str
    path_sha256: str
    geometry: dict
    samples: tuple
    source: str


def path_fingerprint(path):
    from rclpy.serialization import serialize_message
    return hashlib.sha256(serialize_message(path)).hexdigest()


def goal_pose(binding):
    x,y,z,t=binding.candidate.rear_axle_pose
    return dict(position=dict(x=x,y=y,z=z),orientation=dict(x=0.,y=0.,z=math.sin(t/2),w=math.cos(t/2)))


def _stamp(msg):return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9

def _route_uuid(route):return bytes(int(v)for v in route.uuid.uuid).hex()

def _pose(p):return p.position.x,p.position.y,yaw(p)


class PassengerNativePreparation:
    """Stateless ports on the existing live bindings; no send or mode clients.

    Pull Out geometry must come from an extracted, separately validated common
    validator; the weather executor itself is NEVER imported/instantiated.
    Absence of that provider is NOT TESTED, not a geometric rejection.
    """
    def __init__(self,bindings,*,clock=time.monotonic,pull_out_validator='existing'):
        from .virtual_service import VirtualSettings
        self.operational_weather_guard=False
        self.bindings=bindings;self.clock=clock;self.pull_out_validator=self.common_pull_out if pull_out_validator=='existing'else pull_out_validator
        self.settings=VirtualSettings.load(bindings.root/'config/passenger_virtual_service.yaml')
        import yaml
        self.goal_profile=yaml.safe_load((bindings.root/'config/maps/town03_goal_planner.param.yaml').read_text())['/**']['ros__parameters']['goal_planner']['goal_search']

    def departure_body_matches(self,binding,pose):
        if binding.candidate.stop_strategy=='RIGHTMOST_LANE_STOP':
            return self.bindings.rightmost_detector.arrived(_pose(pose),int(binding.candidate.lanelet_id))
        return binding.candidate.lanelet_id in self.bindings.sites._containing(_pose(pose))

    def common_pull_out(self,intent,observation):
        from pull_over.native_swept_validation import validate_current_path
        geometry,samples=validate_current_path(observation.path,observation.current_pose,self.bindings.map_path)
        return PullOutGeometryEvidence(intent,observation.route_uuid,path_fingerprint(observation.path),geometry,
                                       tuple(samples),'existing_weather_native_swept_validation')

    def facts(self,binding):
        b=self.bindings;c=binding.candidate;s=binding.scope
        if (s.map_sha256,s.vehicle_sha256)!=(c.map_sha256,c.vehicle_sha256):raise RuntimeError('CANDIDATE_SCOPE_CHANGED')
        if (s.map_sha256,s.vehicle_sha256)!=(b.sites.shoulders.sha256,b.sites.shoulders.vehicle_sha256):raise RuntimeError('CURRENT_MAP_VEHICLE_REQUIRED')
        if hashlib.sha256(Path(b.map_path).read_bytes()).hexdigest()!=s.map_sha256:raise RuntimeError('MAP_CHANGED')
        if not all(math.isfinite(v) for v in (*c.rear_axle_pose,*binding.target_map)):raise RuntimeError('FINITE_CANDIDATE_AND_TARGET_REQUIRED')
        if c.stop_strategy=='RIGHTMOST_LANE_STOP':
            from pull_over.rightmost_lane import polygon
            detector=b.rightmost_detector;lane=int(c.lanelet_id);poly=tuple(polygon(detector.graph.lanelets[lane]))
            if tuple(c.polygon)!=poly:raise RuntimeError('CANDIDATE_POLYGON_CHANGED')
            x,y,z,t=c.rear_axle_pose;ok=detector.arrived((x,y,t),lane)
            return dict(osm_footprint='PASS'if contained(footprint(x,y,t),list(poly),True)else'FAIL',native_footprint='PASS'if ok else'FAIL',
                adjacent_roads=[str(lane)],entry_connection='NATIVE_ORDINARY_ROAD_ROUTE_REQUIRED',rear_axle_goal=c.rear_axle_pose,
                actor_origin_map=actor_origin(c.rear_axle_pose),distance_to_request_3d_m=math.dist(actor_origin(c.rear_axle_pose),binding.target_map),
                distance_reference='REQUEST_POINT_NOT_UNSPAWNED_NPC',goal_yaw=t,native_entry='NOT_TESTED',native_parking='NOT_TESTED',native_exit='NOT_TESTED',
                obstacles='NOT_TESTED',permission='UNKNOWN',configured_goal_profile=dict(state='NOT_APPLICABLE_RIGHTMOST_ROAD'),execution_authorized=False)
        row=b.sites.shoulders.rows[c.lanelet_id];road=row['adjacent_roads']
        if tuple(c.polygon)!=tuple(row['polygon']):raise RuntimeError('CANDIDATE_POLYGON_CHANGED')
        shared='UNCONFIRMED_UNIQUE_ADJACENT_ROAD_REQUIRED'
        if len(road)==1:
            polygons(b.map_path,int(road[0]),int(c.lanelet_id))
            shared='PASS_EXISTING_SHARED_BOUNDARY_NOT_NATIVE_MANOEUVRE'
        x,y,z,t=c.rear_axle_pose
        osm=contained(footprint(x,y,t),list(c.polygon),True)
        poly=b.sites.native.get(c.lanelet_id)
        native=poly is not None and poly.is_valid and poly.contains(b.sites.Polygon(footprint(x,y,t)))
        distance=math.dist(actor_origin(c.rear_axle_pose),binding.target_map)
        try:
            profile=b.sites.shoulders.bounded_lateral_goal_profile('SH-'+c.lanelet_id,self.goal_profile['margin_from_boundary'],self.goal_profile['max_lateral_offset'])
            compatibility=dict(state='PASS_NECESSARY_WIDTH_ONLY',profile=profile)
        except ValueError as error:compatibility=dict(state='FAIL_CONFIGURED_PROFILE_WIDTH',reason=str(error))
        return dict(osm_footprint='PASS'if osm else'FAIL',native_footprint='PASS'if native else'FAIL',
                    adjacent_roads=list(road),entry_connection=shared,rear_axle_goal=c.rear_axle_pose,
                    actor_origin_map=actor_origin(c.rear_axle_pose),distance_to_request_3d_m=distance,
                    distance_reference='REQUEST_POINT_NOT_UNSPAWNED_NPC',goal_yaw=t,
                    native_entry='NOT_TESTED_NATIVE_ROUTE_AND_PATH_REQUIRED',
                    native_parking='NOT_TESTED_NATIVE_ROUTE_AND_PATH_REQUIRED',
                    native_exit='NOT_TESTED_NEW_START_PLANNER_PATH_REQUIRED',
                    obstacles='NOT_TESTED_CURRENT_CANDIDATE_PATH_AND_SCENE_REQUIRED',
                    permission=row['legal_permission'],configured_goal_profile=compatibility,live_parameters='NOT_TESTED',execution_authorized=False)

    def preview(self,binding,*,token,source_route_uuid,stamp,lease,context,departure=None):
        facts=self.facts(binding)
        maximum=self.settings.max_board_distance_m if binding.kind=='PICKUP'else self.settings.max_dropoff_distance_m
        if facts['osm_footprint']!='PASS'or facts['native_footprint']!='PASS'or facts['distance_to_request_3d_m']>maximum:
            raise RuntimeError('CANDIDATE_GEOMETRY_OR_3D_PROXIMITY_FAILED')
        uuid.UUID(token)
        if not source_route_uuid:raise RuntimeError('SOURCE_ROUTE_UUID_REQUIRED')
        if binding.kind not in ('PICKUP','DROPOFF'):raise ValueError('PICKUP_OR_DROPOFF_REQUIRED')
        if departure is not None:
            if binding.kind!='DROPOFF'or departure.kind!='PICKUP'or departure.scope!=binding.scope:
                raise RuntimeError('PULL_OUT_PICKUP_DROPOFF_SCOPE_REQUIRED')
            self.facts(departure)
        pose=goal_pose(binding);fingerprint=native_goal_fingerprint(pose);s=binding.scope
        route_intent=RouteWriteIntent(s.session_id,s.epoch,'passenger',s.mission_id,s.request_generation,token,source_route_uuid,fingerprint,s.map_sha256,s.vehicle_sha256)
        manoeuvre='PULL_OUT_TO_DROPOFF'if departure else'PULL_OVER'
        intent=NativeManoeuvreIntent(binding,manoeuvre,token,source_route_uuid,fingerprint,departure)
        # Goal Planner needs modification permission. Any relocated goal must
        # pass SAME shoulder/actor-distance/body checks before becoming proof.
        request=native_route_preview(route_intent,pose,stamp,allow_modification=binding.candidate.stop_strategy=='SHOULDER_STOP')
        from autoware_adapi_v1_msgs.srv import ClearRoute
        return dict(intent=intent,native_request=request,clear_request_preview=ClearRoute.Request(),
                    transition_requirements=('NORMAL_COORDINATOR_HOLD','REVOKE_B_AND_VERIFY_SHARED_PASSENGER_LEASE',
                                             'CLEAR_ONLY_IF_NATIVE_ROUTING_STATE_REQUIRES_WITH_ACK',
                                             'SET_REQUEST_ACK_MATCHED_UUID_AND_CURRENT_PATH',
                                             'EXISTING_GUI_ADMISSION_ONLY','DROPOFF_COMPLETE_KEEP_HOLD_NO_RESUME_B'),
                    route_contract=evaluate_route_contract(route_intent,lease,context),
                    facts=facts,source_goal_policy='SUSPEND_B_PICKUP_C_DROPOFF_D_HOLD_NO_RESUME_B',
                    stop_completion='EXISTING_SHOULDER_COMPLETION_REQUIRED',
                    route_sent=False,drive_sent=False,execution_authorized=False)

    def validate_observation(self,intent,observation):
        """Validate an acknowledged candidate-specific current Native Path.

        Path has no UUID: acknowledgement+UUID+post-response reception/timing+
        goal endpoint are all necessary. Still NOT Drive admission.
        """
        from rosidl_runtime_py.convert import message_to_ordereddict
        o=observation;b=intent.binding;facts=self.facts(b)
        if intent.manoeuvre not in ('PULL_OVER','PULL_OUT_TO_DROPOFF'):raise RuntimeError('INVALID_NATIVE_MANOEUVRE')
        if intent.manoeuvre=='PULL_OUT_TO_DROPOFF' and (b.kind!='DROPOFF' or intent.departure is None or intent.departure.kind!='PICKUP' or intent.departure.scope!=b.scope):
            raise RuntimeError('PULL_OUT_PICKUP_DROPOFF_SCOPE_REQUIRED')
        if o.binding!=b or o.request_token!=intent.token or o.response_success is not True:
            raise RuntimeError('ACK_OR_CANDIDATE_SCOPE_MISMATCH')
        expected=uuid.UUID(intent.token).hex
        with self.bindings.authority.locked(b.scope,expected,hold=False):pass
        if o.route_uuid!=expected or _route_uuid(o.route)!=expected:raise RuntimeError('CURRENT_ACCEPTED_ROUTE_UUID_REQUIRED')
        now=self.clock()
        times=(o.route_received_at,o.path_received_at,o.objects_received_at,o.current_pose_received_at)
        if not all(math.isfinite(v) and 0<=now-v<1. for v in times):raise RuntimeError('NATIVE_INPUT_STALE')
        if not (o.requested_at<=o.response_at<=now and o.requested_at<=o.route_received_at<=now and o.path_received_at>=max(o.response_at,o.route_received_at)):
            raise RuntimeError('RESPONSE_ROUTE_PATH_ORDER_UNCONFIRMED')
        if o.current_pose_frame!='map' or any(m.header.frame_id!='map'for m in (o.route,o.path,o.objects)):raise RuntimeError('MAP_FRAME_REQUIRED')
        if not all(math.isfinite(v)for v in (o.sim_time,o.request_sim_time))or o.request_sim_time>o.sim_time:
            raise RuntimeError('SIMULATION_TIME_INVALID')
        if not (o.request_sim_time<=_stamp(o.route)<=o.sim_time and o.request_sim_time<=_stamp(o.path)<=o.sim_time and 0<=o.sim_time-_stamp(o.path)<.5 and 0<=o.sim_time-_stamp(o.objects)<1.):
            raise RuntimeError('NATIVE_SIM_TIME_UNCONFIRMED')
        if not o.path.points:raise RuntimeError('EMPTY_NATIVE_PATH')
        if native_goal_fingerprint(goal_pose(b))!=intent.goal_fingerprint:raise RuntimeError('REQUEST_GOAL_CHANGED')
        maximum=self.settings.max_board_distance_m if b.kind=='PICKUP'else self.settings.max_dropoff_distance_m
        accepted=o.route.goal_pose
        native_goal_fingerprint(message_to_ordereddict(accepted))
        p=(accepted.position.x,accepted.position.y,accepted.position.z,yaw(accepted))
        x,y,z,t=p
        native=self.bindings.sites.Polygon(b.candidate.polygon)if b.candidate.stop_strategy=='RIGHTMOST_LANE_STOP'else self.bindings.sites.native[b.candidate.lanelet_id]
        if (not contained(footprint(x,y,t),list(b.candidate.polygon),True) or
            not native.contains(self.bindings.sites.Polygon(footprint(x,y,t))) or
            math.dist(actor_origin(p),b.target_map)>maximum):raise RuntimeError('MODIFIED_GOAL_BODY_OR_PROXIMITY_FAILED')
        requested=b.candidate.rear_axle_pose
        # Keep the existing .2rad direction check from ShoulderMap placements.
        if abs((t-requested[3]+math.pi)%(2*math.pi)-math.pi)>.2:raise RuntimeError('NATIVE_GOAL_DIRECTION_CHANGED')
        endpoint=_pose(o.path.points[-1].point.pose)
        association=shoulder_route_goal_evidence((requested[0],requested[1],requested[3]),_pose(accepted))
        terminal=None
        if intent.manoeuvre=='PULL_OUT_TO_DROPOFF':
            if intent.departure is None or not self.departure_body_matches(intent.departure,o.current_pose):
                raise RuntimeError('PULL_OUT_ACTUAL_BODY_NOT_IN_PICKUP_SHOULDER')
            # Existing weather reusable validate_path is tied to a different
            # shoulder. Never feed this candidate to it or reverse a path.
            if self.pull_out_validator is None:
                return dict(facts,native_exit='NOT_TESTED_SHARED_PULL_OUT_VALIDATOR_REQUIRED',execution_authorized=False)
            proof=self.pull_out_validator(intent,o)
            if (not isinstance(proof,PullOutGeometryEvidence) or proof.intent!=intent or
                proof.route_uuid!=expected or proof.path_sha256!=path_fingerprint(o.path) or
                not proof.source or proof.geometry.get('native_and_map_pass') is not True or len(proof.samples)<2):
                raise RuntimeError('PULL_OUT_CURRENT_NATIVE_GEOMETRY_UNCONFIRMED')
            geometry,samples=proof.geometry,proof.samples
        else:
            terminal=shoulder_path_goal_evidence(_pose(accepted),endpoint)
            if b.candidate.stop_strategy=='RIGHTMOST_LANE_STOP':
                from pull_over.native_swept_validation import validate_current_path
                detector=self.bindings.rightmost_detector
                if not detector.arrived(_pose(o.current_pose),int(b.candidate.lanelet_id)):
                    if o.planner_inputs is None:raise RuntimeError('RIGHTMOST_CURRENT_RTC_INPUT_REQUIRED')
                    from front_vehicle_response.live_inputs import planner_evidence
                    ok,reason=planner_evidence(o.planner_inputs,now=now,ros_now=o.sim_time,after=o.requested_at,side='right',
                        target_lane=int(b.candidate.lanelet_id),ego_xy=_pose(o.current_pose)[:2],require_rtc_execution=True)
                    if not ok:raise RuntimeError(reason)
                geometry,samples=validate_current_path(o.path,o.current_pose,self.bindings.map_path)
            elif self.operational_weather_guard:
                from pull_over.native_swept_validation import validate_current_path
                geometry,samples=validate_current_path(o.path,o.current_pose,self.bindings.map_path)
            else:geometry,samples=validate_native_path(o.path,o.current_pose,self.bindings.map_path,'SH-'+b.candidate.lanelet_id)
        scene=message_to_ordereddict(o.objects);clear,details=scene_clear(scene,[(x,y)for x,y,t in samples])
        if not clear:
            clear,details=swept_scene_clear(scene,samples,_pose(o.current_pose),[v['object_radius_m']for v in details])
        with self.bindings.authority.locked(b.scope,expected,hold=False):pass
        return dict(facts,native_entry='PASS_CURRENT_NATIVE_PATH'if intent.manoeuvre=='PULL_OVER'else facts['native_entry'],
                    native_parking='PASS_CURRENT_NATIVE_PATH'if intent.manoeuvre=='PULL_OVER'else facts['native_parking'],
                    native_exit='PASS_CURRENT_NATIVE_PATH'if intent.manoeuvre=='PULL_OUT_TO_DROPOFF'else facts['native_exit'],
                    obstacles='PASS'if clear else'FAIL',geometry=geometry,goal_association=association,
                    terminal_association=terminal,scene_details=details,route_uuid=expected,
                    request_token=intent.token,path_has_route_uuid=False,execution_authorized=False)
