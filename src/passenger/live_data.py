"""Passive bindings for existing stationary passenger policy and stop validators.

No vehicle/route/NPC mutation methods. Missing owner/actors/path never approve.
"""
from collections import deque
from contextlib import contextmanager
import copy
from dataclasses import asdict,replace
import hashlib,json,math,time,threading
from pathlib import Path
from .virtual_service import VirtualScope,StopObservation,CoordinatorPassengerAuthority
from .virtual_carla_npc import CarlaStationaryNpcBackend
from .stop_completion import CompletionInput,ExistingShoulderCompletion
from .virtual_meeting_point_selection import (StationaryShoulderCatalog,NativeShoulderStopChecker,
    CandidateBinding,VirtualStopPlan,actor_origin)
from .meeting_point_selection import NativeConnectivityProbe
from .targeted_shoulder_catalog import PassengerTargetedShoulderCatalog
from pull_over.automatic_selection import AutomaticShoulderSelector,polygon_bounds_distance,pose_tuple
from pull_over.live_validation import yaw,validate_native_path
from pull_over.weather_execution import scene_clear


def stamp(msg):return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9


def route_id(msg):
    values=[int(v) for v in msg.uuid.uuid]
    return bytes(values).hex() if values and any(values) and msg.segments else None


class ReentrantCoordinatorView:
    """Reuse one held read scope within the SAME thread; original lock outside.

    No journal writes. The authority and completion probe must share this view.
    Nested checks still execute the original authority conditions on the state
    protected by the outer process lock. Other threads/processes still lock.
    """
    def __init__(self,coordinator):
        self._co=coordinator;self.directory=coordinator.directory;self._local=threading.local()
    @contextmanager
    def locked(self):
        state=getattr(self._local,'state',None)
        if state is not None:
            yield state;return
        with self._co.locked() as state:
            self._local.state=state
            try:yield state
            finally:del self._local.state
    def snapshot(self):
        with self.locked() as state:return copy.deepcopy(state)
    def write(self,*args):raise RuntimeError('READ_ONLY_COORDINATOR_VIEW')


class TimedInputs:
    def __init__(self):self.lock=threading.RLock();self.rows={};self.counts={}
    def put(self,key,message,now=None):
        with self.lock:
            self.rows.setdefault(key,deque(maxlen=100)).append((message,time.monotonic() if now is None else now))
            self.counts[key]=self.counts.get(key,0)+1
    def latest(self,key):
        with self.lock:return self.rows[key][-1] if self.rows.get(key) else None
    def preceding(self,key,sim,age=.3):
        with self.lock:
            choices=[row for row in self.rows.get(key,()) if 0<=sim-stamp(row[0])<age]
            return max(choices,key=lambda row:stamp(row[0])) if choices else None


class ReadOnlyActor:
    def __init__(self,actor,snapshot):self._actor=actor;self._snapshot=snapshot
    def __getattr__(self,key):
        if key in ('id','type_id','attributes','bounding_box','is_alive'):return getattr(self._actor,key)
        if key in ('get_transform','get_velocity','get_acceleration'):
            row=self._snapshot.find(self._actor.id)
            if row is None:raise RuntimeError('ACTOR_NOT_IN_FROZEN_SNAPSHOT')
            return getattr(row,key)
        if key=='get_control':return self._actor.get_control
        raise RuntimeError('READ_ONLY_ACTOR_OPERATION_DENIED: '+key)


class ReadOnlyWorld:
    def __init__(self,world,snapshot):self._world=world;self._snapshot=snapshot;self.id=world.id
    def get_snapshot(self):return self._snapshot
    def get_actor(self,ident):
        actor=self._world.get_actor(ident)
        return ReadOnlyActor(actor,self._snapshot) if actor else None
    def __getattr__(self,key):
        if key in ('ground_projection','cast_ray','get_map','get_blueprint_library'):return getattr(self._world,key)
        raise RuntimeError('READ_ONLY_WORLD_OPERATION_DENIED: '+key)


class OwnedNpcSnapshotReader:
    # Reuse the existing backend's ownership and presence checks. Expose ONLY
    # its two read methods, never instantiate the actuator backend.
    _current_world=CarlaStationaryNpcBackend._current_world
    sample_owned=CarlaStationaryNpcBackend.sample_owned
    def __init__(self,world,current_world_id,records):
        self.world=world;self.current_world_id=current_world_id;self.owned=records;self.removed={}


def sample_registered_npc(registry_path,world,snapshot,scope,current_world_id,*,received_at=None):
    p=Path(registry_path)
    if not p.exists():return dict(state='NO_NPC_REGISTRY',actor_id=None,exists=None,distance_m=None)
    data=json.loads(p.read_text())
    if (data.get('session'),data.get('world'),data.get('ego'))!=(scope.session_id,scope.world_id,scope.ego_id):
        return dict(state='NPC_REGISTRY_CONTEXT_CHANGED',actor_id=None,exists=None,distance_m=None)
    current=data.get('current') or {};ident=current.get('actor_id');key=current.get('request_id')
    if not ident:return dict(state='NO_REGISTERED_CURRENT_NPC',actor_id=None,exists=None,distance_m=None)
    if scope.request_id and key!=scope.request_id:return dict(state='NPC_BELONGS_TO_OTHER_REQUEST',actor_id=ident,exists=None,distance_m=None)
    if data.get('epoch')!=scope.epoch:return dict(state='NPC_REGISTRY_EPOCH_CHANGED',actor_id=ident,exists=None,distance_m=None)
    reader=OwnedNpcSnapshotReader(ReadOnlyWorld(world,snapshot),current_world_id,data.get('owned',{}))
    observation=reader.sample_owned(ident,key)
    if received_at is None or not math.isfinite(received_at):raise RuntimeError('SNAPSHOT_RECEIVE_TIME_REQUIRED')
    observation=replace(observation,observed_at=received_at)
    row=asdict(observation)
    if not observation.exists:row['speed_mps']=None
    row.update(state='OWNED_NPC_SNAPSHOT',registry_flow=current.get('flow'),virtual_flow_compatible=current.get('flow')=='STATIONARY_VIRTUAL',distance_m=None)
    return row


def npc_distance(row,ego_origin):
    if row.get('exists') is not True or row.get('position_map') is None:return None
    return math.dist(ego_origin,row['position_map'])


def completion_input(scope,frame,odom,debug,now=None):
    now=time.monotonic() if now is None else now
    if odom is None or debug is None:raise RuntimeError('ODOMETRY_OR_MODE_DEBUG_UNAVAILABLE')
    o,received=odom;d,debug_at=debug
    if any(not 0<=now-t<1 for t in (frame['received_at'],received,debug_at)):
        raise RuntimeError('STOP_INPUT_STALE')
    if o.header.frame_id!='map' or o.child_frame_id not in ('base_link','base_link_rear'):
        raise RuntimeError('ODOMETRY_FRAME_UNCONFIRMED')
    if not frame.get('control_same_frame'):raise RuntimeError('CONTROL_SNAPSHOT_PAIR_UNCONFIRMED')
    mode=frame.get('mode')
    if mode is None:raise RuntimeError('MODE_UNAVAILABLE')
    control=frame['control'];rear=frame['rear_axle_map'];origin=frame['origin_map']
    if not frame.get('route_uuid'):raise RuntimeError('ACTIVE_ROUTE_UUID_UNAVAILABLE')
    observation=StopObservation(scope,frame['frame'],frame['received_at'],frame['route_uuid'],origin,rear,
        frame['speed_mps'],o.twist.twist.linear.x,control['brake'],control['throttle'],
        mode.mode,mode.is_in_transition,False,'LIVE_CARLA_SNAPSHOT_AND_ODOMETRY')
    p=o.pose.pose
    sample=CompletionInput(observation,frame['physical'],frame['received_at'],received,stamp(o),
                           (p.position.x,p.position.y,yaw(p)),d,debug_at)
    return sample


class LivePassengerBindings:
    def __init__(self,map_path,project_root,coordinator):
        from .sites import ShoulderBoardingSites
        self.map_path=Path(map_path);self.root=Path(project_root);self.co=coordinator
        self.sites=ShoulderBoardingSites(self.map_path)
        import yaml
        cfg=yaml.safe_load((self.root/'config/pull_over_selection.yaml').read_text())
        # Catalog is geometry only. Never inherit historical LIVE_VALIDATED as
        # current manoeuvre/permission proof on this map/session.
        automatic=AutomaticShoulderSelector(self.map_path,self.root/cfg['coverage_csv'],
            max_shoulder_route_distance_m=cfg.get('max_shoulder_route_distance_m'))
        self.catalog=PassengerTargetedShoulderCatalog(automatic,self.sites)
        self.graph=NativeConnectivityProbe(self.map_path)
        self.authority=CoordinatorPassengerAuthority(ReentrantCoordinatorView(coordinator))
        self.completion=ExistingShoulderCompletion(map_path=self.map_path,authority=self.authority,
                                                  native_checker=NativeShoulderStopChecker(self.sites))
        from .native_manoeuvre import PassengerNativePreparation
        self.native_preparation=PassengerNativePreparation(self)
    def connect_stop_selection(self,world):
        from .native_geometry import passenger_road_graph
        from .stop_selection import PassengerStopSelection
        from .rightmost_stop import ExistingRightmostCompletion
        from pull_over.rightmost_lane import RightmostLaneDetector
        from pull_over.rightmost_scene import validate_stop_scene
        self.rightmost_detector=RightmostLaneDetector(passenger_road_graph(self.map_path))
        self.rightmost_completion=ExistingRightmostCompletion(detector=self.rightmost_detector,map_path=self.map_path,authority=self.authority)
        def scene(candidate):
            x,y,z,t=candidate.rear_axle_pose
            return validate_stop_scene(world,(x,y,t),z,str(self.map_path))
        return PassengerStopSelection(self,rightmost_detector=self.rightmost_detector,scene_check=scene)

    def scope(self,session,world,ego,request_id,generation):
        state=self.co.snapshot();m=state.get('passenger_mission') or {}
        mission=m.get('mission_id','') if m.get('request_id')==request_id else ''
        return VirtualScope(session,world,ego,mission,request_id,generation,state['epoch'],
                            self.sites.shoulders.sha256,self.sites.shoulders.vehicle_sha256)
    def current_geometry(self,rear):
        return dict(lanelets=self.sites._containing((rear[0],rear[1],rear[3])),
                    scope='CURRENT_NATIVE_FULL_FOOTPRINT_PLUS_015_NOT_HOLD_OR_PARKING_APPROVAL')
    def inventory(self,target,scope,frame,inputs,cancel,maximum=None,kind='PICKUP'):
        if maximum is None:maximum=self.native_preparation.settings.pickup_search_radius_m if kind=='PICKUP'else self.native_preparation.settings.dropoff_search_radius_m
        target=tuple(target);rows=[];plans={};deadline=time.monotonic()+15
        for candidate in self.catalog.candidates(target,maximum,scope,cancel,deadline):
            binding=CandidateBinding(scope,kind,candidate,target)
            foot=self.catalog.native_footprint(binding,cancel,deadline)
            info=self.sites.shoulders.rows[candidate.lanelet_id]
            row=dict(candidate_key=candidate.key,lanelet_id=candidate.lanelet_id,
                     rear_axle_goal=candidate.rear_axle_pose,polygon=candidate.polygon,
                     target_distance_m=math.dist(actor_origin(candidate.rear_axle_pose),target),
                     ego_to_candidate_straight_distance_m=math.dist(frame['origin_map'],actor_origin(candidate.rear_axle_pose)),
                     adjacent_roads=info['adjacent_roads'],native_graph=self.graph(candidate),
                     proposal_sources=self.catalog.source_for(candidate),actor_origin_map=actor_origin(candidate.rear_axle_pose),
                     footprint=asdict(foot)['state'],permission=info['legal_permission'],
                     native_entry='UNCONFIRMED_NO_CANDIDATE_ROUTE_PATH',native_parking='UNCONFIRMED_NO_CANDIDATE_ROUTE_PATH',
                     native_exit='UNCONFIRMED_NEW_PULL_OUT_PATH_REQUIRED',obstacles='UNCONFIRMED_NATIVE_PATH_REQUIRED',
                     execution_authorized=False)
            plan=VirtualStopPlan(scope,kind,candidate,target,row['target_distance_m'],())
            plans[candidate.key]=plan
            # Never inspect an unrelated active Path as this candidate's proof.
            row.update(self.observed_path(binding,frame,inputs))
            rows.append(row)
        nearby=[]
        for lid,row in self.catalog.inventory.rows.items():
            if polygon_bounds_distance(target,row['polygon'])>maximum:continue
            options=self.catalog.inventory.goal_options('SH-'+lid,None,approach_m=10.)+self.catalog.inventory.placement_options('SH-'+lid)
            distances=[]
            for option in options:
                g=option['goal_pose'];x,y,yaw_=pose_tuple(g)
                distances.append(math.dist(actor_origin((x,y,g['position']['z'],yaw_)),target))
            nearby.append(dict(lanelet_id=lid,min_width_m=row['min_width_m'],length_m=row['length_m'],
                               geometry_valid=row['geometry_valid'],existing_placement_count=len(options),
                               nearest_existing_placement_distance_m=min(distances) if distances else None))
        return dict(state='GEOMETRY_INVENTORY_ONLY',nearby_polygon_facts=nearby,target_map=target,target_source='RVIZ_REQUEST_NOT_NPC_ACTOR',
                    scope=asdict(scope),owner_registered=bool(scope.mission_id),
                    stats=self.catalog.stats,sampling=self.catalog.sampling,candidates=rows,execution_candidates=0,
                    execution_authorized=False),plans
    def observed_path(self,binding,frame,inputs):
        route=inputs.latest('route');path=inputs.latest('path');objects=inputs.preceding('objects',frame['sim_time'],1.)
        if not route:return {}
        r=route[0];goal=r.goal_pose;p=binding.candidate.rear_axle_pose
        if math.dist((goal.position.x,goal.position.y,goal.position.z),p[:3])>.25 or abs((yaw(goal)-p[3]+math.pi)%(2*math.pi)-math.pi)>.1:
            return dict(native_path_reason='ACTIVE_ROUTE_GOAL_IS_NOT_THIS_CANDIDATE')
        if not path or not objects:return dict(native_path_reason='NATIVE_PATH_OR_OBJECTS_UNAVAILABLE')
        now=time.monotonic();o=inputs.preceding('odom',frame['sim_time'])
        if not o or any(not 0<=now-at<1 for msg,at in (path,objects,o)) or stamp(path[0])<stamp(r) or not 0<=frame['sim_time']-stamp(path[0])<1:
            return dict(native_path_reason='NATIVE_PATH_SCENE_TIMING_UNCONFIRMED')
        try:
            evidence,samples=validate_native_path(path[0],o[0].pose.pose,self.map_path,'SH-'+binding.candidate.lanelet_id)
            from rosidl_runtime_py.convert import message_to_ordereddict
            clear,details=scene_clear(message_to_ordereddict(objects[0]),[(x,y)for x,y,a in samples])
            return dict(native_entry='PASS_OBSERVED_CURRENT_PATH_NOT_REQUEST_ACK',native_parking='PASS_OBSERVED_CURRENT_PATH_NOT_REQUEST_ACK',
                        obstacles='PASS' if clear else 'FAIL',native_path=evidence,obstacle_details=details,
                        native_path_uuid=route_id(r),native_path_reason='EXISTING_NATIVE_AND_MAP_VALIDATOR')
        except Exception as error:return dict(native_path_reason=str(error))
    def record_completion(self,scope,plan,frame,inputs):
        sample=completion_input(scope,frame,inputs.preceding('odom',frame['sim_time']),inputs.latest('debug'))
        if plan.candidate.stop_strategy=='RIGHTMOST_LANE_STOP':
            return self.rightmost_completion.record(scope,plan,frame['route_uuid'],int(plan.candidate.lanelet_id),sample)
        roads=self.sites.shoulders.rows[plan.candidate.lanelet_id]['adjacent_roads']
        if len(roads)!=1:raise RuntimeError('UNIQUE_VERIFIED_ADJACENT_ROAD_REQUIRED')
        return self.completion.record(scope,plan,frame['route_uuid'],int(roads[0]),sample)
