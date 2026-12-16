"""Bounded CARLA pickup-APPROACH authorization, never boarding permission.

Reuses current Native geometry and established short trial segment. Unknown
legal boarding permission remains unknown. No NPC, route or mode client here.
"""
import hashlib,json,math,time
from pathlib import Path
import yaml
from .virtual_meeting_point_selection import SafetyCheck,actor_origin

class PickupApproachScope:
    def __init__(self,root):
        self.root=Path(root);self.config=yaml.safe_load((self.root/'config/passenger_pickup_approach.yaml').read_text())['passenger_pickup_approach']
        c=self.config
        if c['enabled']is not True or c['allow_boarding']is not False or c['allow_dropoff']is not False:raise RuntimeError('PICKUP_APPROACH_SCOPE_ONLY')
        if c['maximum_speed_mps']!=1. or c['maximum_request_distance_m']!=50.:raise RuntimeError('REVALIDATE_PICKUP_TRIAL_LIMITS')
    def check(self,binding,*,world_name=None,ego_model=None):
        c=self.config;s=binding.scope;candidate=binding.candidate
        if binding.kind!='PICKUP':raise RuntimeError('PICKUP_ONLY_NO_DROPOFF')
        if s.map_sha256!=c['map_sha256']or s.vehicle_sha256!=c['vehicle_sha256']:raise RuntimeError('PICKUP_TRIAL_MAP_OR_VEHICLE_CHANGED')
        allowed=c['shoulder_lanelet']if candidate.stop_strategy=='SHOULDER_STOP'else c['rightmost_road_lanelet']
        if candidate.lanelet_id!=allowed:raise RuntimeError('OUTSIDE_VALIDATED_PICKUP_DEMO_SEGMENT')
        if math.dist(actor_origin(candidate.rear_axle_pose),binding.target_map)>50.:raise RuntimeError('PICKUP_TRIAL_BEYOND_50M')
        if world_name is not None and not world_name.endswith(('/Town03','/Town03_Opt')):raise RuntimeError('PICKUP_TRIAL_WORLD_CHANGED')
        if ego_model is not None and ego_model!='vehicle.ford.crown':raise RuntimeError('PICKUP_TRIAL_EGO_CHANGED')
        return SafetyCheck(binding,'NOT_APPLICABLE','NO_BOARDING_PICKUP_APPROACH_ONLY','EXPLICIT_CONTROLLED_CARLA_APPROACH_SCOPE')


def current_context(directory,state=None):
    """Actual accepted passenger Route context; normal Goal B stays intact."""
    from drive_stop_coordinator import Coordinator
    root=Path(directory);s=state if state is not None else Coordinator(root).snapshot();m=s.get('passenger_mission',{})
    if m.get('flow')!='PICKUP_APPROACH_ONLY'or m.get('phase')in (None,'CANCELLED','COMPLETED'):return None
    p=json.loads((root/'passenger-pickup-route.json').read_text())
    lease=s.get('route_ownership',{}).get('lease')or{}
    if (m.get('mission_id')!=p['mission_id']or m.get('request_id')!=p['request_id']or m.get('epoch')!=s['epoch']or p['epoch']!=s['epoch']or m.get('route_uuid')!=p['route_uuid']or lease.get('family')!='passenger'or lease.get('phase')!='ACTIVE'or lease.get('mission_id')!=m['mission_id']or s.get('route_ownership',{}).get('pending')):raise RuntimeError('PICKUP_ROUTE_CONTEXT_STALE')
    return p


def register_new_session(log_dir,map_path):
    """Explicit feature registration; never changes confirmation or manifest."""
    from drive_stop_coordinator import Coordinator
    root=Path(log_dir);co=Coordinator(root);scope=PickupApproachScope(Path(__file__).resolve().parents[2]);c=scope.config
    if hashlib.sha256(Path(map_path).read_bytes()).hexdigest()!=c['map_sha256']:raise RuntimeError('DEMO_MAP_MISMATCH')
    with co.locked()as s:
        if s.get('passenger_mission')or s.get('route_ownership')or s.get('pending'):raise RuntimeError('NEW_UNUSED_PASSENGER_SESSION_REQUIRED')
        p=root/'route-ownership-config.json'
        value=dict(schema_version=1,enabled=True,session_id=root.name,map_sha256=c['map_sha256'],vehicle_sha256=c['vehicle_sha256'])
        if p.exists():
            if json.loads(p.read_text())!=value:raise RuntimeError('EXISTING_ROUTE_CONFIG_DIFFERS')
        else:
            with p.open('x')as f:json.dump(value,f,indent=2)
    print(json.dumps(dict(event='passenger_pickup_approach_registered',session=root.name,enabled=True,call_required=True,npc_enabled=False,boarding_enabled=False,dropoff_enabled=False)),flush=True)


def validate_trial_context(log_dir,route,world,ego):
    from drive_stop_coordinator import Coordinator
    from .native_manoeuvre import goal_pose
    from .virtual_service import VirtualScope
    from .virtual_meeting_point_selection import VirtualCandidate,CandidateBinding
    root=Path(log_dir);co=Coordinator(root);state=co.snapshot();p=current_context(root,state)
    if p is None:raise RuntimeError('CURRENT_PICKUP_ROUTE_REQUIRED')
    if bytes(route.uuid.uuid).hex()!=p['route_uuid']:raise RuntimeError('ACTUAL_PICKUP_ROUTE_CHANGED')
    if math.dist((route.goal_pose.position.x,route.goal_pose.position.y,route.goal_pose.position.z),tuple(p['selected_goal'][k]for k in ('x','y','z')))>.01:raise RuntimeError('ACTUAL_PICKUP_GOAL_CHANGED')
    scope=VirtualScope(**p['scope']);candidate=VirtualCandidate(**{**p['candidate'],'rear_axle_pose':tuple(p['candidate']['rear_axle_pose']),'polygon':tuple(tuple(v)for v in p['candidate']['polygon'])})
    gate=PickupApproachScope(Path(__file__).resolve().parents[2]);gate.check(CandidateBinding(scope,'PICKUP',candidate,tuple(p['pickup_map'])),world_name=world.get_map().name,ego_model=ego.type_id)
    map_path='/home/aw/autoware_map/Town03/lanelet2_map.osm'
    if hashlib.sha256(Path(map_path).read_bytes()).hexdigest()!=scope.map_sha256:raise RuntimeError('PICKUP_MAP_FILE_CHANGED')
    if ego.id!=p['ego_id']or world.id!=scope.world_id:raise RuntimeError('PICKUP_WORLD_OR_EGO_CHANGED')
    return dict(scope='CONTROLLED_PICKUP_APPROACH_NO_BOARDING',boarding_permission='UNKNOWN_NOT_USED',route_uuid=p['route_uuid'],map_sha256=scope.map_sha256)


def ego_after_start_apply(world,ego,frame,*,allow_rebind):
    """Reuse the existing Start Apply actor replacement ONLY before a Call.

    A changed world or active mission actor replacement is never adopted.
    """
    if frame['world_id']!=world.id:raise RuntimeError('PICKUP_WORLD_CHANGED')
    if frame['ego_id']==ego.id:return ego
    if not allow_rebind:raise RuntimeError('ACTIVE_PICKUP_EGO_CHANGED')
    current=world.get_actor(frame['ego_id'])
    if current is None or current.type_id!='vehicle.ford.crown':raise RuntimeError('NEW_START_EGO_UNCONFIRMED')
    return current
