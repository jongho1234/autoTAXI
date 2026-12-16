"""Stationary-NPC shoulder selection: no walking/NavMesh/door dependency."""
from dataclasses import dataclass,asdict
import hashlib
import math
import threading
import time

from pull_over.geometry import footprint,contained
from pull_over.automatic_selection import pose_tuple,polygon_bounds_distance
from .virtual_service import VirtualSettings,VirtualScope,xyz


REQUIRED = ('native_entry','native_parking','native_exit','obstacle_clearance','boarding_permission','native_footprint')


def actor_origin(pose):
    x,y,z,yaw=pose
    if not all(math.isfinite(v)for v in pose):raise ValueError('FINITE_REAR_AXLE_POSE_REQUIRED')
    return (x+1.14294*math.cos(yaw),y+1.14294*math.sin(yaw),z)


@dataclass(frozen=True)
class VirtualCandidate:
    key: str
    lanelet_id: str
    rear_axle_pose: tuple
    polygon: tuple
    map_sha256: str
    vehicle_sha256: str
    stop_strategy: str = 'SHOULDER_STOP'


@dataclass(frozen=True)
class CandidateBinding:
    scope: VirtualScope
    kind: str
    candidate: VirtualCandidate
    target_map: tuple


@dataclass(frozen=True)
class SafetyCheck:
    binding: CandidateBinding
    state: str  # PASS/FAIL/UNCONFIRMED
    reason: str
    source: str


@dataclass(frozen=True)
class VirtualStopPlan:
    scope: VirtualScope
    kind: str
    candidate: VirtualCandidate
    target_map: tuple
    distance_m: float
    checks: tuple

    @property
    def key(self):return self.candidate.key
    def validate(self,settings,*,phase='complete'):
        if self.kind not in ('PICKUP','DROPOFF'):raise ValueError('INVALID_VIRTUAL_LEG')
        if (self.candidate.map_sha256,self.candidate.vehicle_sha256)!=(self.scope.map_sha256,self.scope.vehicle_sha256):raise ValueError('PLAN_MAP_OR_VEHICLE_CHANGED')
        if self.candidate.stop_strategy not in ('SHOULDER_STOP','RIGHTMOST_LANE_STOP'):raise ValueError('INVALID_STOP_STRATEGY')
        binding=CandidateBinding(self.scope,self.kind,self.candidate,self.target_map)
        checks=dict(self.checks)
        if set(checks)!=set(REQUIRED):raise ValueError('ALL_NATIVE_AND_PERMISSION_GATES_REQUIRED')
        if phase not in ('complete','pickup_entry','pickup_approach'):raise ValueError('INVALID_NATIVE_VALIDATION_PHASE')
        for name,c in checks.items():
            deferred=(phase in ('pickup_entry','pickup_approach')and self.kind=='PICKUP'and name=='native_exit'and isinstance(c,SafetyCheck)
                      and c.state=='DEFERRED'and c.reason=='NATIVE_EXIT_REQUIRED_BEFORE_DEPARTURE')
            no_boarding=(phase=='pickup_approach'and self.kind=='PICKUP'and name=='boarding_permission'and isinstance(c,SafetyCheck)and c.state=='NOT_APPLICABLE'and c.reason=='NO_BOARDING_PICKUP_APPROACH_ONLY'and c.source=='EXPLICIT_CONTROLLED_CARLA_APPROACH_SCOPE')
            if not isinstance(c,SafetyCheck)or c.binding!=binding or (c.state!='PASS'and not deferred and not no_boarding)or not c.reason or not c.source:
                raise ValueError('UNCONFIRMED_PLAN_GATE')
        x,y,z,yaw=self.candidate.rear_axle_pose
        if not contained(footprint(x,y,yaw),list(self.candidate.polygon)):raise ValueError('PADDED_BODY_OUTSIDE_SHOULDER')
        actual=math.dist(actor_origin(self.candidate.rear_axle_pose),xyz(self.target_map))
        maximum=settings.max_board_distance_m if self.kind=='PICKUP'else settings.max_dropoff_distance_m
        if not math.isfinite(self.distance_m)or abs(actual-self.distance_m)>1e-8 or actual>maximum:raise ValueError('VIRTUAL_PROXIMITY_EXCEEDED_OR_INVALID')


@dataclass(frozen=True)
class RouteAcceptance:
    scope: VirtualScope
    kind: str
    candidate_key: str
    route_uuid: str
    source: str  # receipt from real accepted native Route, never a send attempt
    request_token: str = ''


@dataclass(frozen=True)
class VirtualSelection:
    state: str
    selected: VirtualStopPlan | None
    candidates: tuple
    complete: bool
    reason: str
    def as_dict(self):
        return dict(state=self.state,selected=asdict(self.selected)if self.selected else None,
                    candidates=self.candidates,search_complete=self.complete,reason=self.reason,execution_authorized=False)


class StationaryShoulderCatalog:
    def __init__(self,automatic_selector,sites):
        self.inventory=automatic_selector.map;self.sites=sites;self.stats={}
        if (self.inventory.sha256,self.inventory.vehicle_sha256)!=(sites.shoulders.sha256,sites.shoulders.vehicle_sha256):raise ValueError('SHOULDER_CONTEXT_MISMATCH')
    def options(self,lid,target,cancel,deadline):
        return self.inventory.goal_options('SH-'+lid,None,approach_m=10.)+self.inventory.placement_options('SH-'+lid)

    def candidates(self,target,maximum,scope,cancel,deadline):
        if (self.inventory.sha256,self.inventory.vehicle_sha256)!=(scope.map_sha256,scope.vehicle_sha256):raise ValueError('CURRENT_MAP_VEHICLE_REQUIRED')
        self.stats=dict(shoulders=0,bounds_excluded=0,positions=0,errors=[])
        for lid,row in self.inventory.rows.items():
            if cancel.is_set()or time.monotonic()>=deadline:return
            self.stats['shoulders']+=1
            # Lower bound only: the actor origin lies inside a fully contained
            # body, so a polygon farther than the cap cannot have a valid goal.
            if polygon_bounds_distance(target,row['polygon'])>maximum:
                self.stats['bounds_excluded']+=1;continue
            try:options=self.options(lid,target,cancel,deadline)
            except (ValueError,KeyError)as error:self.stats['errors'].append(dict(lanelet_id=lid,reason=str(error)));continue
            seen=set()
            for f in options:
                x,y,yaw=pose_tuple(f['goal_pose']);p=(x,y,f['goal_pose']['position']['z'],yaw)
                if p in seen:continue
                seen.add(p)
                if math.dist(actor_origin(p),target)>maximum:continue
                self.stats['positions']+=1
                yield VirtualCandidate(f'{lid}:{len(seen)}',lid,p,tuple(row['polygon']),self.inventory.sha256,self.inventory.vehicle_sha256)
    def native_footprint(self,binding,cancel,deadline):
        c=binding.candidate;x,y,z,yaw=c.rear_axle_pose
        poly=self.sites.native.get(c.lanelet_id);body=footprint(x,y,yaw)
        valid=(poly is not None and poly.is_valid and poly.contains(self.sites.Polygon(body))and contained(body,list(c.polygon)))
        return SafetyCheck(binding,'PASS'if valid else'FAIL','NATIVE_PADDED_BODY_INSIDE'if valid else'NATIVE_BODY_OUTSIDE','existing_ShoulderMap_and_Native_Lanelet2')


@dataclass(frozen=True)
class NativeStopProof:
    scope: VirtualScope
    frame: int
    lanelet_id: str
    rear_axle_pose: tuple
    source: str
    stop_strategy: str = 'SHOULDER_STOP'


class NativeShoulderStopChecker:
    def __init__(self,sites,*,body_margin=.15):
        self.sites=sites;self.body_margin=body_margin
    def __call__(self,scope,plan,observation):
        m=self.sites.shoulders
        if (m.sha256,m.vehicle_sha256)!=(scope.map_sha256,scope.vehicle_sha256):raise RuntimeError('STOP_MAP_OR_MODEL_CHANGED')
        if hashlib.sha256(m.path.read_bytes()).hexdigest()!=m.sha256:raise RuntimeError('STOP_MAP_FILE_CHANGED')
        x,y,z,yaw=observation.rear_axle_pose
        if self.body_margin is None:
            source='current_map_and_confirmed_arrival_stop'
        else:
            if plan.candidate.lanelet_id not in self.sites._containing((x,y,yaw),margin=self.body_margin):
                body='PADDED_BODY' if self.body_margin else 'BODY'
                raise RuntimeError(f'ACTUAL_{body}_OUTSIDE_NATIVE_SHOULDER')
            source='current_Native_Lanelet2_and_ShoulderMap_margin015' if self.body_margin else 'current_Native_Lanelet2_and_ShoulderMap_vehicle_body'
        return NativeStopProof(scope,observation.frame,plan.candidate.lanelet_id,observation.rear_axle_pose,source)


class VirtualMeetingPointSelector:
    def __init__(self,*,settings=None,catalog=None,checks=None,current_scope=None,clock=time.monotonic):
        self.settings=settings or VirtualSettings();self.catalog=catalog;self.checks=checks or {};self.current_scope=current_scope;self.clock=clock
    def select(self,target_map,scope,*,kind='PICKUP',cancelled=None,timeout_s=30.):
        if not self.settings.enabled:return VirtualSelection('DISABLED',None,(),False,'VIRTUAL_PASSENGER_DEFAULT_OFF')
        rows=[];valid=[];cancel=cancelled or threading.Event()
        if not isinstance(timeout_s,(int,float))or not math.isfinite(timeout_s)or timeout_s<0:return VirtualSelection('DEFER_PASSENGER_REQUEST',None,(),False,'INVALID_SEARCH_TIMEOUT')
        deadline=self.clock()+timeout_s
        def alive():
            if cancel.is_set():raise RuntimeError('SEARCH_CANCELLED')
            if self.clock()>=deadline:raise RuntimeError('SEARCH_TIMEOUT')
            if self.current_scope and self.current_scope()!=scope:raise RuntimeError('REQUEST_SUPERSEDED')
        try:
            if kind not in ('PICKUP','DROPOFF'):raise ValueError('INVALID_VIRTUAL_LEG')
            target=xyz(target_map);maximum=self.settings.max_board_distance_m if kind=='PICKUP'else self.settings.max_dropoff_distance_m
            if self.catalog is None:raise RuntimeError('SHOULDER_CATALOG_UNAVAILABLE')
            alive()
            for c in self.catalog.candidates(target,maximum,scope,cancel,deadline):
                alive();binding=CandidateBinding(scope,kind,c,target);distance=math.dist(actor_origin(c.rear_axle_pose),target)
                row=dict(candidate_key=c.key,lanelet_id=c.lanelet_id,stop_goal=list(c.rear_axle_pose),distance_m=distance,checks={},excluded=[],unconfirmed=[],execution_authorized=False)
                rows.append(row)
                if (c.map_sha256,c.vehicle_sha256)!=(scope.map_sha256,scope.vehicle_sha256):row['excluded'].append('MAP_OR_VEHICLE_CHANGED');continue
                x,y,z,yaw=c.rear_axle_pose
                if distance>maximum:row['excluded'].append('NPC_TO_ACTOR_ORIGIN_DISTANCE_EXCEEDED');continue
                if not contained(footprint(x,y,yaw),list(c.polygon)):row['excluded'].append('PADDED_BODY_OUTSIDE_SHOULDER');continue
                proofs=[]
                for name in REQUIRED:
                    alive();provider=self.checks.get(name)
                    try:
                        check=provider(binding,cancel,deadline)if provider else SafetyCheck(binding,'UNCONFIRMED',name.upper()+'_PROVIDER_UNAVAILABLE','MISSING_PROVIDER')
                        if not isinstance(check,SafetyCheck)or check.binding!=binding or check.state not in ('PASS','FAIL','UNCONFIRMED')or not check.source or not check.reason:raise ValueError('INVALID_OR_STALE_CHECK')
                    except Exception as error:check=SafetyCheck(binding,'UNCONFIRMED',str(error),'PROVIDER_ERROR')
                    alive();proofs.append((name,check));row['checks'][name]=dict(state=check.state,reason=check.reason,source=check.source)
                    if check.state=='FAIL':row['excluded'].append(name+':'+check.reason)
                    if check.state=='UNCONFIRMED':row['unconfirmed'].append(name+':'+check.reason)
                if not row['excluded']and not row['unconfirmed']:
                    plan=VirtualStopPlan(scope,kind,c,target,distance,tuple(proofs));plan.validate(self.settings);valid.append(plan)
            alive()
            selected=min(valid,key=lambda p:(p.distance_m,p.key))if valid else None
            return VirtualSelection('SELECTED_PENDING_RUNTIME_CHECKS'if selected else'DEFER_PASSENGER_REQUEST',selected,tuple(rows),True,
              'ALL_MANDATORY_VEHICLE_GATES_PASSED'if selected else'NO_VERIFIED_NEARBY_SHOULDER')
        except Exception as error:return VirtualSelection('DEFER_PASSENGER_REQUEST',None,tuple(rows),False,str(error))
