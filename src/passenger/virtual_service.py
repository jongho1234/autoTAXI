"""Stationary virtual pickup/dropoff policy and independent passenger adapter.

No route/mode/door/walker-motion clients. Only explicitly supplied owned NPC
ports can spawn/remove actors. No production instance is enabled or launched.
"""
from dataclasses import dataclass, asdict
from contextlib import contextmanager
from pathlib import Path
import copy
import math
import threading
import time
import uuid

from .npc import validate_request


@dataclass(frozen=True)
class VirtualSettings:
    enabled: bool = False
    max_board_distance_m: float = 50.
    max_dropoff_distance_m: float = 50.
    distance_reference: str = 'ego_actor_origin_3d'
    pickup_search_radius_m: float = 50.
    dropoff_search_radius_m: float = 50.

    def __post_init__(self):
        if not isinstance(self.enabled,bool):raise ValueError('BOOLEAN_ENABLE_REQUIRED')
        for v in (self.max_board_distance_m,self.max_dropoff_distance_m,self.pickup_search_radius_m,self.dropoff_search_radius_m):
            if isinstance(v,bool)or not isinstance(v,(int,float))or not math.isfinite(v)or v<=0:
                raise ValueError('POSITIVE_VIRTUAL_DISTANCE_REQUIRED')
        if self.distance_reference!='ego_actor_origin_3d':raise ValueError('UNSUPPORTED_DISTANCE_REFERENCE')

    @classmethod
    def load(cls,path):
        import yaml
        data=yaml.safe_load(Path(path).read_text())
        if not isinstance(data,dict)or set(data)!={'virtual_passenger_service'}:raise ValueError('VIRTUAL_SETTINGS_SCHEMA_REQUIRED')
        return cls(**data['virtual_passenger_service'])


@dataclass(frozen=True)
class VirtualScope:
    session_id: str
    world_id: int
    ego_id: int
    mission_id: str
    request_id: str
    request_generation: int
    epoch: int
    map_sha256: str
    vehicle_sha256: str


@dataclass(frozen=True)
class StopObservation:
    scope: VirtualScope
    frame: int
    observed_at: float
    route_uuid: str
    ego_origin_map: tuple
    rear_axle_pose: tuple  # map x,y,z,yaw
    carla_speed_mps: float
    odom_speed_mps: float
    brake: float
    throttle: float
    mode: int
    in_transition: bool
    stable_physical_stop: bool
    source: str


@dataclass(frozen=True)
class NpcObservation:
    actor_id: int
    world_id: int
    frame: int
    observed_at: float
    position_map: tuple | None
    speed_mps: float
    exists: bool
    source: str


def xyz(p):
    if len(p)!=3 or not all(isinstance(v,(int,float))and math.isfinite(v)for v in p):raise ValueError('FINITE_MAP_XYZ_REQUIRED')
    return tuple(float(v)for v in p)


def stop_error(o,scope,route_uuid,now):
    if not isinstance(o,StopObservation)or o.scope!=scope or o.route_uuid!=route_uuid:return 'STOP_CONTEXT_OR_ROUTE_CHANGED'
    if not o.source or o.frame<=0 or not 0<=now-o.observed_at<1.:return 'STOP_OBSERVATION_STALE'
    values=(o.carla_speed_mps,o.odom_speed_mps,o.brake,o.throttle)
    if not all(math.isfinite(v)for v in values):return 'STOP_TELEMETRY_NONFINITE'
    if o.mode!=1 or o.in_transition or o.stable_physical_stop is not True:return 'STABLE_STOP_NOT_CONFIRMED'
    if abs(o.carla_speed_mps)>=.1 or abs(o.odom_speed_mps)>=.1 or o.brake<.5 or abs(o.throttle)>1e-6:return 'BRAKED_PHYSICAL_STOP_REQUIRED'
    origin=xyz(o.ego_origin_map);x,y,z,yaw=o.rear_axle_pose
    if not all(math.isfinite(v)for v in (x,y,z,yaw)):return 'INVALID_REAR_AXLE_POSE'
    # Existing Ford Crown bridge uses the same 1.14294m rear-axle offset.
    delta=(origin[0]-x,origin[1]-y,origin[2]-z)
    # Include pitch through the measured 3D rigid offset. Do not compare a
    # full rear-axle transform with an assumed level-body Z coordinate.
    rho=math.hypot(delta[0],delta[1])
    if (abs(math.sqrt(sum(v*v for v in delta))-1.14294)>1e-4 or
        math.dist(delta[:2],(rho*math.cos(yaw),rho*math.sin(yaw)))>1e-4):
        return 'ACTOR_ORIGIN_REAR_AXLE_FRAME_MISMATCH'
    return None


class CoordinatorPassengerAuthority:
    """Read-only, atomic verification of existing Coordinator ownership.

    No journal write, epoch/confirmed mutation, route claiming or admission.
    A future live mission owner must register its verified passenger mission
    and route UUID. Missing ownership fails closed. Weather is never cleared.
    """
    def __init__(self,coordinator,*,flow='STATIONARY_VIRTUAL'):self.co=coordinator;self.flow=flow

    @contextmanager
    def locked(self,scope,route_uuid=None,*,hold=True,settled=True):
        with self.co.locked()as s:
            m=s.get('passenger_mission',{})
            if s.get('epoch')!=scope.epoch:raise RuntimeError('USER_STOP_OR_EPOCH_CHANGED')
            if (m.get('mission_id'),m.get('request_id'),m.get('epoch'),m.get('request_generation'),m.get('flow'))!=(
                scope.mission_id,scope.request_id,scope.epoch,scope.request_generation,self.flow):
                raise RuntimeError('PASSENGER_ROUTE_OWNERSHIP_UNCONFIRMED')
            if m.get('phase') in ('CANCELLED','COMPLETED'):raise RuntimeError('PASSENGER_MISSION_TERMINAL')
            if s.get('weather_mission',{}).get('phase')not in (None,'COMPLETED','CANCELLED')or s.get('weather_route_pending'):
                raise RuntimeError('WEATHER_HAS_PRIORITY')
            if s.get('drive_inhibit') and s['drive_inhibit'].get('owner')!='passenger':raise RuntimeError('OTHER_HOLD_OWNER')
            if s.get('drive_inhibit') and s['drive_inhibit'].get('mission_id')!=scope.mission_id:raise RuntimeError('OTHER_PASSENGER_HOLD_OWNER')
            if settled and (s.get('pending')or s.get('passenger_route_pending')):raise RuntimeError('UNRESOLVED_COMMAND_OR_ROUTE')
            if hold and (s.get('state')!='HOLD'or s.get('confirmed')is not True):raise RuntimeError('CURRENT_EPOCH_CONFIRMED_HOLD_REQUIRED')
            if route_uuid is not None and m.get('route_uuid')!=route_uuid:raise RuntimeError('ACTIVE_PASSENGER_ROUTE_UUID_MISMATCH')
            yield s

    def observed_arrival_scope(self,scope,route_uuid):
        with self.co.locked()as state:
            if state.get('epoch')==scope.epoch:return scope
            new_scope=type(scope)(**dict(asdict(scope),epoch=scope.epoch+1))
        # Only an already owner-adopted formal arrival STOP is acceptable.
        return self.arrival_scope(scope,new_scope,route_uuid)

    def arrival_scope(self,old_scope,new_scope,route_uuid):
        # The real mission owner must first adopt the formal arrival STOP;
        # this verifier does not manufacture that receipt or alter the journal.
        if new_scope!=type(old_scope)(**dict(asdict(old_scope),epoch=old_scope.epoch+1)):
            raise RuntimeError('UNAUTHORIZED_EPOCH_HANDOFF')
        with self.locked(new_scope,route_uuid)as s:
            source=s.get('last_stop_source',{})
            if source.get('epoch')!=new_scope.epoch or source.get('source')not in ('route_arrival','hold_supervisor'):
                raise RuntimeError('USER_OR_UNKNOWN_STOP_CANNOT_RESUME')
        return new_scope


class StationaryVirtualPassenger:
    """Testable mission logic. No automatic Drive and no ROS event subscription.

    NPC backend protocol: spawn_stationary(request,scope), sample_owned(id,key),
    destroy_owned(id,key). All mutation is under the Coordinator authority lock.
    Sampling is a cached/current snapshot operation, not a blocking tick wait.
    """
    def __init__(self,*,settings=None,npc=None,authority=None,stop_observer=None,body_check=None,clock=time.monotonic):
        self.settings=settings or VirtualSettings();self.npc=npc;self.authority=authority
        self.stop_observer,self.body_check,self.clock=stop_observer,body_check,clock
        self.pickup_approach=False;self.phase='IDLE';self.scope=None;self.request_data=None;self.route=None;self.leg=None
        self.actor_id=None;self.spawn_position=None;self.removal=None;self.reason='';self.seen={};self.lock=threading.RLock()
        self.pending_token=None;self.pending_kind=None;self.pending_plan=None;self.onboard=False
        current=self.npc.current if self.npc is not None else None
        if current and current.get('flow')=='STATIONARY_VIRTUAL' and current.get('state')not in ('CANCELLED','FAILED','VIRTUAL_ALIGHTED'):
            self.phase='RECOVERY_REQUIRED';self.reason='PERSISTED_VIRTUAL_MISSION_REQUIRES_RECONCILIATION'
            self.actor_id=current.get('actor_id');self.onboard=current.get('state')=='VIRTUAL_ONBOARD'
            self.request_data=copy.deepcopy(current.get('request'))

    def snapshot(self):
        return dict(flow='STATIONARY_VIRTUAL',phase=self.phase,reason=self.reason,scope=asdict(self.scope)if self.scope else None,
                    actor_id=self.actor_id,leg=self.leg,route_uuid=self.route.route_uuid if self.route else None,
                    representation=('VIRTUAL_ALIGHTED_EVENT_ONLY'if self.phase=='COMPLETED'else'ACTOR_REMOVED_VIRTUAL_ONLY'if self.onboard else'OWNED_NPC_WAITING_OR_UNCONFIRMED'if self.actor_id is not None else'NO_CONFIRMED_NPC'),onboard=self.onboard,
                    drive_authorized=False,animation_verified=False,route_status='LAST_ACCEPTED_RECEIPT_NOT_LIVE_ROUTE_PROOF',
                    event=('VIRTUAL_BOARDING_COMPLETE'if self.phase=='VIRTUAL_ONBOARD'else'VIRTUAL_ALIGHTING_COMPLETE'if self.phase=='COMPLETED'else None),
                    event_id=str(uuid.uuid5(uuid.NAMESPACE_URL,f'{self.scope.session_id}:{self.scope.mission_id}:{self.scope.request_id}:{self.phase}'))if self.scope and self.phase in ('VIRTUAL_ONBOARD','COMPLETED')else None)

    def _enabled(self):
        if not self.settings.enabled:raise RuntimeError('VIRTUAL_PASSENGER_DEFAULT_OFF')
    def _ports(self):
        if (self.npc is None and not self.pickup_approach)or self.authority is None:raise RuntimeError('STATIONARY_NPC_OR_AUTHORITY_PORT_UNAVAILABLE')
    def request(self,data,scope):
        with self.lock:
            if not self.settings.enabled:return dict(self.snapshot(),phase='DISABLED')
            validate_request(data)
            if not isinstance(scope,VirtualScope)or data['request_id']!=scope.request_id:raise ValueError('REQUEST_SCOPE_REQUIRED')
            if not scope.session_id or not scope.mission_id or not scope.map_sha256 or not scope.vehicle_sha256:raise ValueError('COMPLETE_MISSION_CONTEXT_REQUIRED')
            key=scope.request_id
            if key in self.seen:
                if self.seen[key]!=(data,scope):raise ValueError('REQUEST_ID_PAYLOAD_OR_CONTEXT_CONFLICT')
                return self.snapshot()if self.scope==scope else dict(phase='DUPLICATE_HISTORICAL_REQUEST',drive_authorized=False)
            if self.npc is not None and key in self.npc.seen:raise RuntimeError('PERSISTED_REQUEST_REQUIRES_RECONCILIATION_OR_NEW_ID')
            if self.phase not in ('IDLE','COMPLETED','CANCELLED','PREEMPTED'):raise RuntimeError('PASSENGER_MISSION_ALREADY_ACTIVE')
            if self.onboard:raise RuntimeError('VIRTUAL_ONBOARD_PASSENGER_REQUIRES_RECONCILIATION')
            if self.actor_id is not None:raise RuntimeError('OWNED_NPC_REQUIRES_EXPLICIT_CLEANUP')
            self.scope=scope;self.request_data=copy.deepcopy(data);self.seen[key]=(copy.deepcopy(data),scope)
            self.phase='REQUESTED';self.route=None;self.leg=None;self.removal=None;self.spawn_position=None
            self.pending_token=None;self.pending_plan=None;self.pending_kind=None;return self.snapshot()

    def request_pickup_approach(self,data,scope):
        self.request(data,scope)
        self.pickup_approach=True
        self.spawn_position=xyz(tuple(data['pickup'][k]for k in ('x','y','z')))
        self.phase='PICKUP_APPROACH_PENDING'
        self.reason='NO_NPC_NO_BOARDING_NO_DROPOFF'
        return self.snapshot()

    def spawn_waiting(self):
        with self.lock:
            self._enabled();self._ports()
            if self.phase in ('NPC_WAITING','SPAWN_PENDING'):return self.snapshot()
            if self.phase!='REQUESTED':raise RuntimeError('SPAWN_NOT_REQUESTED')
            with self.authority.locked(self.scope):
                with self.npc.lock:
                    if self.npc.current and (self.npc.current.get('state')not in ('CANCELLED','FAILED','VIRTUAL_ALIGHTED')or self.npc.current.get('actor_id')is not None):
                        raise RuntimeError('LEGACY_OR_OTHER_NPC_MISSION_ACTIVE')
                    backend=self.npc.backend
                    if not hasattr(backend,'spawn_stationary'):raise RuntimeError('VERIFIED_EXACT_STATIONARY_SPAWN_PORT_UNAVAILABLE')
                    self.phase='SPAWN_OUTCOME_UNCONFIRMED'
                    self.npc.seen[self.scope.request_id]=copy.deepcopy(self.request_data)
                    self.npc.current=dict(request_id=self.scope.request_id,mission_id=self.scope.mission_id,actor_id=None,
                      state='STATIONARY_SPAWN_PENDING',flow='STATIONARY_VIRTUAL',request=copy.deepcopy(self.request_data))
                    backend.persist(self.npc.current,self.npc.seen)
                    ident=backend.spawn_stationary(copy.deepcopy(self.request_data),self.scope)
                    if not isinstance(ident,int)or isinstance(ident,bool)or ident<=0:raise RuntimeError('SPAWN_ID_UNCONFIRMED')
                    # Register ownership immediately. A failed observation never
                    # authorizes blind retry or automatic deletion of this NPC.
                    self.actor_id=ident;self.phase='SPAWN_OUTCOME_UNCONFIRMED'
                    self.npc.current.update(actor_id=ident,state='STATIONARY_SPAWN_PENDING')
                    backend.persist(self.npc.current,self.npc.seen)
                    self.phase='SPAWN_PENDING';return self.snapshot()

    def confirm_waiting_spawn(self):
        with self.lock:
            self._enabled();self._ports()
            if self.phase=='NPC_WAITING':return self.snapshot()
            if self.phase!='SPAWN_PENDING':raise RuntimeError('NO_KNOWN_SPAWN_TO_CONFIRM')
            with self.authority.locked(self.scope),self.npc.lock:
                self._owned_npc_state('STATIONARY_SPAWN_PENDING')
                o=self.npc.backend.sample_owned(self.actor_id,self.scope.request_id)
                self._npc_observation(o)
                requested=self.request_data['pickup']
                resolved=self.npc.backend.resolved_pickup(self.actor_id,self.scope.request_id)if hasattr(self.npc.backend,'resolved_pickup')else None
                expected=tuple(resolved[:2])if resolved is not None else(requested['x'],requested['y'])
                if math.dist(o.position_map[:2],expected)>1e-4:raise RuntimeError('NPC_PICKUP_XY_CHANGED')
                self.spawn_position=xyz(o.position_map)
                self.npc.current.update(state='STATIONARY_WAITING',spawn=asdict(o),representation='PHYSICAL_WAITING_NPC')
                self.npc.backend.persist(self.npc.current,self.npc.seen)
                self.phase='NPC_WAITING';return self.snapshot()

    def prepare_route(self,plan,*,request_token=None):
        """Return one fenced request intent. This method never calls routing."""
        from .virtual_meeting_point_selection import VirtualStopPlan
        with self.lock:
            self._enabled();self._ports()
            kind='PICKUP'if self.phase in ('NPC_WAITING','PICKUP_APPROACH_PENDING')else'DROPOFF'if self.phase=='VIRTUAL_ONBOARD'else None
            if kind is None:raise RuntimeError('ROUTE_ALREADY_PENDING_OR_NOT_REQUESTED')
            if not isinstance(plan,VirtualStopPlan)or plan.scope!=self.scope or plan.kind!=kind:raise RuntimeError('PLAN_CONTEXT_MISMATCH')
            plan.validate(self.settings,phase='pickup_approach'if self.pickup_approach else'pickup_entry'if plan.kind=='PICKUP'else'complete')
            if request_token is not None:uuid.UUID(request_token)
            target=self.request_data['dropoff']
            expected_target=self.spawn_position if kind=='PICKUP'else xyz(tuple(target[k]for k in ('x','y','z')))
            if plan.target_map!=expected_target:raise RuntimeError('ORIGINAL_PASSENGER_TARGET_CHANGED')
            with self.authority.locked(self.scope):
                if kind=='PICKUP'and not self.pickup_approach:self._npc_observation(self.npc.backend.sample_owned(self.actor_id,self.scope.request_id))
                self.pending_token=request_token or uuid.uuid4().hex;self.pending_kind=kind;self.pending_plan=plan
                self.phase=kind+'_ROUTE_PENDING'
                return dict(request_token=self.pending_token,kind=kind,scope=asdict(self.scope),stop_goal=plan.candidate.rear_axle_pose,
                            candidate_key=plan.key,original_passenger_target=tuple(self.request_data['pickup'if kind=='PICKUP'else'dropoff'][k]for k in ('x','y','z')),
                            proximity_reference_map=plan.target_map,execution_authorized=False)

    def route_failed(self,request_token,reason,*,definitive=False):
        with self.lock:
            self._enabled()
            if request_token!=self.pending_token:raise RuntimeError('STALE_ROUTE_REPLY')
            if definitive:
                self.phase='NPC_WAITING'if self.pending_kind=='PICKUP'else'VIRTUAL_ONBOARD'
                self.pending_token=None;self.pending_plan=None
            else:self.phase='ROUTE_OUTCOME_UNCONFIRMED'
            self.reason=str(reason);return self.snapshot()

    def accept_route(self,plan,route):
        from .virtual_meeting_point_selection import VirtualStopPlan,RouteAcceptance
        with self.lock:
            self._enabled();self._ports()
            if not isinstance(plan,VirtualStopPlan)or not isinstance(route,RouteAcceptance):raise ValueError('VERIFIED_PLAN_AND_ROUTE_RECEIPT_REQUIRED')
            kind=self.pending_kind if self.phase in ('PICKUP_ROUTE_PENDING','DROPOFF_ROUTE_PENDING')else None
            if kind is None or route.request_token!=self.pending_token or plan!=self.pending_plan:raise RuntimeError('STALE_OR_UNEXPECTED_ROUTE_RECEIPT')
            if plan.scope!=self.scope or route.scope!=self.scope or route.kind!=kind or plan.kind!=kind or route.candidate_key!=plan.key or not route.route_uuid or not route.source:
                raise RuntimeError('ROUTE_RECEIPT_SCOPE_MISMATCH')
            plan.validate(self.settings,phase='pickup_approach'if self.pickup_approach else'pickup_entry'if plan.kind=='PICKUP'else'complete')
            target=self.request_data['dropoff']
            expected_target=self.spawn_position if kind=='PICKUP'else xyz((target['x'],target['y'],target['z']))
            if plan.target_map!=expected_target:raise RuntimeError('ORIGINAL_PASSENGER_TARGET_CHANGED')
            with self.authority.locked(self.scope,route.route_uuid):
                self.plan,self.route,self.leg=plan,route,kind;self.phase=kind+'_ROUTE_READY';self.pending_token=None;self.pending_plan=None
            return self.snapshot()

    def observe_drive_admitted(self):
        # Observe an existing GUI/Coordinator approval, never request Drive.
        with self.lock:
            self._enabled();self._ports()
            if self.phase not in ('PICKUP_ROUTE_READY','DROPOFF_ROUTE_READY'):raise RuntimeError('NO_ROUTE_READY')
            with self.authority.locked(self.scope,self.route.route_uuid,hold=False)as s:
                if s.get('state')!='DRIVING':raise RuntimeError('EXISTING_COORDINATOR_DRIVE_NOT_APPROVED')
                self.phase=self.leg+'_EN_ROUTE'
            return self.snapshot()

    def adopt_arrival_scope(self,new_scope):
        with self.lock:
            self._enabled();self._ports()
            if self.phase not in ('PICKUP_EN_ROUTE','DROPOFF_EN_ROUTE'):raise RuntimeError('NO_EXPECTED_ARRIVAL')
            self.scope=self.authority.arrival_scope(self.scope,new_scope,self.route.route_uuid)
            # Static plan geometry remains scoped to the original receipt;
            # fresh actual Native body/stop observations are mandatory below.
            return self.snapshot()

    def _npc_observation(self,o,*,exists=True,frame=None):
        if not isinstance(o,NpcObservation)or o.actor_id!=self.actor_id or o.world_id!=self.scope.world_id or not o.source:
            raise RuntimeError('OWNED_NPC_IDENTITY_UNCONFIRMED')
        if o.frame<=0 or not 0<=self.clock()-o.observed_at<1.0 or (frame is not None and o.frame!=frame):raise RuntimeError('NPC_SNAPSHOT_STALE_OR_UNSYNCHRONIZED')
        if o.exists is not exists:raise RuntimeError('NPC_PRESENCE_UNCONFIRMED')
        if exists:
            xyz(o.position_map)
            if not math.isfinite(o.speed_mps)or abs(o.speed_mps)>=.1:raise RuntimeError('NPC_NOT_STATIONARY')
            if self.spawn_position is not None and math.dist(o.position_map,self.spawn_position)>.05:raise RuntimeError('NPC_MOVED_FROM_CALL_POSITION')

    def _owned_npc_state(self,expected):
        current=self.npc.current or {}
        if (current.get('request_id'),current.get('mission_id'),current.get('actor_id'),current.get('flow'))!=(
            self.scope.request_id,self.scope.mission_id,self.actor_id,'STATIONARY_VIRTUAL')or current.get('state')!=expected:
            raise RuntimeError('NPC_REGISTRY_OR_MISSION_OWNERSHIP_CHANGED')

    def _stopped(self):
        if self.stop_observer is None or self.body_check is None:raise RuntimeError('STOP_OR_NATIVE_SHOULDER_PROVIDER_UNAVAILABLE')
        o=self.stop_observer(self.scope,self.route.route_uuid)
        error=stop_error(o,self.scope,self.route.route_uuid,self.clock())
        if error:raise RuntimeError(error)
        proof=self.body_check(self.scope,self.plan,o)
        from .virtual_meeting_point_selection import NativeStopProof
        if (not isinstance(proof,NativeStopProof)or proof.scope!=self.scope or proof.frame!=o.frame or
            proof.lanelet_id!=self.plan.candidate.lanelet_id or proof.rear_axle_pose!=o.rear_axle_pose or proof.stop_strategy!=self.plan.candidate.stop_strategy or not proof.source):
            raise RuntimeError('ACTUAL_FULL_BODY_NATIVE_SHOULDER_STOP_UNCONFIRMED')
        return o

    def request_virtual_board(self):
        with self.lock:
            self._enabled();self._ports()
            if self.phase=='REMOVAL_PENDING':return self.snapshot()
            if self.phase=='VIRTUAL_ONBOARD':return self.snapshot()
            if self.phase!='PICKUP_EN_ROUTE':raise RuntimeError('NO_PICKUP_ROUTE_ARRIVAL')
            with self.authority.locked(self.scope,self.route.route_uuid),self.npc.lock:
                self._owned_npc_state('STATIONARY_WAITING')
                o=self._stopped();n=self.npc.backend.sample_owned(self.actor_id,self.scope.request_id);self._npc_observation(n,frame=o.frame)
                d=math.dist(xyz(o.ego_origin_map),xyz(n.position_map))
                if d>self.settings.max_board_distance_m:raise RuntimeError('NPC_TOO_FAR_FROM_STOPPED_EGO')
                self.removal=dict(actor_id=self.actor_id,frame=o.frame,npc_position=tuple(n.position_map),distance_m=d,scope=self.scope)
                # Unknown destroy outcomes are durable uncertainty, not success.
                self.phase='REMOVAL_PENDING'
                try:
                    self.npc.current.update(state='VIRTUAL_REMOVAL_PENDING',removal=dict(actor_id=self.actor_id,frame=o.frame,route_uuid=self.route.route_uuid,scope=asdict(self.scope),npc_position=tuple(n.position_map)))
                    self.npc.backend.persist(self.npc.current,self.npc.seen)
                    self.npc.backend.destroy_owned(self.actor_id,self.scope.request_id)
                except Exception as error:self.phase='REMOVAL_OUTCOME_UNCONFIRMED';self.reason=str(error)
            return self.snapshot()

    def confirm_virtual_board(self):
        with self.lock:
            self._enabled();self._ports()
            if self.phase=='VIRTUAL_ONBOARD':return self.snapshot()
            if self.phase!='REMOVAL_PENDING':raise RuntimeError('NO_REMOVAL_TO_CONFIRM')
            with self.authority.locked(self.scope,self.route.route_uuid),self.npc.lock:
                self._owned_npc_state('VIRTUAL_REMOVAL_PENDING')
                o=self._stopped()
                if self.removal['scope']!=self.scope or o.frame<=self.removal['frame']:raise RuntimeError('ADVANCING_REMOVAL_CONFIRMATION_REQUIRED')
                n=self.npc.backend.sample_owned(self.actor_id,self.scope.request_id);self._npc_observation(n,exists=False,frame=o.frame)
                if math.dist(xyz(o.ego_origin_map),self.removal['npc_position'])>self.settings.max_board_distance_m:raise RuntimeError('EGO_MOVED_OUTSIDE_BOARDING_DISTANCE')
                ident=self.actor_id
                completed=dict(self.npc.current,actor_id=None,previous_actor_id=ident,state='VIRTUAL_ONBOARD',representation='ACTOR_REMOVED_VIRTUAL_ONLY')
                try:self.npc.backend.persist(completed,self.npc.seen)
                except Exception as error:
                    self.npc.current.update(state='REMOVAL_OUTCOME_UNCONFIRMED')
                    self.phase='REMOVAL_OUTCOME_UNCONFIRMED';self.reason=str(error);return self.snapshot()
                self.npc.current=completed;self.actor_id=None;self.onboard=True;self.phase='VIRTUAL_ONBOARD'
            return self.snapshot()

    def virtual_alight(self):
        with self.lock:
            self._enabled();self._ports()
            if self.phase=='COMPLETED':return self.snapshot()
            if self.phase!='DROPOFF_EN_ROUTE' or self.actor_id is not None:raise RuntimeError('NO_ONBOARD_DROPOFF_ARRIVAL')
            with self.authority.locked(self.scope,self.route.route_uuid),self.npc.lock:
                current=self.npc.current or {}
                if (current.get('mission_id'),current.get('request_id'),current.get('state'))!=(self.scope.mission_id,self.scope.request_id,'VIRTUAL_ONBOARD'):
                    raise RuntimeError('ONBOARD_REGISTRY_MISSION_CHANGED')
                o=self._stopped();target=self.request_data['dropoff']
                if math.dist(xyz(o.ego_origin_map),xyz((target['x'],target['y'],target['z'])))>self.settings.max_dropoff_distance_m:
                    raise RuntimeError('STOP_TOO_FAR_FROM_ORIGINAL_DESTINATION')
                completed=dict(current,state='VIRTUAL_ALIGHTED',representation='VIRTUAL_ALIGHTED_EVENT_ONLY')
                try:self.npc.backend.persist(completed,self.npc.seen)
                except Exception as error:
                    self.phase='DROPOFF_OUTCOME_UNCONFIRMED';self.reason=str(error);return self.snapshot()
                self.npc.current=completed;self.phase='COMPLETED';self.onboard=False;self.reason='VIRTUAL_ALIGHTING_NO_NEW_NPC_OR_ANIMATION'
            return self.snapshot()

    def tick(self):
        """Periodic adapter hook: auto virtual completion, never Route/Drive.

        All observation providers are cached, fresh and read-only. Normal
        arrival epoch handoff must already be adopted by the real mission
        owner. Unknown/user/weather transitions cannot be auto-adopted.
        """
        with self.lock:
            if not self.settings.enabled:return dict(self.snapshot(),phase='DISABLED')
            if self.phase in ('PICKUP_EN_ROUTE','DROPOFF_EN_ROUTE') and self.authority is not None:
                try:self.scope=self.authority.observed_arrival_scope(self.scope,self.route.route_uuid)
                except Exception as error:
                    self.phase='PREEMPTED';self.reason=str(error);return self.snapshot()
            state=self.monitor_authority()
            if self.phase in ('CANCELLED','PREEMPTED'):return state
            try:
                if self.phase=='SPAWN_PENDING':return self.confirm_waiting_spawn()
                if self.phase=='PICKUP_EN_ROUTE'and not self.pickup_approach:return self.request_virtual_board()
                if self.phase=='REMOVAL_PENDING':return self.confirm_virtual_board()
                if self.phase=='DROPOFF_EN_ROUTE':return self.virtual_alight()
            except Exception as error:self.reason=str(error)
            return self.snapshot()

    def cancel(self,reason='USER_CANCELLED'):
        # Do not auto-delete a waiting NPC on cancellation/weather preemption.
        # Ownership remains recorded for explicit safe cleanup/reconciliation.
        with self.lock:
            self.phase='CANCELLED';self.reason=reason;return self.snapshot()

    def monitor_authority(self):
        if not self.settings.enabled:return dict(self.snapshot(),phase='DISABLED')
        with self.lock:
            if self.phase in ('IDLE','COMPLETED','CANCELLED','PREEMPTED'):return self.snapshot()
            try:
                self._ports()
                with self.authority.locked(self.scope,self.route.route_uuid if self.route and not self.pending_token else None,hold=False,settled=False):pass
            except Exception as error:self.phase='PREEMPTED';self.reason=str(error)
            return self.snapshot()
