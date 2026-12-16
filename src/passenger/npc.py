"""Stationary passenger-NPC component, not a route/Drive mission executor."""
import math
import threading
from dataclasses import dataclass,asdict
from .door_controller import DoorState


@dataclass(frozen=True)
class DoorTarget:
    anchor: tuple
    waiting: tuple
    source: str = 'FORD_CROWN_BOUNDING_BOX_ESTIMATE_NOT_SEAT_OR_SOCKET'


def rear_right_target(center,extents,transform,standoff_m=2.):
    """Actor-origin frame, not Autoware rear axle. Do not infer a seat pose."""
    if not all(math.isfinite(x)for x in (*center,*extents,*transform,standoff_m)) or standoff_m<2. or any(v<=0 for v in extents):
        raise ValueError('finite conservative staging geometry required')
    x,y,z,yaw=transform;c,s=math.cos(yaw),math.sin(yaw)
    lx=center[0]-.5*extents[0];ly=center[1]+extents[1]
    def world(a,b):return (x+c*a-s*b,y+s*a+c*b,z)
    return DoorTarget(world(lx,ly),world(lx,ly+standoff_m))


def validate_request(data):
    if data.get('event')!='PASSENGER_CALL_REQUESTED' or not data.get('request_id'):
        raise ValueError('INVALID_PASSENGER_REQUEST')
    version=data.get('schema_version')
    if version not in (1,2):raise ValueError('UNSUPPORTED_PASSENGER_SCHEMA')
    for key in ('pickup','dropoff'):
        p=data.get(key,{})
        if p.get('frame_id')!='map' or not all(isinstance(p.get(k),(int,float))and math.isfinite(p[k])for k in ('x','y','z')):
            raise ValueError('FINITE_MAP_POSES_REQUIRED')
    # Schema 1 keeps the original optional single waypoint. Schema 2 carries
    # the ordered waypoint list used by P→A→B→C→D; reject ambiguous payloads.
    if version == 2:
        rows=data.get('waypoints')
        if not isinstance(rows,list) or not 1 <= len(rows) <= 3 or 'waypoint' in data:
            raise ValueError('ONE_TO_THREE_ORDERED_WAYPOINTS_REQUIRED')
    else:
        rows=[data['waypoint']] if 'waypoint' in data else []
        # Some older RViz request publishers serialized an empty waypoint list
        # even for the legacy P→D request. It carries no waypoint semantics, so
        # accept [] while still rejecting any actual ordered waypoint payload.
        if 'waypoints' in data and data['waypoints'] != []:
            raise ValueError('WAYPOINT_LIST_REQUIRES_SCHEMA_2')
    for p in rows:
        if not isinstance(p,dict) or p.get('frame_id')!='map' or not all(
                isinstance(p.get(k),(int,float)) and math.isfinite(p[k]) for k in ('x','y','z')):
            raise ValueError('FINITE_MAP_WAYPOINT_REQUIRED')
    data['waypoints']=rows
    return data


class PassengerNpc:
    def __init__(self,backend,*,status=lambda _:None):
        self.backend=backend;self.emit=status;self.current=None;self.seen={};self.lock=threading.RLock()
        saved=backend.restore() if hasattr(backend,'restore') else None
        if saved:self.current=saved['current'];self.seen=saved['seen']
    def _state(self,state,**fields):
        self.current.update(state=state,**fields);self.backend.persist(self.current,self.seen)
        self.emit(dict(self.current));return dict(self.current)
    def spawn(self,data,cancelled):
        validate_request(data);key=data['request_id']
        with self.lock:
            if key in self.seen:
                if self.seen[key]!=data:raise ValueError('REQUEST_ID_PAYLOAD_CONFLICT')
                return dict(self.current)if self.current and self.current['request_id']==key else {'state':'DUPLICATE','request_id':key}
            if self.current and self.current['state']not in ('CANCELLED','VIRTUAL_ONBOARD','FAILED'):
                raise RuntimeError('PASSENGER_REQUEST_ALREADY_ACTIVE')
            self.seen[key]=dict(data)
            self.current={'request_id':key,'state':'SPAWN_SEARCH','actor_id':None,'representation':'PHYSICAL_WALKER','request':data}
        self._state('SPAWN_SEARCH')
        try:
            actor_id=self.backend.spawn_near(data['pickup'],key,cancelled)
            self.current['actor_id']=actor_id
            if cancelled.is_set():return self.cleanup(key)
            position=self.backend.position(actor_id)
            if cancelled.is_set():return self.cleanup(key)
            return self._state('SPAWNED',spawn=position)
        except Exception as e:
            if self.current.get('actor_id')is not None:
                self.backend.destroy_owned(self.current['actor_id'],key);self.current['actor_id']=None
            if cancelled.is_set():return self._state('CANCELLED',reason='USER_CANCELLED')
            return self._state('FAILED',reason=str(e))
    def approach(self,key,cancelled):
        if not self.current or self.current['request_id']!=key or self.current['state']not in ('SPAWNED','APPROACH_BLOCKED'):
            raise RuntimeError('NO_APPROACHABLE_PASSENGER')
        actor=self.current['actor_id']
        try:
            target=self.backend.door_target();self.current['door_target']=asdict(target)
            plan=self.backend.plan_approach(actor,target)
            self._state('APPROACHING',plan=plan)
            result=self.backend.walk(actor,plan,cancelled)
            if cancelled.is_set():return self.cleanup(key)
            return self._state('APPROACHED_WAITING_DOOR_CHECK',approach=result)
        except Exception as e:
            self.backend.stop_owned(actor,key)
            return self._state('APPROACH_BLOCKED',reason=str(e))
    def prepare_final_approach(self,key,candidate,binding,planner,cancelled):
        """Read-only second-stage plan after actual arrival at the waiting point.

        Existing approach() remains the waiting stage. No old NavMesh check is
        skipped and no motion command is sent by this method.
        """
        from .final_approach import FinalApproachResult
        def blocked(reason):return FinalApproachResult(binding,'FINAL_APPROACH_UNCONFIRMED',reason)
        if cancelled.is_set():return blocked('USER_CANCELLED')
        current=self.current
        if not current or current['request_id']!=key or current['state']!='APPROACHED_WAITING_DOOR_CHECK':
            return blocked('ACTUAL_WAITING_STAGE_NOT_CONFIRMED')
        if current.get('actor_id') is None:return blocked('PASSENGER_ACTOR_LOST')
        try:
            position=self.backend.position(current['actor_id'])
            # Existing CARLA backend supplies explicit ROS/map XY and ground Z.
            actual=(position['ros_x'],position['ros_y'],position['z'])
            if math.dist(actual,candidate.waiting)>1e-4:
                return blocked('ACTUAL_WAITING_POSE_REQUIRES_EXPLICIT_REPLAN')
            if cancelled.is_set():return blocked('USER_CANCELLED')
            return planner.plan(candidate,binding,cancelled=cancelled)
        except Exception as error:return blocked(str(error))

    def prepare_boarding(self,key,door_controller):
        if not self.current or self.current['request_id']!=key or self.current['state']!='APPROACHED_WAITING_DOOR_CHECK':
            raise RuntimeError('APPROACH_NOT_COMPLETE')
        # This component never opens a door; the existing Controller separately
        # requires physical HOLD and sweep/pinch clearance before opening.
        state=door_controller.get_door_state()
        if state.state!=DoorState.OPEN or not state.confirmed:
            raise RuntimeError('DOOR_STATE_UNCONFIRMED_OR_NOT_OPEN')
        return state
    def virtual_board(self,key,door_controller):
        self.prepare_boarding(key,door_controller)
        if not self.backend.boarding_position_safe(self.current['actor_id'],self.current['door_target']):
            raise RuntimeError('BOARDING_POSITION_UNCONFIRMED')
        self.backend.destroy_owned(self.current['actor_id'],key)
        self.current['previous_actor_id']=self.current['actor_id'];self.current['actor_id']=None
        return self._state('VIRTUAL_ONBOARD',representation='ACTOR_REMOVED_VIRTUAL_ONLY',animation_verified=False)
    def cleanup(self,key):
        if not self.current or self.current['request_id']!=key:return {'state':'IGNORED','request_id':key}
        actor=self.current.get('actor_id')
        if actor is not None:
            self.backend.destroy_owned(actor,key);self.current['previous_actor_id']=actor;self.current['actor_id']=None
        return self._state('CANCELLED',reason='USER_CANCELLED')
