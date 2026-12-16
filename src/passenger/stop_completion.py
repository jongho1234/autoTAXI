"""Passenger-only composition of existing weather stop verification primitives.

No STOP request/confirmation, mission write, or actor mutation. The weather
executor is neither imported nor instantiated. This is evidence, not admission.
"""
from dataclasses import dataclass, replace
import math
import time
from mode_observation import PhysicalStopWindow, mode_confirmed
from pull_over.geometry import footprint, contained
from pull_over.live_validation import polygons
from .virtual_service import stop_error


@dataclass(frozen=True)
class CompletionInput:
    observation: object  # existing StopObservation, same CARLA snapshot
    carla_snapshot: dict
    carla_received_at: float
    odom_received_at: float
    odom_sim_time: float
    odom_rear_pose: tuple  # map x,y,yaw
    debug: object
    debug_received_at: float


class ExistingShoulderCompletion:
    """Bind existing Native checker + stop window to StationaryVirtualPassenger.

    record() requires current externally obtained scope/HOLD and paired inputs.
    stop_observer/body_check expose the existing service's injection protocol.
    No success is inferred from weather_mission phase or a saved report.
    """
    def __init__(self, *, map_path, authority, native_checker, clock=time.monotonic, body_margin=.15):
        self.map_path=map_path;self.authority=authority;self.native_checker=native_checker
        self.clock=clock;self.window=PhysicalStopWindow(speed_limit=.01)
        self.binding=None;self.evidence=None;self.body_margin=body_margin

    def parking_polygon(self,plan,road_lanelet):
        return polygons(self.map_path,road_lanelet,plan.candidate.lanelet_id)[1]

    def physical_evidence(self,scope,plan,route_uuid,road_lanelet,sample):
        """Existing physical/body checks only; NEVER creates HOLD authority.

        Used before adopting a known formal arrival epoch. record() still needs
        current Coordinator ownership before publishing usable stop evidence.
        """
        binding=(scope,plan,route_uuid,road_lanelet)
        if binding!=self.binding:self.window.reset();self.binding=binding
        try:
            now=self.clock();o=sample.observation;p=sample.carla_snapshot
            error=stop_error(replace(o,stable_physical_stop=True),scope,route_uuid,now)
            if error:raise RuntimeError(error)
            if not all(0<=now-t<1 for t in (sample.carla_received_at,sample.odom_received_at)):raise RuntimeError('STOP_INPUT_STALE')
            if p['frame']!=o.frame or abs(p['speed']-o.carla_speed_mps)>1e-6 or not 0<=p['sim_time']-sample.odom_sim_time<.3:
                raise RuntimeError('STOP_INPUT_NOT_SYNCHRONIZED')
            if math.dist((p['position'].x,-p['position'].y,p['position'].z),o.ego_origin_map)>1e-4:raise RuntimeError('SNAPSHOT_ACTOR_ORIGIN_MISMATCH')
            if not mode_confirmed(o.mode,o.in_transition,sample.debug,sample.debug_received_at,now):raise RuntimeError('STOP_MODE_NOT_CORROBORATED')
            if self.body_margin is not None:
                parking=self.parking_polygon(plan,road_lanelet)
                body='PADDED_BODY' if self.body_margin else 'BODY'
                if not contained(footprint(*sample.odom_rear_pose,margin=self.body_margin),parking,True):raise RuntimeError(f'ODOM_{body}_OUTSIDE_SHOULDER')
                x,y,z,yaw=o.rear_axle_pose
                if not contained(footprint(x,y,yaw,margin=self.body_margin),parking,True):raise RuntimeError(f'CARLA_{body}_OUTSIDE_SHOULDER')
            if abs(o.odom_speed_mps)>=.01:raise RuntimeError('ODOMETRY_NOT_WEATHER_STOP_THRESHOLD')
            if not self.window.update(p,True,now):return None
            observed=replace(o,stable_physical_stop=True)
            return observed,self.native_checker(scope,plan,observed)
        except Exception:
            self.window.reset();raise

    def record(self,scope,plan,route_uuid,road_lanelet,sample):
        self.evidence=None
        try:
            with self.authority.locked(scope,route_uuid):
                evidence=self.physical_evidence(scope,plan,route_uuid,road_lanelet,sample)
                if evidence is None:return dict(state='WAITING_STABLE_STOP',execution_authorized=False)
                observed,proof=evidence;self.evidence=(scope,plan,route_uuid,observed,proof)
                state='RIGHTMOST_STOP_EVIDENCE_READY'if plan.candidate.stop_strategy=='RIGHTMOST_LANE_STOP'else'SHOULDER_STOP_EVIDENCE_READY'
                return dict(state=state,frame=observed.frame,execution_authorized=False,source='existing_pull_over_primitives')
        except Exception:
            self.window.reset();raise

    def stop_observer(self,scope,route_uuid):
        if self.evidence is None:raise RuntimeError('NO_CURRENT_SHOULDER_STOP_EVIDENCE')
        s,plan,route,o,proof=self.evidence
        if s!=scope or route!=route_uuid:raise RuntimeError('STOP_EVIDENCE_CONTEXT_CHANGED')
        error=stop_error(o,scope,route_uuid,self.clock())
        if error:raise RuntimeError(error)
        with self.authority.locked(scope,route_uuid):return o

    def body_check(self,scope,plan,observation):
        current=self.stop_observer(scope,observation.route_uuid)
        if self.evidence[1]!=plan or current!=observation:raise RuntimeError('STOP_EVIDENCE_PLAN_OR_FRAME_CHANGED')
        return self.native_checker(scope,plan,observation)
