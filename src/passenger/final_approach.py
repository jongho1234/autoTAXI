"""Short RR-door access after the NavMesh waiting stage; no motion commands.

A continuous support corridor and full stationary-body/open-door scene are
required. A waypoint/ray sample is never promoted to a support polygon.
"""
from dataclasses import dataclass, replace
import math
import time
import threading

from pull_over.geometry import contained, valid_polygon
from .door_clearance import Box3
from .door_controller import DoorController, DoorState
from .pedestrian_navigation import point, path_length, check_scene, Scene


@dataclass(frozen=True)
class SurfacePatch:
    polygon_xy: tuple
    plane: tuple  # z = a*x+b*y+c, metres, map frame
    kind: str  # verified SIDEWALK/SHOULDER, never inferred from sparse samples
    source: str


@dataclass(frozen=True)
class ApproachEvidence:
    binding: object
    observed_at: float
    target_map: tuple  # verified walker-centre point OUTSIDE body and open door
    boarding_zone: Box3
    surfaces: tuple
    scene: Scene
    vehicle_body: tuple
    opened_door: tuple
    vehicle_source: str
    door_source: str
    moving_parts: tuple
    validated_parts: tuple
    max_walk_slope_rad: float  # validated walker capability, not a guessed limit
    profile_source: str
    via_routes: tuple = ()  # inspected alternative polylines, not fabricated links
    issues: tuple = ('COMPLETE_OPEN_DOOR_AND_SURFACE_GEOMETRY_UNCONFIRMED',)


@dataclass(frozen=True)
class FinalApproachResult:
    binding: object
    state: str
    reason: str
    points_map: tuple = ()
    distance_m: float | None = None
    geometry_confirmed: bool = False
    runtime_confirmed: bool = False
    source: str = 'PASSENGER_SHORT_SURFACE_AND_OPEN_DOOR_CORRIDOR'

    def walk_result(self):
        return dict(state=('WALK_ROUTE_VALIDATED_CURRENT_SNAPSHOT' if self.runtime_confirmed and self.geometry_confirmed
                           else 'WALK_ROUTE_BLOCKED' if self.state=='FINAL_APPROACH_BLOCKED' else 'WALK_ROUTE_UNCONFIRMED'),
                    reason=self.reason, geometry_confirmed=self.geometry_confirmed,
                    runtime_confirmed=self.runtime_confirmed, navmesh_confirmed=False,
                    polyline_map=self.points_map, distance_m=self.distance_m,
                    execution_authorized=False, source=self.source)


class ObservedOpenDoorGuard:
    """Read-only existing DoorController HOLD + OPEN observation, scoped to pose.

    current_binding()/actual_stop_pose() are trusted fresh observation adapters.
    A different final stop pose requires complete re-evaluation, not a tolerance
    enlargement or reuse of the predicted candidate's old geometry.
    """
    def __init__(self, door, *, current_binding, actual_stop_pose):
        self.door, self.current_binding, self.actual_stop_pose = door, current_binding, actual_stop_pose

    def __call__(self, binding):
        if not isinstance(self.door, DoorController):return 'REAL_DOOR_CONTROLLER_REQUIRED'
        if self.current_binding()!=binding:return 'FINAL_APPROACH_CONTEXT_CHANGED'
        if (self.door.world_id,self.door.epoch)!=(binding.scope.navigation.world_id,binding.scope.epoch):
            return 'FINAL_APPROACH_WORLD_OR_EPOCH_CHANGED'
        if tuple(self.actual_stop_pose())!=binding.stop_pose:return 'ACTUAL_STOP_POSE_REQUIRES_REPLAN'
        observed = self.door.get_door_state()  # Existing fresh HOLD/stop/clearance/observer checks.
        if observed.state != DoorState.OPEN or not observed.confirmed:return 'DOOR_STATE_UNCONFIRMED_OR_NOT_OPEN'
        return None


def supported_segment(a, b, patches, radius, max_slope):
    """Conservative continuous rectangular cover of the pedestrian capsule.

    One verified plane patch must cover each full segment, including the body
    radius at both ends. This can reject a valid multi-patch seam; it cannot
    invent traversability or jump a curb. Subdivision must be supplied by the
    inspected route provider and still needs overlapping support coverage.
    """
    dx,dy=b[0]-a[0],b[1]-a[1];length=math.hypot(dx,dy)
    ux,uy=(dx/length,dy/length)if length else(1.,0.)
    cover=[(p[0]+along*ux+side*-uy,p[1]+along*uy+side*ux)
           for p,along,side in ((a,-radius,-radius),(b,radius,-radius),(b,radius,radius),(a,-radius,radius))]
    for patch in patches:
        if not isinstance(patch,SurfacePatch)or not patch.source:continue
        if patch.kind not in ('SIDEWALK','SHOULDER'):continue
        if len(patch.plane)!=3 or not all(math.isfinite(v)for v in patch.plane):continue
        if not valid_polygon(list(patch.polygon_xy)):continue
        pa,pb,pc=patch.plane
        if math.atan(math.hypot(pa,pb))>max_slope:continue
        # Float agreement only; never a permitted physical step/cliff.
        if any(abs(p[2]-(pa*p[0]+pb*p[1]+pc))>1e-4 for p in(a,b)):continue
        if contained(cover,list(patch.polygon_xy),True):return True
    return False


class FinalApproachPlanner:
    def __init__(self, *, enabled=False, evidence_provider=None, runtime_guard=None, clock=time.monotonic):
        self.enabled,self.evidence_provider,self.runtime_guard=enabled,evidence_provider,runtime_guard
        self.clock=clock

    def plan(self,candidate,binding,*,cancelled=None,timeout_s=5.):
        def out(state,reason,**fields):return FinalApproachResult(binding,state,reason,**fields)
        if not self.enabled:return out('DISABLED','PASSENGER_FINAL_APPROACH_DEFAULT_OFF')
        if not isinstance(timeout_s,(int,float))or not math.isfinite(timeout_s)or timeout_s<0:
            return out('FINAL_APPROACH_UNCONFIRMED','INVALID_APPROACH_DEADLINE')
        cancel=cancelled or threading.Event();deadline=self.clock()+timeout_s
        def alive():
            if cancel.is_set():raise RuntimeError('FINAL_APPROACH_CANCELLED')
            if self.clock()>=deadline:raise RuntimeError('FINAL_APPROACH_TIMEOUT')
        try:
            alive()
            if (candidate.key!=binding.candidate_key or candidate.stop_pose!=binding.stop_pose or
                (candidate.map_sha256,candidate.vehicle_sha256)!=(binding.scope.map_sha256,binding.scope.vehicle_sha256)):
                raise ValueError('FINAL_APPROACH_CANDIDATE_CONTEXT_MISMATCH')
            if self.evidence_provider is None:return out('FINAL_APPROACH_UNCONFIRMED','OPEN_DOOR_BODY_AND_CONTINUOUS_SUPPORT_PROVIDER_UNAVAILABLE')
            evidence=self.evidence_provider(candidate,binding,cancel,deadline);alive()
            if not isinstance(evidence,ApproachEvidence)or evidence.binding!=binding:
                raise ValueError('FINAL_APPROACH_EVIDENCE_BINDING_MISMATCH')
            if evidence.issues:return out('FINAL_APPROACH_UNCONFIRMED',';'.join(evidence.issues))
            if not 0<=self.clock()-evidence.observed_at<1.:raise ValueError('FINAL_APPROACH_EVIDENCE_STALE')
            if (not evidence.vehicle_source or not evidence.door_source or not evidence.vehicle_body or not evidence.opened_door
                or not evidence.moving_parts or set(evidence.moving_parts)!=set(evidence.validated_parts)):
                raise ValueError('FULL_VEHICLE_AND_OPEN_RR_DOOR_GEOMETRY_UNCONFIRMED')
            if (not evidence.profile_source or not math.isfinite(evidence.max_walk_slope_rad)
                or not 0<=evidence.max_walk_slope_rad<math.pi/2):raise ValueError('WALKER_SURFACE_CAPABILITY_UNCONFIRMED')
            if not isinstance(evidence.scene,Scene)or evidence.scene.context!=binding.scope.navigation:
                raise ValueError('FINAL_APPROACH_SCENE_CONTEXT_CHANGED')
            if len(evidence.surfaces)>64 or any(not isinstance(p,SurfacePatch) or len(p.polygon_xy)>512 for p in evidence.surfaces):
                raise ValueError('LOCAL_SUPPORT_GEOMETRY_BUDGET_EXCEEDED')
            start,target=point(candidate.waiting),point(evidence.target_map)
            if not evidence.boarding_zone.contains(Box3(target,target)):raise ValueError('TARGET_OUTSIDE_VERIFIED_RR_BOARDING_ZONE')
            # Same collision routine/margins as long walking; add actual ego and
            # all opened RR components explicitly, never ignore their actors.
            scene=replace(evidence.scene,occupied=evidence.scene.occupied+evidence.vehicle_body+evidence.opened_door)
            candidates=[(start,target)]
            if len(evidence.via_routes)>16:raise ValueError('LOCAL_ROUTE_PROPOSAL_BUDGET_EXCEEDED')
            for via in evidence.via_routes:
                if len(via)>32:raise ValueError('LOCAL_ROUTE_POINT_BUDGET_EXCEEDED')
                candidates.append((start,*(point(p)for p in via),target))
            accepted=[];failures=[]
            for route in candidates:
                alive()
                status,reason=check_scene(route,scene,binding.scope.navigation,self.clock())
                if status=='UNCONFIRMED':return out('FINAL_APPROACH_UNCONFIRMED',reason)
                if status!='CLEAR':failures.append(reason);continue
                radius=scene.walker_radius_m+.15
                if not all(supported_segment(a,b,evidence.surfaces,radius,evidence.max_walk_slope_rad)
                           for a,b in zip(route,route[1:])):
                    failures.append('CONTINUOUS_WALK_SUPPORT_OR_CURB_TRANSITION_UNCONFIRMED');continue
                accepted.append(route)
            if not accepted:
                state='FINAL_APPROACH_BLOCKED'if failures and all(x=='WALK_PATH_INTERSECTS_OBSTACLE'for x in failures)else'FINAL_APPROACH_UNCONFIRMED'
                return out(state,';'.join(sorted(set(failures))))
            route=min(accepted,key=path_length);distance=path_length(route);alive()
            error=(self.runtime_guard(binding) if isinstance(self.runtime_guard,ObservedOpenDoorGuard)
                   else 'FRESH_HOLD_AND_OBSERVED_OPEN_DOOR_REQUIRED')
            alive()
            return out('FINAL_APPROACH_GEOMETRY_VALIDATED_PENDING_OPEN'if error else'FINAL_APPROACH_READY_HOLD',
                       error or'CURRENT_OPEN_DOOR_CORRIDOR_REVALIDATE_DURING_MOTION',points_map=route,
                       distance_m=distance,geometry_confirmed=True,runtime_confirmed=error is None)
        except Exception as error:return out('FINAL_APPROACH_UNCONFIRMED',str(error))
