"""Passenger-only, default-OFF 3D door clearance. No CARLA commands.

A mesh bound/reference pose is NOT a validated runtime door model. Trusted
instrumentation must supply complete, scoped geometry and volumetric scene
coverage. Missing evidence fails closed; ray samples alone cannot certify it.
"""
from dataclasses import dataclass, replace
from enum import Enum
import math
import time
from .door_controller import DoorSafety


Vec3 = tuple[float, float, float]
Matrix4 = tuple[tuple[float, float, float, float], ...]


def finite3(p):
    return len(p) == 3 and all(math.isfinite(v) for v in p)


@dataclass(frozen=True)
class Box3:
    lo: Vec3
    hi: Vec3

    def __post_init__(self):
        if not finite3(self.lo) or not finite3(self.hi) or any(a > b for a, b in zip(self.lo, self.hi)):
            raise ValueError('FINITE_ORDERED_3D_BOX_REQUIRED')

    def intersects(self, other):
        # Contact is blocked too. There is no allowed penetration tolerance.
        return all(a <= d and c <= b for a, b, c, d in zip(self.lo, self.hi, other.lo, other.hi))

    def contains(self, other):
        return all(a <= c and d <= b for a, b, c, d in zip(self.lo, self.hi, other.lo, other.hi))

    @staticmethod
    def union(boxes):
        if not boxes:raise ValueError('NONEMPTY_COVERAGE_REQUIRED')
        return Box3(tuple(min(b.lo[i] for b in boxes) for i in range(3)),
                    tuple(max(b.hi[i] for b in boxes) for i in range(3)))


def rigid_matrix(m):
    if len(m) != 4 or any(len(row) != 4 for row in m) or not all(math.isfinite(v) for row in m for v in row):
        raise ValueError('FINITE_RIGID_TRANSFORM_REQUIRED')
    if any(abs(a-b)>1e-8 for a,b in zip(m[3],(0.,0.,0.,1.))):raise ValueError('INVALID_HOMOGENEOUS_ROW')
    cols=[tuple(m[j][i] for j in range(3)) for i in range(3)]
    for i in range(3):
        for j in range(3):
            if abs(sum(a*b for a,b in zip(cols[i],cols[j]))-(1. if i==j else 0.))>1e-6:
                raise ValueError('SCALE_OR_SHEAR_MUST_BE_RESOLVED_IN_VERTICES')
    cross=(cols[0][1]*cols[1][2]-cols[0][2]*cols[1][1],
           cols[0][2]*cols[1][0]-cols[0][0]*cols[1][2],
           cols[0][0]*cols[1][1]-cols[0][1]*cols[1][0])
    if sum(a*b for a,b in zip(cross,cols[2]))<.999999:raise ValueError('REFLECTED_TRANSFORM_REJECTED')


def _trig_bounds(c,a,b,start,end):
    angles=[start,end]
    critical=math.atan2(b,a)
    first=math.ceil((start-critical)/math.pi)
    last=math.floor((end-critical)/math.pi)
    angles.extend(critical+k*math.pi for k in range(first,last+1))
    values=[c+a*math.cos(t)+b*math.sin(t) for t in angles]
    # Outward numerical guard EXPANDS the volume; never accepts penetration.
    guard=1e-9*max(1.,abs(c)+abs(a)+abs(b))
    return min(values)-guard,max(values)+guard


def sweep_boxes(vertices, world_from_hinge, axis, angle_range, *, interval_rad=math.radians(5)):
    """Continuous interval AABBs for every covered hull vertex, not endpoint rays.

    Vertices must already cover ALL moving collision geometry in the closed
    hinge frame, with component transforms/scales resolved. AABBs are an
    over-approximation, so a possible collision may be conservatively blocked.
    Every angle in each interval is enclosed analytically (Rodrigues extrema).
    This function calculates geometry only; it does NOT attest the inputs.
    """
    rigid_matrix(world_from_hinge)
    if not vertices or any(not finite3(p) for p in vertices):raise ValueError('FINITE_COVERING_VERTICES_REQUIRED')
    if not finite3(axis) or abs(sum(v*v for v in axis)-1.)>1e-6:raise ValueError('UNIT_HINGE_AXIS_REQUIRED')
    start,end=angle_range
    if not all(math.isfinite(v)for v in (start,end,interval_rad)) or end<start or end-start>2*math.pi+1e-8 or not 0<interval_rad<=math.pi/4:
        raise ValueError('BOUNDED_ORDERED_ANGLE_RANGE_REQUIRED')
    coefficients=[]
    for v in vertices:
        dot=sum(a*b for a,b in zip(axis,v));parallel=tuple(a*dot for a in axis)
        planar=tuple(a-b for a,b in zip(v,parallel))
        cross=(axis[1]*v[2]-axis[2]*v[1],axis[2]*v[0]-axis[0]*v[2],axis[0]*v[1]-axis[1]*v[0])
        coefficients.append(tuple((world_from_hinge[j][3]+sum(world_from_hinge[j][i]*parallel[i]for i in range(3)),
            sum(world_from_hinge[j][i]*planar[i]for i in range(3)),
            sum(world_from_hinge[j][i]*cross[i]for i in range(3)))for j in range(3)))
    count=max(1,math.ceil((end-start)/interval_rad));boxes=[]
    for step in range(count):
        a=start+(end-start)*step/count;b=start+(end-start)*(step+1)/count
        lows=[];highs=[]
        for j in range(3):
            bounds=[_trig_bounds(*co[j],a,b) for co in coefficients]
            lows.append(min(x[0]for x in bounds));highs.append(max(x[1]for x in bounds))
        boxes.append(Box3(tuple(lows),tuple(highs)))
    return tuple(boxes)


@dataclass(frozen=True)
class Scope:
    session_id: str
    world_id: int
    actor_id: int
    epoch: int

    @staticmethod
    def of(s):return Scope(s.session_id,s.world_id,s.actor_id,s.epoch)


@dataclass(frozen=True)
class DoorGeometry:
    scope: Scope
    frame: int
    observed_at: float
    source: str
    vertices_hinge: tuple[Vec3, ...]
    world_from_hinge: Matrix4
    axis: Vec3
    angle_range_rad: tuple[float, float]
    motion_horizon_s: float
    moving_parts: tuple[str, ...]
    validated_parts: tuple[str, ...]
    # Closing needs verified frame/pinch zones IN ADDITION to moving-door sweep.
    pinch_boxes: tuple[Box3, ...] = ()
    validation_issues: tuple[str, ...] = ('GEOMETRY_NOT_VALIDATED',)


@dataclass(frozen=True)
class SceneGeometry:
    scope: Scope
    frame: int
    observed_at: float
    valid_until: float
    source: str
    coverage: Box3
    occupied: tuple[Box3, ...]
    validation_issues: tuple[str, ...] = ('VOLUMETRIC_SCENE_COVERAGE_UNCONFIRMED',)


class ClearanceState(str, Enum):
    DISABLED='DISABLED'
    UNCONFIRMED='DOOR_STATE_UNCONFIRMED'
    BLOCKED='DOOR_CLEARANCE_BLOCKED'
    CLEAR='DOOR_CLEARANCE_CONFIRMED'


@dataclass(frozen=True)
class ClearanceResult:
    state: ClearanceState
    reason: str
    scope: Scope
    frame: int
    observed_at: float
    operation: str
    source: str = ''
    bounds: Box3 | None = None
    boxes: tuple[Box3, ...] = ()

    @property
    def verified(self):return self.state == ClearanceState.CLEAR


class DoorClearanceProvider:
    """Inject trusted instrumented providers; no default live approval path.

    No JSON `verified=true` loader exists. Providers must establish mesh/hinge/
    angle/parts and complete static + predicted dynamic coverage themselves.
    This validates scope/freshness/coverage and remains an independent gate;
    CLEAR is space evidence, never OPEN/CLOSED observation or Drive permission.
    """
    def __init__(self, *, enabled=False, geometry=None, scene=None, clock=time.monotonic, max_age_s=1.):
        if not math.isfinite(max_age_s)or not 0<max_age_s<=1.:raise ValueError('FRESH_EVIDENCE_BOUND_REQUIRED')
        self.enabled,self.geometry,self.scene=enabled,geometry,scene
        self.clock,self.max_age=clock,max_age_s

    def assess(self,safety,operation):
        if not isinstance(safety,DoorSafety):raise ValueError('DOOR_SAFETY_CONTRACT_REQUIRED')
        scope=Scope.of(safety);now=self.clock()
        def result(state,reason,**fields):
            return ClearanceResult(state,reason,scope,safety.frame,safety.observed_at,operation,**fields)
        if not self.enabled:return result(ClearanceState.DISABLED,'PASSENGER_DOOR_CLEARANCE_DEFAULT_OFF')
        if operation not in ('OPEN','CLOSE'):return result(ClearanceState.UNCONFIRMED,'UNKNOWN_DOOR_OPERATION')
        if (safety.coordinator_state!='HOLD' or not safety.hold_confirmed or safety.pending_requests or
                not safety.stop_mode_confirmed or not safety.physical_stop_confirmed):
            return result(ClearanceState.UNCONFIRMED,'NORMAL_HOLD_UNCONFIRMED')
        if (safety.frame<=0 or not 0<=now-safety.observed_at<self.max_age or
                not all(math.isfinite(v)for v in (safety.speed_mps,safety.odom_speed_mps,safety.brake,safety.throttle)) or
                abs(safety.speed_mps)>=.1 or abs(safety.odom_speed_mps)>=.1 or safety.brake<.5 or abs(safety.throttle)>1e-6):
            return result(ClearanceState.UNCONFIRMED,'FRESH_BRAKED_STOP_UNCONFIRMED')
        if not callable(self.geometry)or not callable(self.scene):return result(ClearanceState.UNCONFIRMED,'GEOMETRY_OR_SCENE_PROVIDER_MISSING')
        try:
            g=self.geometry(safety)
            if not isinstance(g,DoorGeometry):raise ValueError('RR_GEOMETRY_MISSING')
            if g.validation_issues:raise ValueError('RR_GEOMETRY_UNCONFIRMED: '+';'.join(g.validation_issues))
            if not g.source or g.scope!=scope or g.frame!=safety.frame or not 0<=now-g.observed_at<self.max_age:
                raise ValueError('GEOMETRY_STALE_OR_SCOPE_MISMATCH')
            if not g.moving_parts or set(g.moving_parts)!=set(g.validated_parts):raise ValueError('RR_MOVING_COMPONENTS_NOT_FULLY_COVERED')
            if not math.isfinite(g.motion_horizon_s)or g.motion_horizon_s<=0:raise ValueError('ACTUAL_MOTION_HORIZON_UNCONFIRMED')
            boxes=sweep_boxes(g.vertices_hinge,g.world_from_hinge,g.axis,g.angle_range_rad)
            if operation=='CLOSE':
                if not g.pinch_boxes:raise ValueError('CLOSING_PINCH_GEOMETRY_UNCONFIRMED')
                boxes+=g.pinch_boxes
            bounds=Box3.union(boxes);scene=self.scene(safety,bounds,g.motion_horizon_s)
            if not isinstance(scene,SceneGeometry):raise ValueError('VOLUMETRIC_SCENE_MISSING')
            if scene.validation_issues:raise ValueError('SCENE_UNCONFIRMED: '+';'.join(scene.validation_issues))
            if (not scene.source or scene.scope!=scope or scene.frame!=safety.frame or
                    not 0<=now-scene.observed_at<self.max_age or not math.isfinite(scene.valid_until) or
                    scene.valid_until<now+g.motion_horizon_s):
                raise ValueError('SCENE_STALE_OR_PREDICTION_HORIZON_UNCOVERED')
            if not scene.coverage.contains(bounds):raise ValueError('SCENE_DOES_NOT_COVER_WHOLE_SWEEP')
            if any(b.intersects(obstacle)for b in boxes for obstacle in scene.occupied):
                return result(ClearanceState.BLOCKED,'OBSTACLE_INTERSECTS_SWEEP_OR_PINCH',bounds=bounds,boxes=boxes)
            oldest=min(safety.observed_at,g.observed_at,scene.observed_at)
            return replace(result(ClearanceState.CLEAR,'VERIFIED_GEOMETRY_AND_SCENE',
                source=g.source+' / '+scene.source,bounds=bounds,boxes=boxes),observed_at=oldest)
        except Exception as error:
            return result(ClearanceState.UNCONFIRMED,str(error))

    def bind(self,safety,assessment,*,operation):
        """Opt-in clearance fields only; OFF passes the old evidence unchanged."""
        if not isinstance(safety,DoorSafety)or not isinstance(assessment,ClearanceResult):raise ValueError('TYPED_CLEARANCE_EVIDENCE_REQUIRED')
        if not self.enabled:return safety
        fresh=(self.enabled and assessment.verified and operation in ('OPEN','CLOSE') and
               assessment.operation==operation and assessment.scope==Scope.of(safety) and
               assessment.frame==safety.frame and 0<=self.clock()-assessment.observed_at<self.max_age and bool(assessment.source))
        return replace(safety,clearance_verified=bool(fresh),clearance_source=assessment.source if fresh else '')
