"""Passenger-only read-only path planning. No walker/vehicle/door/Route commands.

Real CARLA MSET connectivity is queried by a separate Detour helper. A native
path proves baked-map geometry, not current dynamic safety. Missing scene/body
coverage remains WALK_ROUTE_UNCONFIRMED, even when distance can be calculated.
"""
from dataclasses import dataclass
from pathlib import Path
import hashlib,json,math,subprocess,time,threading
from .door_clearance import Box3


class Cancelled(Exception):pass
class TimedOut(Exception):pass


def point(p):
    if len(p)!=3 or not all(isinstance(v,(int,float))and math.isfinite(v)for v in p):raise ValueError('FINITE_XYZ_REQUIRED')
    return tuple(float(v)for v in p)


def ros_carla(p):
    x,y,z=point(p)
    return x,-y,z  # Existing project's ROS map <-> CARLA convention, no axle offset.


def path_length(polyline):
    if not polyline:raise ValueError('EMPTY_PATH_NOT_ZERO_LENGTH')
    points=tuple(point(p)for p in polyline)
    return math.fsum(math.dist(a,b)for a,b in zip(points,points[1:]))


@dataclass(frozen=True)
class Settings:
    enabled: bool=False
    max_walk_distance_m: float=150.
    selection_policy: str='vehicle_feasibility_first'
    prefer_same_side: bool=True
    allow_unverified_road_crossing: bool=False
    allow_verified_road_crossing: bool=False
    require_obstacle_evidence: bool=True

    def __post_init__(self):
        for v in (self.enabled,self.prefer_same_side,self.allow_unverified_road_crossing,self.allow_verified_road_crossing,self.require_obstacle_evidence):
            if not isinstance(v,bool):raise ValueError('BOOLEAN_SETTINGS_REQUIRED')
        if isinstance(self.max_walk_distance_m,bool)or not math.isfinite(self.max_walk_distance_m)or self.max_walk_distance_m<=0:raise ValueError('POSITIVE_WALK_DISTANCE_REQUIRED')
        if self.selection_policy!='vehicle_feasibility_first':raise ValueError('UNSUPPORTED_SELECTION_POLICY')
        if self.allow_unverified_road_crossing or self.allow_verified_road_crossing:raise ValueError('ROAD_CROSSING_NOT_SUPPORTED')
        if not self.require_obstacle_evidence:raise ValueError('OBSTACLE_GATE_CANNOT_BE_DISABLED')

    @classmethod
    def load(cls,path):
        import yaml
        data=yaml.safe_load(Path(path).read_text())
        if not isinstance(data,dict)or set(data)!={'passenger_service'}or not isinstance(data['passenger_service'],dict):raise ValueError('PASSENGER_CONFIG_SCHEMA_REQUIRED')
        return cls(**data['passenger_service'])


@dataclass(frozen=True)
class Context:
    world_id: int
    map_name: str
    navmesh_sha256: str
    generation: str
    frame_id: str='map'


@dataclass(frozen=True)
class NavPath:
    context: Context
    source: str
    points_map: tuple
    poly_refs: tuple
    areas: tuple
    complete: bool
    offmesh: bool=False
    resolved_start: tuple|None=None
    resolved_goal: tuple|None=None


@dataclass(frozen=True)
class Scene:
    context: Context
    observed_at: float
    coverage: Box3
    occupied: tuple
    walker_radius_m: float
    walker_height_m: float
    source: str
    profile_source: str
    # Empty issues requires trusted complete scene/profile instrumentation.
    issues: tuple=('SCENE_OR_WALKER_PROFILE_UNCONFIRMED',)


def segment_intersects_box(a,b,box):
    """Continuous slab test. Contact is blocked, including between endpoints."""
    lo,hi=0.,1.
    for i in range(3):
        d=b[i]-a[i]
        if d==0:
            if a[i]<box.lo[i]or a[i]>box.hi[i]:return False
        else:
            t0,t1=(box.lo[i]-a[i])/d,(box.hi[i]-a[i])/d
            lo=max(lo,min(t0,t1));hi=min(hi,max(t0,t1))
            if lo>hi:return False
    return True


def check_scene(polyline,scene,context,now):
    if not isinstance(scene,Scene)or scene.issues or not scene.source or not scene.profile_source:return 'UNCONFIRMED','SCENE_OR_WALKER_PROFILE_UNCONFIRMED'
    if scene.context!=context or not 0<=now-scene.observed_at<1.:return 'UNCONFIRMED','SCENE_STALE_OR_CONTEXT_CHANGED'
    if (not math.isfinite(scene.walker_radius_m)or scene.walker_radius_m<=0 or
        not math.isfinite(scene.walker_height_m)or scene.walker_height_m<=0):return 'UNCONFIRMED','WALKER_SHAPE_UNCONFIRMED'
    radius=scene.walker_radius_m+.15  # Retain existing pedestrian clearance margin.
    height=scene.walker_height_m
    covered=Box3(tuple(min(p[i]for p in polyline)-(radius if i<2 else 0.)for i in range(3)),
                 tuple(max(p[i]for p in polyline)+(radius if i<2 else height)for i in range(3)))
    if not scene.coverage.contains(covered):return 'UNCONFIRMED','SCENE_COVERAGE_INCOMPLETE'
    for obstacle in scene.occupied:
        # AABB Minkowski envelope of an upright pedestrian. This may reject
        # a safe path conservatively; it never shrinks an obstacle.
        expanded=Box3((obstacle.lo[0]-radius,obstacle.lo[1]-radius,obstacle.lo[2]-height),
                      (obstacle.hi[0]+radius,obstacle.hi[1]+radius,obstacle.hi[2]))
        segments=list(zip(polyline,polyline[1:]))or[(polyline[0],polyline[0])]
        if any(segment_intersects_box(a,b,expanded)for a,b in segments):return 'BLOCKED','WALK_PATH_INTERSECTS_OBSTACLE'
    return 'CLEAR','CURRENT_SCENE_ONLY_REVALIDATE_BEFORE_MOTION'


class DetourFileProvider:
    """Executes only an explicitly supplied, hash-bound offline query binary.

    No auto-build/download at session startup. world_binding() is an optional
    read-only identity check; absent it this is labelled offline map geometry.
    Native topology/area filtering lives in detour_query.cpp, not invented edges.
    """
    def __init__(self,binary,mesh,*,binary_sha256,navmesh_sha256,world_id,map_name,world_binding=None):
        self.binary=Path(binary).resolve();self.mesh=Path(mesh).resolve()
        self.binary_sha=binary_sha256;self.nav_sha=navmesh_sha256
        self.world_id,self.map_name,self.world_binding=world_id,map_name,world_binding
        self.last_pid=None

    def _identity(self,context):
        if (context.world_id,context.map_name,context.navmesh_sha256)!=(self.world_id,self.map_name,self.nav_sha):raise ValueError('NAVMESH_CONTEXT_MISMATCH')
        for p,wanted in ((self.binary,self.binary_sha),(self.mesh,self.nav_sha)):
            if not wanted or hashlib.sha256(p.read_bytes()).hexdigest()!=wanted:raise ValueError('NATIVE_QUERY_OR_MESH_CHANGED')
        if self.world_binding is not None and self.world_binding()!=(self.world_id,self.map_name,self.nav_sha):raise ValueError('ACTIVE_WORLD_NAVMESH_CHANGED')

    def query(self,start,goal,context,cancelled,deadline):
        self._identity(context)
        if cancelled.is_set():raise Cancelled()
        if time.monotonic()>=deadline:raise TimedOut()
        args=[str(self.binary),str(self.mesh),'route',*[str(v)for v in (*ros_carla(start),*ros_carla(goal))]]
        proc=subprocess.Popen(args,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True);self.last_pid=proc.pid
        try:
            while True:
                if cancelled.is_set():raise Cancelled()
                remaining=deadline-time.monotonic()
                if remaining<=0:raise TimedOut()
                try:stdout,stderr=proc.communicate(timeout=min(.05,remaining));break
                except subprocess.TimeoutExpired:continue
            if proc.returncode:raise ValueError('NATIVE_QUERY_PROCESS_FAILED')
            self._identity(context)
            data=json.loads(stdout)
            if data.get('status')=='NO_CONNECTED_PATH':return None
            if data.get('status')!='FULL_ROUTE':raise ValueError('NATIVE_'+str(data.get('status','UNKNOWN')))
            if data.get('source')!='CARLA_DETOUR_MSET_READ_ONLY'or data.get('crossings_allowed')is not False:raise ValueError('UNTRUSTED_NATIVE_QUERY_SCHEMA')
            return NavPath(context,'CARLA_DETOUR_MSET_READ_ONLY_OFFLINE_GEOMETRY',
                tuple(ros_carla(p)for p in data['polyline_carla']),tuple(data['poly_refs']),tuple(data['areas']),True,
                data.get('offmesh')is not False,ros_carla(data['resolved_start_carla']),ros_carla(data['resolved_goal_carla']))
        finally:
            if proc.poll()is None:
                # Only this owned offline helper is terminated. Never CARLA,
                # Autoware, a walker controller or a process from a PID record.
                proc.terminate()
                try:proc.communicate(timeout=.5)
                except subprocess.TimeoutExpired:proc.kill();proc.communicate()


class PedestrianNavigator:
    def __init__(self,settings=None,*,provider=None,scene_provider=None,clock=time.monotonic):
        self.settings=settings or Settings();self.provider=provider;self.scene_provider=scene_provider;self.clock=clock

    def plan(self,start,goal,context,*,cancelled=None,timeout_s=5.):
        result=dict(state='WALK_ROUTE_UNCONFIRMED',reason='',execution_authorized=False,
            navmesh_confirmed=False,scene_confirmed=False,distance_m=None,distance_condition=None,polyline_map=[],
            max_walk_distance_m=self.settings.max_walk_distance_m,context=context.__dict__)
        def done(state,reason):result.update(state=state,reason=reason);return result
        if not self.settings.enabled:return done('DISABLED','PASSENGER_SERVICE_DEFAULT_OFF')
        if not isinstance(timeout_s,(int,float))or not math.isfinite(timeout_s)or timeout_s<0:return done('WALK_ROUTE_UNCONFIRMED','INVALID_QUERY_DEADLINE')
        cancel=cancelled or threading.Event();deadline=self.clock()+timeout_s
        try:
            if cancel.is_set():raise Cancelled()
            if self.clock()>=deadline:raise TimedOut()
            a,b=point(start),point(goal)
            if context.frame_id!='map':raise ValueError('MAP_FRAME_REQUIRED')
            if self.provider is None:return done('WALK_ROUTE_UNCONFIRMED','NO_VERIFIED_NAVMESH_PATH_PROVIDER')
            route=self.provider.query(a,b,context,cancel,deadline)
            if cancel.is_set():raise Cancelled()
            if self.clock()>=deadline:raise TimedOut()
            if route is None:return done('WALK_ROUTE_BLOCKED','NO_CONNECTED_WALK_PATH')
            if not isinstance(route,NavPath)or route.context!=context or not route.source or not route.complete:raise ValueError('PATH_OR_CONTEXT_UNCONFIRMED')
            if not route.poly_refs or len(route.poly_refs)!=len(route.areas):raise ValueError('NAVMESH_CORRIDOR_UNCONFIRMED')
            if route.offmesh or any(area not in (1,4)for area in route.areas):return done('WALK_ROUTE_BLOCKED','ROAD_CROSSING_OR_OFFMESH_NOT_VALIDATED')
            points=tuple(point(p)for p in route.points_map)
            if not points:raise ValueError('EMPTY_NATIVE_PATH')
            if (route.resolved_start is None or route.resolved_goal is None or
                math.dist(a,point(route.resolved_start))>1e-4 or math.dist(b,point(route.resolved_goal))>1e-4):
                result['suggested_start_map']=route.resolved_start;result['suggested_goal_map']=route.resolved_goal
                return done('WALK_ROUTE_UNCONFIRMED','ENDPOINT_PROJECTION_REQUIRES_EXPLICIT_RESUBMISSION')
            if math.dist(points[0],a)>1e-4 or math.dist(points[-1],b)>1e-4:raise ValueError('PATH_ENDPOINT_MISMATCH')
            distance=path_length(points)
            result.update(navmesh_confirmed=True,polyline_map=points,distance_m=distance,
                          distance_condition='PASS'if distance<=self.settings.max_walk_distance_m else'EXCEEDED',
                          distance_source='NAVMESH_POLYLINE_3D_NOT_ACTUAL_WALK_MEASUREMENT',navmesh_source=route.source)
            if distance>self.settings.max_walk_distance_m:return done('WALK_DISTANCE_EXCEEDED','ACTUAL_ROUTE_LONGER_THAN_MAX_WALK')
            if self.scene_provider is None:return done('WALK_ROUTE_UNCONFIRMED','CURRENT_SCENE_AND_WALKER_PROFILE_UNCONFIRMED')
            scene=self.scene_provider(points,context,cancel,deadline)
            if cancel.is_set():raise Cancelled()
            if self.clock()>=deadline:raise TimedOut()
            status,reason=check_scene(points,scene,context,self.clock())
            if status=='BLOCKED':return done('WALK_ROUTE_BLOCKED',reason)
            if status!='CLEAR':return done('WALK_ROUTE_UNCONFIRMED',reason)
            result['scene_confirmed']=True
            return done('WALK_ROUTE_VALIDATED_CURRENT_SNAPSHOT',reason)
        except Cancelled:return done('WALK_ROUTE_CANCELLED','REQUEST_CANCELLED')
        except TimedOut:return done('WALK_ROUTE_TIMEOUT','QUERY_DEADLINE_EXCEEDED')
        except Exception as error:return done('WALK_ROUTE_UNCONFIRMED',str(error))
