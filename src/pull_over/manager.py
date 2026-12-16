"""Conservative, transport-independent pull-over request preparation.

No ROS commands, route changes, or vehicle motion are performed here.
Map geometry alone cannot establish legal or operational safety.
"""
from dataclasses import dataclass, replace
from enum import Enum
import csv
import json
import math
import time
import xml.etree.ElementTree as ET
from pathlib import Path


class RequestType(str, Enum):
    PASSENGER_PICKUP = 'PASSENGER_PICKUP'
    PASSENGER_DROPOFF = 'PASSENGER_DROPOFF'
    WEATHER_MRM = 'WEATHER_MRM'


class State(str, Enum):
    IDLE = 'IDLE'
    SEARCHING = 'SEARCHING'
    CANDIDATE_SELECTED = 'CANDIDATE_SELECTED'
    PLANNING = 'PLANNING'  # reserved; never entered by this implementation
    PULLING_OVER = 'PULLING_OVER'  # reserved
    STOPPED = 'STOPPED'  # reserved, requires Drive/STOP confirmation
    UNAVAILABLE = 'UNAVAILABLE'
    FAILED = 'FAILED'


class ValidationStatus(str, Enum):
    STATIC_CANDIDATE = 'STATIC_CANDIDATE'
    GEOMETRY_VALIDATED = 'GEOMETRY_VALIDATED'
    PLANNER_VALIDATED = 'PLANNER_VALIDATED'
    UNAVAILABLE = 'UNAVAILABLE'
    UNKNOWN = 'UNKNOWN'


@dataclass(frozen=True)
class Request:
    request_id: str
    request_type: RequestType
    target_pose: tuple[float, float]
    search_radius: float
    priority: int = 0
    current_pose: tuple[float, float] | None = None
    route_lanelets: tuple[str, ...] | None = None
    route_token: str | None = None
    require_planner: bool = False
    require_obstacles: bool = False
    obstacle_context: str | None = None
    travel_safe: bool | None = None
    controlled_test_site: str | None = None  # explicit simulator experiment only


@dataclass(frozen=True)
class Candidate:
    id: str
    lanelet_id: str
    road_lanelets: tuple[str, ...]
    x: float
    y: float
    yaw: float
    width: float
    length: float
    carla_road_id: int
    carla_lane_id: int
    junction_distance: float | None = None
    legal_permission: bool | None = None
    footprint_clear: bool | None = None
    approach_valid: bool | None = None
    obstacle_clear: bool | None = None
    validation_status: ValidationStatus = ValidationStatus.STATIC_CANDIDATE
    crosswalk_distance: float | None = None
    physical_location_id: str | None = None
    passenger_access: bool | None = None
    obstacle_context: str | None = None
    obstacle_checked_at: float | None = None  # monotonic seconds, this process


@dataclass(frozen=True)
class PlannerEvidence:
    """Historical native-plan evidence, never an authorization for a new scene."""
    candidate_id: str
    map_sha256: str
    vehicle_sha256: str
    path_sha256: str
    source: str
    start_pose: tuple[float, float]
    goal_pose: tuple[float, float, float]
    static_checks_passed: bool
    # Native goal placement offset, distinct from the fixed 0.15 m body margin.
    # Historical records without a measured profile retain the original policy.
    goal_boundary_margin_m: float = .75


@dataclass(frozen=True)
class RouteEvidence:
    """Native Route receipt for ONE observation, goal and map; not graph proximity."""
    candidate_id: str
    map_sha256: str
    vehicle_sha256: str
    current_pose: tuple[float, float]
    observation_token: str
    goal_pose: tuple[float, float, float]
    accepted: bool
    road_lanelets: tuple[str, ...]
    route_uuid: str
    checked_at: float  # monotonic, same process; never replay wall-clock logs
    source: str = 'native_mission_planner'
    approach_valid: bool = False  # native Route may even accept a goal behind Ego
    route_distance_m: float | None = None


def physical_location_key(candidate):
    # Conservative fallback groups split Lanelets on one CARLA road/lane.
    return candidate.physical_location_id or f'CARLA-{candidate.carla_road_id}-{candidate.carla_lane_id}'


def load_candidates(map_path, samples_path):
    """Load Lanelet2/ROS local coordinates and CARLA lane samples.

    A shared boundary is structural adjacency, not proof of legal access.
    Width and length are CARLA lane estimates, not a vehicle-footprint test.
    """
    root = ET.parse(map_path).getroot()
    roads = {}; shoulders = []
    for rel in root.findall('relation'):
        tags = {t.get('k'): t.get('v') for t in rel.findall('tag')}
        if tags.get('type') != 'lanelet': continue
        bounds = {m.get('ref') for m in rel.findall('member') if m.get('type') == 'way' and m.get('role') in ('left', 'right')}
        if tags.get('subtype') == 'road': roads[rel.get('id')] = bounds
        elif tags.get('subtype') == 'road_shoulder': shoulders.append((rel.get('id'), tags, bounds))
    data = json.loads(Path(samples_path).read_text())
    lanes = {(str(l['road_id']), str(l['section_index']), str(l['lane_id'])): l for l in data['lanes']}
    result=[]
    for lid, tags, bounds in shoulders:
        lane=lanes.get((tags.get('carla_road_id'), tags.get('carla_section_index'), tags.get('carla_lane_id')))
        if not lane or len(lane['samples']) < 2: continue
        samples=lane['samples']; mid=samples[len(samples)//2]
        length=sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(samples,samples[1:]))
        adjacency=tuple(sorted(rid for rid,rb in roads.items() if bounds & rb))
        result.append(Candidate('SH-'+lid,lid,adjacency,float(mid['x']),float(mid['y']),float(mid['yaw']),
                                min(float(s['width']) for s in samples),length,int(lane['road_id']),int(lane['lane_id'])))
    return result


def reject_reason(c, junction_clearance=15.0, vehicle_width=1.896, vehicle_length=5.3768):
    if c.validation_status == ValidationStatus.UNAVAILABLE: return 'DETAILED_AUDIT_REJECTED'
    if c.footprint_clear is False: return 'FOOTPRINT_CONSTRAINT'
    if c.approach_valid is False: return 'INSUFFICIENT_APPROACH_DISTANCE'
    if c.legal_permission is False: return 'STOPPING_PROHIBITED'
    if c.crosswalk_distance is not None and c.crosswalk_distance < 15.0: return 'CROSSWALK_CONSTRAINT'
    if not c.road_lanelets: return 'NO_ROAD_ADJACENCY'
    if c.width < vehicle_width + 0.30: return 'SHOULDER_TOO_NARROW'
    if c.length < vehicle_length + 4.0: return 'INSUFFICIENT_LENGTH'
    if c.junction_distance is None: return 'JUNCTION_DISTANCE_UNKNOWN'
    if c.junction_distance < junction_clearance: return 'INTERSECTION_CONSTRAINT'
    return None


def apply_waypoint_audit(candidates, csv_path):
    """Attach read-only waypoint estimates; mismatched map coordinates fail closed."""
    with open(csv_path, newline='') as stream:
        rows = {row['candidate_id']: row for row in csv.DictReader(stream)}
    result = []
    for c in candidates:
        row = rows.get(c.id)
        distance = None
        if row and row['shoulder_lanelet'] == c.lanelet_id:
            if abs(float(row['ros_x']) - c.x) < 0.002 and abs(float(row['ros_y']) - c.y) < 0.002:
                if row['junction_distance_estimate_capped_30m']:
                    distance = float(row['junction_distance_estimate_capped_30m'])
        result.append(replace(c, junction_distance=distance))
    return result


def apply_detailed_audit(candidates, csv_path):
    """Attach static evidence only; this loader cannot authorize a Planner result."""
    with open(csv_path, newline='') as stream:
        rows = {row['candidate_id']: row for row in csv.DictReader(stream)}
    result = []
    for c in candidates:
        row = rows.get(c.id)
        if not row or row['lanelet_id'] != c.lanelet_id:
            result.append(c)
            continue
        status = ValidationStatus(row['status'])
        if status == ValidationStatus.PLANNER_VALIDATED:
            raise ValueError('static CSV is not Planner evidence')
        result.append(replace(c, x=float(row['ros_x']), y=float(row['ros_y']), yaw=float(row['yaw']),
            width=float(row['min_width_sampled_m']), length=float(row['lanelet_length_m']),
            junction_distance=float(row['junction_estimate_m']) if row.get('junction_estimate_m') else None,
            approach_valid=False if row.get('reason') == 'APPROACH_DIRECTION_OR_JUNCTION' else None,
            footprint_clear=row['margin_015_fit'] == 'True', validation_status=status,
            crosswalk_distance=float(row['crosswalk_distance_m']) if row['crosswalk_distance_m'] else None))
    return result


class PullOverManager:
    @staticmethod
    def prepare_automatic_stop(selection, *, detector, lane_change_adapter=None, **context):
        """Current selection first; WEATHER-only ordinary-lane fallback second.

        This is a plan request. Native route/path/scene admission and all motion
        remain with Autoware and the shared Coordinator.
        """
        from .rightmost_fallback import RightmostFallback
        return RightmostFallback(detector,lane_change_adapter).prepare(selection,**context)

    @staticmethod
    def handle_no_automatic_shoulder(selection, *, purpose, weather_workflow=None):
        """Keep passenger deferral distinct from the existing weather STOP intent."""
        if selection.get('result') != 'NO_AVAILABLE_SHOULDER':
            raise ValueError('NOT_A_NO_SHOULDER_RESULT')
        if purpose == 'WEATHER':
            if weather_workflow is not None:
                from .weather_workflow import WeatherState
                if weather_workflow.state != WeatherState.PLANNING:
                    raise ValueError('NO_ACTIVE_WEATHER_PLANNING')
                weather_workflow.fallback('NO_AVAILABLE_SHOULDER')
            return {'result': 'NO_AVAILABLE_SHOULDER', 'intent': 'MINIMUM_RISK_STOP',
                    'rightmost_lane_stop': 'REQUIRES_CURRENT_RIGHTMOST_CONTEXT', 'execution_authorized': False}
        if purpose not in ('PICKUP', 'DROPOFF'):
            raise ValueError('INVALID_PURPOSE')
        return {'result': 'NO_AVAILABLE_SHOULDER', 'intent': 'DEFER_PASSENGER_REQUEST',
                'execution_authorized': False}

    def automatic_selector(self, map_path, coverage_csv, *, max_shoulder_route_distance_m=None, lanelet_coverage_csv=None):
        """Shared current-position planning adapter; no mode/mission authority."""
        from .automatic_selection import AutomaticShoulderSelector
        selector = AutomaticShoulderSelector(map_path, coverage_csv, max_shoulder_route_distance_m, lanelet_coverage_csv=lanelet_coverage_csv)
        if selector.map.sha256 != self.map_sha256 or selector.map.vehicle_sha256 != self.vehicle_sha256:
            raise ValueError('AUTOMATIC_SELECTION_CONTEXT_MISMATCH')
        return selector

    def prepare_local_shoulder_goals(self, map_path, current_pose, *, include_alternatives=False):
        """Geometry proposals on the current road, never execution permission.

        Each returned goal still needs native Route/Planner and fresh scene
        evidence through prepare_reachable. Existing weather/passenger policy
        and HOLD ownership are not changed by goal preparation.
        """
        from .shoulder_segments import map_inventory
        inventory = map_inventory(map_path)
        if self.map_sha256 != inventory.sha256:
            return {'result': 'NO_AVAILABLE_SHOULDER', 'reason': 'MAP_VERSION_MISMATCH',
                    'proposals': [], 'execution_authorized': False}
        if self.vehicle_sha256 != inventory.vehicle_sha256:
            return {'result': 'NO_AVAILABLE_SHOULDER', 'reason': 'VEHICLE_VERSION_MISMATCH',
                    'proposals': [], 'execution_authorized': False}
        result = inventory.nearby(current_pose)
        if include_alternatives:
            result['goal_alternatives'] = {
                p['candidate_id']: inventory.goal_options(p['candidate_id'], current_pose)
                for p in result['proposals']
            }
            result['alternatives_require_fresh_native_validation'] = True
        return result

    def __init__(self, candidates, *, map_sha256=None, vehicle_sha256=None, planner_evidence=(), test_site_ids=()):
        self.candidates = list(candidates)
        self.requests = {}
        self.state = State.IDLE
        self.map_sha256 = map_sha256
        self.vehicle_sha256 = vehicle_sha256
        self.planner_evidence = {e.candidate_id: e for e in planner_evidence}
        self.test_site_ids = frozenset(test_site_ids)

    def update_context(self, *, map_sha256, vehicle_sha256, candidates=None):
        """Invalidate request cache on map, vehicle or inventory replacement."""
        self.map_sha256, self.vehicle_sha256 = map_sha256, vehicle_sha256
        if candidates is not None:
            self.candidates = list(candidates)
        self.requests.clear()
        self.state = State.IDLE

    def evidence_for(self, candidate):
        e = self.planner_evidence.get(candidate.id)
        if (e and e.candidate_id == candidate.id and e.static_checks_passed and
                self.map_sha256 and self.vehicle_sha256 and
                e.map_sha256 == self.map_sha256 and e.vehicle_sha256 == self.vehicle_sha256 and
                isinstance(e.goal_boundary_margin_m, (int, float)) and
                math.isfinite(e.goal_boundary_margin_m) and e.goal_boundary_margin_m >= .15):
            return e
        return None

    def prepare_reachable(self, request: Request, route_evidence, *, now=None):
        """Operational preparation requires fresh, context-bound native reachability.

        prepare() remains the static inventory API. This entry point does not
        execute a route, and historical Planner evidence still requires replanning.
        No cached route acceptance is reused after pose/goal/map changes or expiry.
        """
        now = time.monotonic() if now is None else now
        accepted=[]; excluded={}
        by_id={e.candidate_id:e for e in route_evidence}
        for c in self.candidates:
            e=by_id.get(c.id)
            valid=(e is not None and e.accepted and e.source=='native_mission_planner' and
                   self.map_sha256 is not None and self.vehicle_sha256 is not None and
                   e.map_sha256==self.map_sha256 and e.vehicle_sha256==self.vehicle_sha256 and
                   request.current_pose is not None and e.current_pose==request.current_pose and
                   bool(request.route_token) and e.observation_token==request.route_token and
                   e.goal_pose==(c.x,c.y,c.yaw) and bool(e.route_uuid) and
                   bool(set(c.road_lanelets).intersection(e.road_lanelets)) and
                   0<=now-e.checked_at<1.0)
            approach_ok=(valid and e.approach_valid is True and e.route_distance_m is not None and
                         math.isfinite(e.route_distance_m) and e.route_distance_m>=0)
            if request.request_type==RequestType.WEATHER_MRM:
                approach_ok=(approach_ok and request.travel_safe is True and
                             e.route_distance_m<=request.search_radius)
            if approach_ok:accepted.append(c)
            else:excluded[c.id]='NO_ACCESSIBLE_SHOULDER' if valid else 'ROUTE_UNAVAILABLE'
        # Fresh sub-manager avoids the static API's idempotency cache bypassing
        # an expired or replaced route observation.
        m=PullOverManager(accepted,map_sha256=self.map_sha256,vehicle_sha256=self.vehicle_sha256,
                          planner_evidence=self.planner_evidence.values(),test_site_ids=self.test_site_ids)
        result=m.prepare(request)
        result['excluded_candidates'].update(excluded)
        if not accepted:
            result['reason']='NO_ACCESSIBLE_SHOULDER' if 'NO_ACCESSIBLE_SHOULDER' in excluded.values() else 'ROUTE_UNAVAILABLE'
        if result['result']=='CANDIDATE_PREPARED':
            e=by_id[result['candidate_id']]
            result['accepted_route_uuid']=e.route_uuid
            result['reachability']='NATIVE_ROUTE_ACCEPTED_FOR_OBSERVATION'
        self.state=m.state
        return result

    def prepare(self, request: Request):
        if not request.request_id or not math.isfinite(request.search_radius) or request.search_radius <= 0 or len(request.target_pose) != 2 or not all(math.isfinite(v) for v in request.target_pose):
            raise ValueError('valid request id, finite map pose and positive search radius required')
        if not isinstance(request.request_type, RequestType): raise ValueError('invalid request type')
        if request.current_pose is not None and (len(request.current_pose)!=2 or not all(math.isfinite(v) for v in request.current_pose)):
            raise ValueError('finite current map pose required')
        if request.request_id in self.requests:
            old_request, result = self.requests[request.request_id]
            if old_request != request: raise ValueError('request_id already belongs to a different request')
            return result
        self.state = State.SEARCHING
        viable=[]; exclusions={}
        for c in self.candidates:
            distance=math.hypot(c.x-request.target_pose[0],c.y-request.target_pose[1])
            if distance > request.search_radius: continue
            reason=reject_reason(c)
            e=self.evidence_for(c)
            current_distance=math.dist((c.x,c.y), request.current_pose) if request.current_pose is not None else distance
            if request.request_type == RequestType.WEATHER_MRM and current_distance > request.search_radius:
                continue
            if request.travel_safe is False:
                reason='NO_ACCESSIBLE_SHOULDER'
            elif c.obstacle_clear is False:
                reason='OBSTACLE_BLOCKED'
            elif request.route_lanelets is not None and not set(c.road_lanelets).intersection(request.route_lanelets):
                reason='ROUTE_UNAVAILABLE'
            elif request.require_planner and c.width < 1.896 + (e.goal_boundary_margin_m if e else .75) + .15:
                reason='SHOULDER_TOO_NARROW_FOR_BOUNDARY_POLICY'
            elif request.require_planner and e is None:
                reason='PLANNER_REJECTED' if c.validation_status == ValidationStatus.UNAVAILABLE else 'PLANNER_NOT_VALIDATED'
            obstacles_current=(c.obstacle_clear is True and request.obstacle_context is not None and
                c.obstacle_context==request.obstacle_context and c.obstacle_checked_at is not None and
                0 <= time.monotonic()-c.obstacle_checked_at < 1.0)
            if request.require_obstacles and not obstacles_current:
                reason=reason or 'OBSTACLE_CHECK_UNAVAILABLE'
            # Passenger stops require confirmed permission. Weather MRM can
            # report a provisional location, but never authorize execution.
            if request.request_type != RequestType.WEATHER_MRM:
                controlled=(request.controlled_test_site==c.id and c.id in self.test_site_ids)
                if c.legal_permission is not True and not controlled:reason=reason or 'REGULATION_UNKNOWN'
                elif c.passenger_access is not True and not controlled:reason=reason or 'PASSENGER_ACCESS_UNKNOWN'
            if reason:
                exclusions[c.id]=reason
                continue
            # Historical native-plan evidence first; never skip hard constraints.
            ranking=(0 if e else 1, 0 if c.legal_permission is True else 1,
                     current_distance if request.request_type == RequestType.WEATHER_MRM else distance,
                     distance, c.id)
            viable.append((ranking,c,e,obstacles_current))
        # Same physical space is one alternative, even when split into Lanelets.
        unique={}
        for item in sorted(viable,key=lambda x:x[0]):
            unique.setdefault(physical_location_key(item[1]),item)
        viable=list(unique.values())
        if not viable:
            self.state=State.UNAVAILABLE
            reasons=set(exclusions.values())
            reason=next(iter(reasons)) if len(reasons)==1 else 'NO_VALID_SHOULDER'
            result={'request_id':request.request_id,'state':self.state.value,'result':'PULL_OVER_UNAVAILABLE','reason':reason,
                    'excluded_candidates':exclusions,'execution_authorized':False}
        else:
            _,c,e,obstacles_current=min(viable,key=lambda x:x[0]);self.state=State.CANDIDATE_SELECTED
            unverified=['current_route_planner','current_scene_safety','Drive_STOP_deployment']
            for key,value in [('legal_permission',c.legal_permission),('footprint',c.footprint_clear),
                              ('approach',c.approach_valid),('obstacles',obstacles_current),('weather_travel_safety',request.travel_safe)]:
                if value is not True:unverified.append(key)
            result={'request_id':request.request_id,'state':self.state.value,'result':'CANDIDATE_PREPARED',
                    'candidate_id':c.id,'goal_map':{'x':c.x,'y':c.y,'yaw':c.yaw},
                    'validation_status':ValidationStatus.PLANNER_VALIDATED.value if e else (ValidationStatus.UNKNOWN.value if c.validation_status==ValidationStatus.PLANNER_VALIDATED else c.validation_status.value),
                    'execution_authorized':False,'planner_valid':False,
                    'historical_planner_valid':bool(e),'replanning_required':True,
                    'physical_location_id':physical_location_key(c),'distinct_alternatives':len(viable),
                    'route_token':request.route_token,'excluded_candidates':exclusions,
                    'executor':'common Drive/STOP Manager; disabled',
                    'unverified':unverified}
            if request.controlled_test_site==c.id and c.id in self.test_site_ids:
                result.update(scope='TEST_ADAPTER: physical CARLA experiment only',
                              regulation='UNKNOWN',passenger_access='TEST_EVENT_ONLY',automatic_site_search_validated=False)
            if e:
                result['validated_fixture_goal_map']=dict(zip(('x','y','yaw'),e.goal_pose))
                result['planner_evidence_source']=e.source
                result['planner_path_sha256']=e.path_sha256
        self.requests[request.request_id]=(request,result)
        return result
