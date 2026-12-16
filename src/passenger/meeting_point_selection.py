"""Passenger-only, default-OFF meeting point search. No actor/Route commands.

Providers are trusted read-only instrumentation, never JSON approval flags.
Static proposal selection is separate from all execution/Coordinator authority.
"""
from dataclasses import dataclass, asdict
from enum import Enum
import math
import threading
import time

from pull_over.geometry import contained, footprint
from pull_over.automatic_selection import pose_tuple
from .npc import rear_right_target
from .pedestrian_navigation import Settings, Context, point, path_length, ros_carla
from .door_clearance import ClearanceState
from .final_approach import FinalApproachResult


class State(str, Enum):
    PASS = 'PASS'
    FAIL = 'FAIL'
    UNKNOWN = 'UNCONFIRMED'


@dataclass(frozen=True)
class Scope:
    navigation: Context
    map_sha256: str
    vehicle_sha256: str
    ego_pose: tuple  # map rear axle x,y,z,yaw, from the request, never saved test start
    epoch: int


@dataclass(frozen=True)
class Candidate:
    key: str
    lanelet_id: str
    stop_pose: tuple  # map rear axle x,y,z,yaw
    polygon: tuple
    waiting: tuple
    access: tuple
    access_source: str
    map_sha256: str
    vehicle_sha256: str
    adjacent_roads: tuple = ()


@dataclass(frozen=True)
class Binding:
    scope: Scope
    candidate_key: str
    stop_pose: tuple
    pickup: tuple


@dataclass(frozen=True)
class Check:
    binding: Binding
    state: State
    reason: str
    source: str
    details: dict | None = None


REQUIRED = ('native_entry', 'native_parking', 'door_clearance',
            'access_geometry', 'native_exit', 'boarding_permission')


class DoorClearanceCheck:
    """Reuse the existing provider only with candidate-bound actual safety.

    safety_provider(candidate,binding) -> (matching Binding, DoorSafety).
    It must observe the proposed pose, not reuse HOLD at another location.
    This is a future stationary check; it cannot approve an unoccupied site.
    """
    def __init__(self, provider, safety_provider=None):
        self.provider, self.safety_provider = provider, safety_provider

    def __call__(self, candidate, binding, cancel, deadline):
        if self.safety_provider is None:
            return Check(binding, State.UNKNOWN, 'CANDIDATE_POSE_DOOR_SAFETY_UNCONFIRMED', 'DoorClearanceProvider')
        observed_binding, safety = self.safety_provider(candidate, binding)
        if observed_binding != binding or safety.world_id != binding.scope.navigation.world_id or safety.epoch != binding.scope.epoch:
            return Check(binding, State.UNKNOWN, 'DOOR_SAFETY_CONTEXT_MISMATCH', 'DoorClearanceProvider')
        opened = self.provider.assess(safety, 'OPEN')
        closed = self.provider.assess(safety, 'CLOSE')
        state = (State.PASS if all(r.state == ClearanceState.CLEAR for r in (opened, closed)) else
                 State.FAIL if any(r.state == ClearanceState.BLOCKED for r in (opened, closed)) else State.UNKNOWN)
        return Check(binding, state, ';'.join(r.reason for r in (opened, closed)),
                     'DoorClearanceProvider', {'open': opened.state.value, 'close': closed.state.value})


class ShoulderCandidateCatalog:
    """Reuse AutomaticShoulderSelector.map and ShoulderBoardingSites geometry.

    Does not call WEATHER proposals or change shared permission/radius/cache.
    Every shoulder is considered regardless of road ID. Endpoints are proposals,
    not a claim that a bounding-box door estimate is a verified socket.
    """
    def __init__(self, selector, sites, *, bbox_center, bbox_extents, waiting_points=None):
        self.selector, self.sites = selector, sites
        self.center, self.extents = point(bbox_center), point(bbox_extents)
        self.waiting_points = waiting_points
        if (selector.map.sha256, selector.map.vehicle_sha256) != (sites.shoulders.sha256, sites.shoulders.vehicle_sha256):
            raise ValueError('CATALOG_MAP_OR_VEHICLE_MISMATCH')
        self.stats = {}

    def candidates(self, pickup, scope, cancel, deadline):
        inventory = self.selector.map
        if (inventory.sha256, inventory.vehicle_sha256) != (scope.map_sha256, scope.vehicle_sha256):
            raise ValueError('CATALOG_CONTEXT_MISMATCH')
        stats = self.stats = dict(shoulder_lanelets=0, generated_anchors=0, no_geometry=0, generation_errors=[])
        for lid, row in inventory.rows.items():
            if cancel.is_set() or time.monotonic() >= deadline:
                return
            stats['shoulder_lanelets'] += 1
            try:
                # Reuse multiple valid longitudinal placements, preserving all
                # candidate shoulders instead of common segment-nearest limits.
                proposals = inventory.goal_options('SH-' + lid, None, approach_m=10.)
                proposals += inventory.placement_options('SH-' + lid)
            except (ValueError, KeyError) as error:
                stats['generation_errors'].append({'lanelet_id': lid, 'reason': str(error)})
                proposals = []
            seen = set()
            if not proposals:
                stats['no_geometry'] += 1
            for proposal in proposals:
                p = proposal['goal_pose']['position']; x, y, yaw = pose_tuple(proposal['goal_pose'])
                pose = (x, y, p['z'], yaw)
                if pose in seen:
                    continue
                seen.add(pose)
                # Preserve rear-axle <-> actor convention from passenger/sites.py.
                actor = (x + 1.14294 * math.cos(yaw), -y - 1.14294 * math.sin(yaw), p['z'], -yaw)
                target = rear_right_target(self.center, self.extents, actor)
                waiting, access = ros_carla(target.waiting), ros_carla(target.anchor)
                # Optional explicit NavMesh endpoint proposals. Never silently
                # snap the user's pickup; exact geometry still needs its gate.
                waits = tuple(self.waiting_points(waiting)) if self.waiting_points else (waiting,)
                for index, wait in enumerate(waits):
                    stats['generated_anchors'] += 1
                    yield Candidate(f'{lid}:{len(seen)}:{index}', lid, pose, tuple(row['polygon']),
                                    point(wait), access, target.source, inventory.sha256,
                                    inventory.vehicle_sha256, tuple(row['adjacent_roads']))

    def native_footprint(self, candidate, binding, cancel, deadline):
        x, y, z, yaw = candidate.stop_pose
        body = footprint(x, y, yaw)
        polygon = self.sites.native.get(candidate.lanelet_id)
        row = self.sites.shoulders.rows.get(candidate.lanelet_id)
        valid = (row is not None and row['polygon_valid'] and polygon is not None and polygon.is_valid and
                 contained(body, row['polygon'], True) and polygon.contains(self.sites.Polygon(body)))
        return Check(binding, State.PASS if valid else State.FAIL,
                     'PADDED_BODY_NATIVE_AND_OSM_INSIDE' if valid else 'PADDED_BODY_OUTSIDE_NATIVE_SHOULDER',
                     'ShoulderBoardingSites.NativeLanelet2', {'margin_m': .15})


class NativeConnectivityProbe:
    """Advisory installed RoutingGraph facts, never a Native manoeuvre PASS.

    Native following/previous of a shoulder can be empty although Native
    off-lane Pull Over/Pull Out can succeed. Empty graph edges are therefore
    not a proof that a shoulder manoeuvre is impossible.
    """
    def __init__(self, map_path):
        import lanelet2
        import autoware_lanelet2_extension_python.regulatory_elements  # noqa: F401  (roundabout element)
        projector = lanelet2.projection.LocalCartesianProjector(lanelet2.io.Origin(0, 0))
        self.map = lanelet2.io.load(str(map_path), projector)
        self.rules = lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,
                                                  lanelet2.traffic_rules.Participants.Vehicle)
        self.graph = lanelet2.routing.RoutingGraph(self.map, self.rules)

    def __call__(self, candidate):
        ll = self.map.laneletLayer[int(candidate.lanelet_id)]
        return dict(can_pass=self.rules.canPass(ll), following=[l.id for l in self.graph.following(ll)],
                    previous=[l.id for l in self.graph.previous(ll)],
                    evidence_scope='STATIC_NATIVE_GRAPH_NOT_PULL_OVER_OR_PULL_OUT_PATH')


class MeetingPointSelector:
    def __init__(self, *, settings=None, catalog=None, navigator=None, native_footprint=None,
                 checks=None, vehicle_distance=None, context_current=None, final_approach=None, clock=time.monotonic):
        self.settings = settings or Settings()
        self.catalog, self.navigator, self.native_footprint = catalog, navigator, native_footprint
        self.checks, self.vehicle_distance = checks or {}, vehicle_distance
        self.context_current, self.clock = context_current, clock
        self.final_approach = final_approach

    def _check(self, name, candidate, binding, cancel, deadline):
        provider = self.native_footprint if name == 'native_footprint' else self.checks.get(name)
        if provider is None:
            return Check(binding, State.UNKNOWN, name.upper() + '_PROVIDER_UNAVAILABLE', 'MISSING_PROVIDER')
        try:
            result = provider(candidate, binding, cancel, deadline)
            if (not isinstance(result, Check) or not isinstance(result.state, State) or
                result.binding != binding or not result.source or not result.reason):
                raise ValueError('EVIDENCE_BINDING_OR_SCHEMA_MISMATCH')
            return result
        except Exception as error:
            return Check(binding, State.UNKNOWN, str(error), 'PROVIDER_ERROR')

    def select(self, pickup, scope, *, cancelled=None, timeout_s=30.):
        result = dict(schema_version=1, state='DEFER_PASSENGER_REQUEST', execution_authorized=False,
                      selected=None, candidates=[], selection_reason='', search_complete=False,
                      scope=asdict(scope), pickup=list(pickup), max_walk_distance_m=self.settings.max_walk_distance_m)
        if not self.settings.enabled:
            result.update(state='DISABLED', selection_reason='PASSENGER_SERVICE_DEFAULT_OFF')
            return result
        cancel = cancelled or threading.Event()
        if not isinstance(timeout_s, (int, float)) or not math.isfinite(timeout_s) or timeout_s < 0:
            result['selection_reason'] = 'INVALID_SEARCH_DEADLINE'
            return result
        deadline = self.clock() + timeout_s
        def alive():
            if cancel.is_set(): raise RuntimeError('SEARCH_CANCELLED')
            if self.clock() >= deadline: raise RuntimeError('SEARCH_TIME_BUDGET_EXHAUSTED')
            if self.context_current is not None and self.context_current() != scope:
                raise RuntimeError('STALE_REQUEST_CONTEXT')
        try:
            pickup = point(pickup); point(scope.ego_pose[:3])
            if scope.navigation.frame_id != 'map' or not scope.map_sha256 or not scope.vehicle_sha256:
                raise ValueError('MAP_VEHICLE_CONTEXT_REQUIRED')
            if self.catalog is None or self.navigator is None:
                raise ValueError('CATALOG_OR_WALK_PROVIDER_UNAVAILABLE')
            if self.navigator.settings != self.settings:
                raise ValueError('NAVIGATION_SELECTION_SETTINGS_MISMATCH')
            alive()
            candidates = self.catalog.candidates(pickup, scope, cancel, deadline)
            for c in candidates:
                alive()
                if not isinstance(c, Candidate): raise ValueError('CANDIDATE_SCHEMA_REQUIRED')
                row = dict(candidate_key=c.key, lanelet_id=c.lanelet_id, vehicle_stop_goal=list(c.stop_pose),
                           vehicle_yaw=c.stop_pose[3], passenger_waiting=list(c.waiting), door_access=list(c.access),
                           access_source=c.access_source, walking_path=[], final_access_path=[], walk_distance_m=None,
                           approach_distance_m=None, final_access_distance_m=None, checks={}, excluded_reasons=[],
                           unconfirmed_conditions=[], execution_authorized=False)
                result['candidates'].append(row)
                binding = Binding(scope, c.key, c.stop_pose, pickup)
                if (c.map_sha256, c.vehicle_sha256) != (scope.map_sha256, scope.vehicle_sha256):
                    row['excluded_reasons'].append('CANDIDATE_MAP_OR_VEHICLE_CHANGED'); continue
                x, y, z, yaw = c.stop_pose
                if not all(math.isfinite(v) for v in c.stop_pose) or not contained(footprint(x, y, yaw), list(c.polygon)):
                    row['excluded_reasons'].append('PADDED_BODY_OUTSIDE_SHOULDER'); continue
                for name in ('native_footprint', *REQUIRED):
                    alive(); check = self._check(name, c, binding, cancel, deadline); alive()
                    row['checks'][name] = dict(state=check.state.value, reason=check.reason, source=check.source, details=check.details)
                    if check.state == State.FAIL: row['excluded_reasons'].append(name + ':' + check.reason)
                    if check.state == State.UNKNOWN: row['unconfirmed_conditions'].append(name + ':' + check.reason)
                # Geometry failures do not prevent recording a read-only walk
                # diagnosis, but never become viable via a short walking cost.
                for name, a, b in (('approach', pickup, c.waiting), ('final_access', c.waiting, c.access)):
                    alive()
                    final_proof = None
                    if name == 'final_access' and self.final_approach is not None:
                        final_proof = self.final_approach.plan(c, binding, cancelled=cancel,
                                                             timeout_s=max(0., deadline-self.clock()))
                        if not isinstance(final_proof, FinalApproachResult) or final_proof.binding != binding:
                            raise ValueError('FINAL_APPROACH_BINDING_OR_SCHEMA_MISMATCH')
                        walk = final_proof.walk_result()
                        if final_proof.geometry_confirmed:
                            if not final_proof.points_map:
                                raise ValueError('EMPTY_FINAL_APPROACH_CORRIDOR')
                            b = point(final_proof.points_map[-1])
                            row['estimated_door_access'] = row['door_access']
                            row['door_access'] = b
                            row['final_access_source'] = final_proof.source
                    else:
                        walk = self.navigator.plan(a, b, scope.navigation, cancelled=cancel,
                                                   timeout_s=max(0., deadline-self.clock()))
                    alive(); row[name + '_result'] = walk
                    if walk.get('state') in ('WALK_ROUTE_BLOCKED', 'WALK_DISTANCE_EXCEEDED'):
                        row['excluded_reasons'].append(name + ':' + walk.get('reason', 'WALK_BLOCKED'))
                    if walk.get('state') != 'WALK_ROUTE_VALIDATED_CURRENT_SNAPSHOT':
                        row['unconfirmed_conditions'].append(name + ':' + walk.get('reason', 'WALK_UNCONFIRMED'))
                    if walk.get('navmesh_confirmed') or (final_proof is not None and final_proof.geometry_confirmed):
                        polyline = tuple(point(p) for p in walk['polyline_map'])
                        # Recompute from geometry, never trust a summary cost.
                        if not polyline or math.dist(polyline[0],a)>1e-4 or math.dist(polyline[-1],b)>1e-4:
                            raise ValueError('WALK_ENDPOINT_MISMATCH')
                        row[name + '_distance_m'] = path_length(polyline)
                        row['walking_path' if name == 'approach' else 'final_access_path'] = polyline
                if row['approach_distance_m'] is not None and row['final_access_distance_m'] is not None:
                    row['walk_distance_m'] = row['approach_distance_m'] + row['final_access_distance_m']
                    if row['walk_distance_m'] > self.settings.max_walk_distance_m:
                        row['excluded_reasons'].append('TOTAL_WALK_DISTANCE_EXCEEDS_MAX')
                else: row['unconfirmed_conditions'].append('TOTAL_WALK_DISTANCE_UNCONFIRMED')
                if self.vehicle_distance is not None:
                    # Advisory tie-break only, never replaces a mandatory gate.
                    measured = self.vehicle_distance(c, binding)
                    if isinstance(measured, Check) and measured.binding == binding and measured.state == State.PASS:
                        value = (measured.details or {}).get('native_route_distance_m')
                        if isinstance(value, (int,float)) and math.isfinite(value) and value >= 0:
                            row['vehicle_route_distance_m'] = value
            alive(); result['search_complete'] = True
            valid = [r for r in result['candidates'] if not r['excluded_reasons'] and not r['unconfirmed_conditions']]
            # Mandatory checks are gates, never scores. Unknown route length
            # cannot masquerade as zero. No new arbitrary safety weights.
            valid.sort(key=lambda r:(r['walk_distance_m'], r.get('vehicle_route_distance_m', math.inf), r['candidate_key']))
            if valid:
                result['selected'] = valid[0]
                result['state'] = 'SELECTED_PENDING_RUNTIME_CHECKS'
                result['selection_reason'] = 'ALL_REQUIRED_CHECKS_PASSED_THEN_WALK_AND_NATIVE_ROUTE_DISTANCE'
            else: result['selection_reason'] = 'NO_FULLY_VERIFIED_MEETING_POINT'
        except Exception as error:
            result.update(selected=None, state='DEFER_PASSENGER_REQUEST', selection_reason=str(error))
        result['catalog_stats'] = dict(getattr(self.catalog, 'stats', {}))
        return result
