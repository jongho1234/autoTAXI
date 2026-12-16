"""Proposed shared Route-write contract; design-only, not a deployed lease.

Pure evaluation must eventually run under Coordinator.locked() in EVERY
writer at dispatch AND completion. No existing writer calls this module yet.
No process-local lock is claimed to protect Autoware.
"""
from dataclasses import dataclass
import copy


@dataclass(frozen=True)
class RouteWriteIntent:
    session_id: str
    epoch: int
    owner: str  # gui, passenger, weather, dijkstra
    mission_id: str
    generation: int
    token: str
    source_uuid: str
    goal_fingerprint: str
    map_sha256: str = ''
    vehicle_sha256: str = ''
    action: str = 'set'  # set, change, clear


def evaluate_route_contract(intent,lease,context):
    """Return proposed checks, always execution_authorized=False.

    No implicit expiry/release. Uncertain request outcomes remain pending.
    Weather requires normal STOP + explicit revocation, never steals a send.
    """
    reason=None
    if intent.owner not in ('gui','passenger','weather','dijkstra') or intent.action not in ('set','change','clear'):
        reason='INVALID_WRITER_OR_ACTION'
    elif not all((intent.session_id,intent.mission_id,intent.token,intent.goal_fingerprint,intent.map_sha256,intent.vehicle_sha256)):
        reason='INCOMPLETE_ROUTE_INTENT'
    elif (intent.session_id,intent.epoch)!=(context.get('session_id'),context.get('epoch')):
        reason='SESSION_OR_STOP_EPOCH_CHANGED'
    elif (intent.map_sha256,intent.vehicle_sha256)!=(context.get('map_sha256'),context.get('vehicle_sha256')):
        reason='MAP_OR_VEHICLE_CHANGED'
    elif context.get('user_stop'):
        reason='USER_STOP_REQUIRES_EXPLICIT_NEW_AUTHORITY'
    elif context.get('weather_priority') and intent.owner!='weather':
        reason='WEATHER_STOP_AND_EXPLICIT_HANDOFF_REQUIRED'
    elif context.get('pending'):
        reason='UNRESOLVED_ROUTE_OUTCOME'
    elif not lease:
        reason='SHARED_ROUTE_LEASE_UNCONFIRMED'
    elif lease.get('phase')!='ACTIVE':
        reason='LEASE_REVOKED_OR_UNCONFIRMED'
    elif (lease.get('session_id'),lease.get('epoch'),lease.get('mission_id'),lease.get('generation'))!=(
            intent.session_id,intent.epoch,intent.mission_id,intent.generation):
        reason='LEASE_CONTEXT_CHANGED'
    elif intent.owner!=lease.get('owner'):
        reason='OTHER_ROUTE_OWNER'
    elif (intent.goal_fingerprint,intent.source_uuid)!=(lease.get('goal_fingerprint'),context.get('route_uuid')):
        reason='GOAL_OR_SOURCE_ROUTE_CHANGED'
    return dict(contract_check='MATCH' if reason is None else 'BLOCKED',
                reason=reason or 'DESIGN_ONLY_ALL_WRITERS_MUST_ENFORCE',
                execution_authorized=False, deployed=False)


def native_goal_fingerprint(goal_pose):
    import hashlib,json,math
    values=[goal_pose['position'][k] for k in ('x','y','z')]+[goal_pose['orientation'][k] for k in ('x','y','z','w')]
    if any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in values):
        raise ValueError('FINITE_NATIVE_GOAL_REQUIRED')
    if abs(sum(v*v for v in values[3:])-1.)>1e-6:
        raise ValueError('NORMALIZED_NATIVE_GOAL_ORIENTATION_REQUIRED')
    return hashlib.sha256(json.dumps([float(v) for v in values],allow_nan=False,separators=(',',':')).encode()).hexdigest()


def native_route_preview(intent,goal_pose,stamp,*,allow_modification=False):
    """Build installed Native request type for inspection, never dispatch it.

    UUID is the caller's single logical request token. No retry token changes.
    Goal is copied; original passenger pickup/dropoff must remain separate.
    Pull Out regenerates a new path; this preview does not prove that path.
    """
    if not isinstance(allow_modification,bool):raise ValueError('BOOLEAN_GOAL_MODIFICATION_REQUIRED')
    if intent.owner!='passenger' or intent.action!='set':raise ValueError('NATIVE_SET_PREVIEW_ONLY')
    if native_goal_fingerprint(goal_pose)!=intent.goal_fingerprint:raise ValueError('NATIVE_GOAL_FINGERPRINT_MISMATCH')
    from autoware_planning_msgs.srv import SetWaypointRoute
    from rosidl_runtime_py.set_message import set_message_fields
    import uuid
    req=SetWaypointRoute.Request()
    req.header.frame_id='map';req.header.stamp=copy.deepcopy(stamp)
    req.uuid.uuid=list(uuid.UUID(intent.token).bytes)
    set_message_fields(req.goal_pose,copy.deepcopy(goal_pose))
    req.allow_modification=allow_modification
    return req
