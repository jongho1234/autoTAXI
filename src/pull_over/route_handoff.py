"""Pure route-request preparation. No publishers, service clients or Drive calls."""
import hashlib
import json
import math
import uuid


def prepare_route_handoff(proposal, *, request_id, map_sha256, vehicle_sha256,
                          current_pose, observation_token, goal_z):
    """Bind one prepared candidate to one observed pose/map context.

    The caller must obtain a fresh localization observation. This function
    cannot establish its freshness, legal permission, or obstacle safety.
    """
    if proposal.get('result')!='CANDIDATE_PREPARED' or proposal.get('execution_authorized') is not False:
        raise ValueError('disabled candidate preparation required')
    if not all((request_id,map_sha256,vehicle_sha256,observation_token)):
        raise ValueError('request, map, vehicle and observation identity required')
    if len(current_pose)!=4 or not all(math.isfinite(x) for x in current_pose):
        raise ValueError('current map x/y/z/yaw required')
    if not math.isfinite(goal_z):raise ValueError('map-resolved goal height required')
    goal=dict(proposal['goal_map'],z=goal_z)
    if not all(math.isfinite(goal[k]) for k in ('x','y','yaw')):raise ValueError('invalid goal')
    context={'request_id':request_id,'candidate_id':proposal['candidate_id'],
             'map_sha256':map_sha256,'vehicle_sha256':vehicle_sha256,
             'current_pose':list(current_pose),'observation_token':observation_token,'goal':goal}
    token=hashlib.sha256(json.dumps(context,sort_keys=True).encode()).hexdigest()
    route_uuid=uuid.uuid5(uuid.NAMESPACE_URL,token)
    return {'context':context,'context_token':token,'state':'ROUTE_VALIDATION_PENDING',
            'service_type':'autoware_planning_msgs/srv/SetWaypointRoute',
            'route_request':{'header':{'frame_id':'map'},
              'goal_pose':{'position':{'x':goal['x'],'y':goal['y'],'z':goal_z},
                           'orientation':{'x':0.,'y':0.,'z':math.sin(goal['yaw']/2),'w':math.cos(goal['yaw']/2)}},
              'waypoints':[],'uuid':{'uuid':list(route_uuid.bytes)},'allow_modification':True},
            'execution_authorized':False,'completion':'NOT_COMPLETED',
            'executor':'shared Drive/STOP Manager only; deployment blocked'}


def bind_route_response(handoff, response, route, *, current_context_token):
    """A native route receipt is not Planner approval or physical completion."""
    if handoff['context_token']!=current_context_token:
        return {'state':'FAILED','reason':'STALE_ROUTE_CONTEXT','execution_authorized':False}
    if not response.get('status',{}).get('success') or not route.get('segments'):
        return {'state':'FAILED','reason':'ROUTE_UNAVAILABLE','execution_authorized':False}
    req=handoff['route_request']
    if route.get('uuid')!=req['uuid'] or not route.get('allow_modification'):
        return {'state':'FAILED','reason':'ROUTE_ID_OR_POLICY_MISMATCH','execution_authorized':False}
    return {'state':'PLANNER_VALIDATION_PENDING','route_uuid':route['uuid'],
            'context_token':current_context_token,'execution_authorized':False,'completion':'NOT_COMPLETED'}
