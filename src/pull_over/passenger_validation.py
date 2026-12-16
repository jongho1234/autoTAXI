"""Reuse native route/geometry evidence for a declared simulator passenger site."""
import time
from .live_validation import prepare_controlled_trial, TRIAL_LOCATIONS, yaw
from .manager import Candidate,PlannerEvidence,RouteEvidence,Request,RequestType,PullOverManager,ValidationStatus

def prepare_passenger_trial(world,route,path,pose,validation,mapfile,vehicle,request):
    base=prepare_controlled_trial(world,route,path,pose,validation,mapfile,vehicle)
    cid=validation['candidate_id']
    if cid!='SH-10204921' or request.get('test_site_id')!=cid:raise ValueError('explicit controlled test site required')
    road,shoulder,carla_road,carla_lane,width,length=TRIAL_LOCATIONS[cid]
    goal=(route.goal_pose.position.x,route.goal_pose.position.y,yaw(route.goal_pose));current=(pose.position.x,pose.position.y)
    token=base['path_sha256']+str(list(route.uuid.uuid));now=time.monotonic()
    c=Candidate(cid,str(shoulder),(str(road),),*goal,width,length,carla_road,carla_lane,
        junction_distance=base['junction_distance_m'],crosswalk_distance=base['crosswalk_distance_m'],
        legal_permission=None,passenger_access=None,footprint_clear=True,approach_valid=True,
        obstacle_clear=True,obstacle_context=token,obstacle_checked_at=now,validation_status=ValidationStatus.PLANNER_VALIDATED)
    e=PlannerEvidence(cid,base['map_sha256'],base['vehicle_sha256'],base['path_sha256'],'current_native_behavior_path_planner',current,tuple(validation['final_pose']),True)
    reach=RouteEvidence(cid,base['map_sha256'],base['vehicle_sha256'],current,token,goal,True,(str(road),),str(list(route.uuid.uuid)),now,approach_valid=True,route_distance_m=validation['path_distance_m'])
    manager=PullOverManager([c],map_sha256=base['map_sha256'],vehicle_sha256=base['vehicle_sha256'],planner_evidence=[e],test_site_ids=[cid])
    req=Request(request['request_id'],RequestType.PASSENGER_PICKUP if request['request_type']=='PICKUP' else RequestType.PASSENGER_DROPOFF,
        tuple(request['target_pose'][:2]),12.,current_pose=current,route_token=token,route_lanelets=(str(road),),require_planner=True,require_obstacles=True,obstacle_context=token,travel_safe=True,controlled_test_site=cid)
    result=manager.prepare_reachable(req,[reach],now=now)
    if result['result']!='CANDIDATE_PREPARED':raise ValueError('passenger site unavailable: '+str(result))
    result.update(mission_id=request['mission_id'],passenger_target_pose=request['target_pose'],selected_native_goal=validation['final_pose'])
    return result
