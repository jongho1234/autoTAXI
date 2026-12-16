"""Validate the actual native ordinary-lane path; no path synthesis or control."""
import math
from .geometry import footprint,contained,valid_polygon
from .rightmost_lane import polygon
from .live_validation import yaw


def validate_stop_path(path,current_pose,goal_pose,detector,target_lanelet):
    cur=(current_pose.position.x,current_pose.position.y,yaw(current_pose))
    goal=(goal_pose.position.x,goal_pose.position.y,yaw(goal_pose))
    if not detector.arrived(cur,target_lanelet) or not detector.arrived(goal,target_lanelet):raise ValueError('NOT_RIGHTMOST_ROAD')
    native=[(p.x,p.y) for p in path.left_bound]+[(p.x,p.y) for p in reversed(path.right_bound)]
    road=polygon(detector.graph.lanelets[target_lanelet])
    if path.header.frame_id!='map' or not valid_polygon(native):raise ValueError('INVALID_NATIVE_DRIVABLE_AREA')
    pp=[(p.point.pose.position.x,p.point.pose.position.y,yaw(p.point.pose)) for p in path.points]
    if len(pp)<3 or math.dist(pp[-1][:2],goal[:2])>.5:raise ValueError('PATH_GOAL_NOT_CURRENT_ROUTE')
    i=min(range(len(pp)),key=lambda k:math.dist(pp[k][:2],cur[:2]))
    if math.dist(pp[i][:2],cur[:2])>1:raise ValueError('PATH_START_DISCONTINUITY')
    points=[cur]+pp[i+1:];samples=[]
    for a,b in zip(points,points[1:]):
        d=math.dist(a[:2],b[:2]);dy=(b[2]-a[2]+math.pi)%(2*math.pi)-math.pi
        if d>3:raise ValueError('NATIVE_PATH_DISCONTINUITY')
        count=max(1,math.ceil(d/.1),math.ceil(abs(dy)/math.radians(.5)))
        for k in range(count):
            t=k/count;samples.append((a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1]),a[2]+t*dy))
    samples.append(points[-1])
    for p in samples:
        body=footprint(*p)
        if not contained(body,road) or not contained(body,native):raise ValueError('PADDED_BODY_OUTSIDE_ROAD_OR_NATIVE_AREA')
    return {'status':'RIGHTMOST_NATIVE_PATH_VALIDATED','lanelet_id':target_lanelet,'samples':len(samples),'margin_m':.15,'goal_pose':goal},samples


def validate_rightmost_resume_scope(state,mission_id,epoch,current_pose,goal_pose,detector,actor_id):
    """Stationary same-road resume scope, not a moving-reroute exemption.

    The legacy 8m minimum describes the old shoulder demo trip. A shorter
    remaining trip is admitted only after proven rightmost WEATHER_HOLD,
    with the exact preserved destination still ahead on that same lane.
    Fresh native path, scene, clock, STOP and Coordinator checks remain required.
    """
    from .automatic_selection import project
    m=state.get('weather_mission',{});e=m.get('rightmost_stop_evidence',{})
    if (state.get('epoch')!=epoch or state.get('state')!='HOLD' or not state.get('confirmed') or
        not state.get('final_stop') or not state.get('last_stop_ok') or state.get('pending') or
        state.get('drive_inhibit') or state.get('weather_route_pending') or state.get('passenger_route_pending') or
        state.get('passenger_mission',{}).get('holds') or
        m.get('mission_id')!=mission_id or m.get('epoch')!=epoch or m.get('phase')!='WEATHER_HOLD' or
        m.get('stop_strategy')!='RIGHTMOST_LANE_STOP'):
        raise ValueError('RIGHTMOST_RESUME_OWNERSHIP_OR_HOLD_INVALID')
    cur=(current_pose.position.x,current_pose.position.y,yaw(current_pose))
    goal=(goal_pose.position.x,goal_pose.position.y,yaw(goal_pose))
    original=m.get('destination',[])
    if len(original)!=3 or not all(math.isfinite(v) for v in original+list(cur)+list(goal)) or any(abs(a-b)>1e-6 for a,b in zip(original,goal)):
        raise ValueError('ORIGINAL_DESTINATION_CHANGED')
    if (e.get('ego_id')!=actor_id or e.get('body_margin015')is not True or
        not math.isfinite(e.get('stationary_sim_seconds',math.nan)) or e['stationary_sim_seconds']<2 or
        not math.isfinite(e.get('hold_sim_seconds',math.nan)) or e['hold_sim_seconds']<5 or
        len(e.get('rear',[]))!=3 or not all(math.isfinite(v) for v in e['rear']) or math.dist(cur[:2],e['rear'][:2])>.25):
        raise ValueError('RIGHTMOST_PHYSICAL_HOLD_EVIDENCE_INVALID')
    lane=e.get('lanelet')
    if lane not in detector.graph.lanelets or not detector.arrived(cur,lane) or not detector.arrived(goal,lane):
        raise ValueError('RESUME_REQUIRES_SAME_RIGHTMOST_LANE')
    a,_=project(detector.graph.lines[lane],cur);b,_=project(detector.graph.lines[lane],goal)
    distance=math.dist(cur[:2],goal[:2])
    if not 2<distance<40 or b[1]-a[1]<=2:
        raise ValueError('ORIGINAL_GOAL_NOT_SUFFICIENTLY_AHEAD')
    return {'scope':'stationary same-rightmost-lane original-destination resume',
            'lanelet_id':lane,'remaining_distance_m':distance,'forward_centerline_distance_m':b[1]-a[1],
            'legacy_demo_minimum_m':8.,'moving_reroute_policy_changed':False}
