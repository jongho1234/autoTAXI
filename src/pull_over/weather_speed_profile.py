"""Bounded low-speed profile for a validated rainy shoulder manoeuvre."""
import math

WEATHER_APPROACH_MPS=2.5
WEATHER_ENTRY_MPS=2.5
WEATHER_TERMINAL_MPS=.4
WEATHER_APPROACH_UNTIL_M=16.0
WEATHER_ENTRY_UNTIL_M=6.0
WEATHER_ACTUAL_CEILING_MPS=2.75
WEATHER_FORECAST_CEILING_MPS=2.9
WEATHER_BUDGET_AVERAGE_MPS=.8


def shoulder_path_evidence_fresh(route_uuid, expected_uuid, path_wall_age_s,
                                 odom_wall_age_s, route_sim_time_s,
                                 path_sim_time_s, current_sim_time_s):
    """Validate a fresh path against a persistent, UUID-matched Route.

    LaneletRoute is latched/static for a mission and is not required to be
    republished every second. Freshness therefore applies to Path and odometry;
    Route identity and its lower time bound bind those live samples to the
    current request.
    """
    values=(path_wall_age_s,odom_wall_age_s,route_sim_time_s,path_sim_time_s,current_sim_time_s)
    if not all(math.isfinite(float(value)) for value in values):
        return False
    if list(route_uuid)!=list(expected_uuid):
        return False
    if not 0.0<=path_wall_age_s<=1.0 or not 0.0<=odom_wall_age_s<=1.0:
        return False
    if path_sim_time_s<route_sim_time_s:
        return False
    path_age=current_sim_time_s-path_sim_time_s
    return 0.0<=path_age<0.5


def cap_for_remaining_distance(distance_m):
    """Use braking room to lower the cap before entering and stopping.

    The 10m 2.5->1.0 transition corresponds to <=0.44m/s^2 constant
    deceleration; the following 4m 1.0->0.4 transition is <=0.11m/s^2.
    Native curvature, obstacle, stop and trajectory constraints may be lower.
    """
    if not math.isfinite(distance_m) or distance_m<0:
        raise ValueError('INVALID_SHOULDER_PATH_REMAINDER')
    if distance_m>WEATHER_APPROACH_UNTIL_M:return WEATHER_APPROACH_MPS
    if distance_m>WEATHER_ENTRY_UNTIL_M:return WEATHER_ENTRY_MPS
    return WEATHER_TERMINAL_MPS


def remaining_polyline_distance(points,current_xy,minimum_index=0):
    """Return monotonic nearest segment and remaining arc length on a path."""
    if len(points)<2 or not 0<=minimum_index<len(points)-1:
        raise ValueError('INVALID_SHOULDER_SPEED_PATH')
    x,y=map(float,current_xy)
    coords=[(float(p[0]),float(p[1])) for p in points]
    if not all(math.isfinite(v) for pair in coords for v in pair) or not math.isfinite(x+y):
        raise ValueError('NONFINITE_SHOULDER_SPEED_PATH')
    best=None
    for i,(a,b) in enumerate(zip(coords,coords[1:])):
        if i<minimum_index:continue
        dx,dy=b[0]-a[0],b[1]-a[1];den=dx*dx+dy*dy
        if den<=0:continue
        t=max(0.,min(1.,((x-a[0])*dx+(y-a[1])*dy)/den))
        projection=(a[0]+t*dx,a[1]+t*dy)
        row=(math.dist((x,y),projection),i,t,math.sqrt(den),projection)
        if best is None or row[0]<best[0]:best=row
    if best is None:raise ValueError('DEGENERATE_SHOULDER_SPEED_PATH')
    _,index,t,length,projection=best
    distance=math.dist((x,y),projection)+(1.-t)*length+sum(math.dist(a,b) for a,b in zip(coords[index+1:],coords[index+2:]))
    return index,distance
