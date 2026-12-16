"""Fit a normal road Goal to its selected lane, without moving it along the road."""
import math
from copy import deepcopy

def body_polygon(goal, vehicle, margin=0.05):
    front = vehicle['wheel_base'] + vehicle['front_overhang'] + margin
    rear = vehicle['rear_overhang'] + margin
    left = vehicle['wheel_tread'] / 2 + vehicle['left_overhang'] + margin
    right = vehicle['wheel_tread'] / 2 + vehicle['right_overhang'] + margin
    c, s = math.cos(goal['yaw_rad']), math.sin(goal['yaw_rad'])
    return [(goal['x'] + c*x - s*y, goal['y'] + s*x + c*y)
            for x, y in [(front,left),(-rear,left),(-rear,-right),(front,-right)]]


def _inside(point, polygon):
    x,y=point; hit=False
    for a,b in zip(polygon,polygon[1:]+polygon[:1]):
        dx,dy=b[0]-a[0],b[1]-a[1]
        cross=dx*(y-a[1])-dy*(x-a[0])
        if abs(cross)<1e-8 and min(a[0],b[0])-1e-8<=x<=max(a[0],b[0])+1e-8 and min(a[1],b[1])-1e-8<=y<=max(a[1],b[1])+1e-8:
            return True
        if (a[1]>y)!=(b[1]>y) and x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:
            hit=not hit
    return hit


def _fits(body, polygons):
    """Click prefilter; Native MissionPlanner still validates exactly.

    Sample the full body and its perimeter at <= 0.15m spacing, including all
    corners. Adjacent forward lanelets may jointly contain the vehicle.
    """
    xmin,xmax=min(p[0] for p in body),max(p[0] for p in body)
    ymin,ymax=min(p[1] for p in body),max(p[1] for p in body)
    nearby=[p for p in polygons if len(p)>=3 and not (
        max(v[0] for v in p)<xmin or min(v[0] for v in p)>xmax or
        max(v[1] for v in p)<ymin or min(v[1] for v in p)>ymax)]
    origin=body[1];along=(body[0][0]-origin[0],body[0][1]-origin[1])
    across=(body[2][0]-origin[0],body[2][1]-origin[1])
    na=max(1,math.ceil(math.hypot(*along)/.15))
    nb=max(1,math.ceil(math.hypot(*across)/.15))
    return all(any(_inside((origin[0]+along[0]*i/na+across[0]*j/nb,
                            origin[1]+along[1]*i/na+across[1]*j/nb),p)
                   for p in nearby) for i in range(na+1) for j in range(nb+1))


def fit_road_goal(goal, center, polygons, vehicle, max_shift=1.5):
    """Keep valid clicks exact; fit an invalid footprint at the same road station.

    The caller must resolve center to the same CARLA lane as the original click.
    No forward search, lane change, or safety parameter relaxation is performed.
    """
    if not polygons:
        raise ValueError('Goal road geometry is unavailable')
    if _fits(body_polygon(goal, vehicle),polygons):
        return goal, None
    shift = math.hypot(center['x']-goal['x'], center['y']-goal['y'])
    if not math.isfinite(shift) or shift > max_shift:
        raise ValueError('Goal footprint exceeds the road; select a Goal nearer the lane center')
    fitted = deepcopy(goal)
    fitted.update(x=center['x'], y=center['y'])
    # Preserve the selected heading whenever it still fits.
    heading_adjusted = False
    if not _fits(body_polygon(fitted, vehicle),polygons):
        fitted['yaw_rad'] = center['yaw_rad']
        fitted['quaternion'] = dict(x=0., y=0., z=math.sin(center['yaw_rad']/2),
                                    w=math.cos(center['yaw_rad']/2))
        heading_adjusted = True
    if not _fits(body_polygon(fitted, vehicle),polygons):
        raise ValueError('Vehicle cannot fit at this Goal; select a wider road location')
    return fitted, {'reason': 'goal_footprint_exceeds_road', 'shift_m': shift,
                    'heading_adjusted': heading_adjusted}
