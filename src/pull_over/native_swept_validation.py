"""Pure extraction of gui_weather_executor.validate's unchanged swept-body loop.

No trajectory generation, bounds buffering, mission/state changes or approvals.
"""
import math
from shapely.geometry import LineString, Polygon
from .geometry import footprint


def _geometry_coordinates(geometry):
    if geometry.geom_type == 'Polygon':
        yield from geometry.exterior.coords
        for ring in geometry.interiors:
            yield from ring.coords
    elif hasattr(geometry, 'geoms'):
        for part in geometry.geoms:
            yield from _geometry_coordinates(part)
    elif hasattr(geometry, 'coords'):
        yield from geometry.coords


def _geometry_parts(geometry):
    if geometry.geom_type == 'Polygon':
        yield geometry
    elif hasattr(geometry, 'geoms'):
        for part in geometry.geoms:
            yield from _geometry_parts(part)


def open_start_cap_overhang_evidence(body,native,left_bound,right_bound,start_pose,next_pose,*,epsilon=1e-7):
    """Accept only a footprint sliver beyond the artificial first cross-section.

    PathWithLaneId bounds are open longitudinal side traces. Polygon() closes
    them with an artificial start cap. A stopped vehicle can extend behind
    that cap while remaining between the actual side traces. This evidence
    does not enlarge either side bound and rejects any overhang that reaches a
    side trace or lies outside the lateral span of the first cross-section.
    The caller must independently require the whole body inside map_area.
    """
    if len(left_bound)<2 or len(right_bound)<2:
        return None
    outside=body.difference(native)
    if outside.is_empty or outside.area<=0:
        return None
    left=[(float(p[0]),float(p[1]))for p in left_bound]
    right=[(float(p[0]),float(p[1]))for p in right_bound]
    left_side=LineString(left);right_side=LineString(right)
    left0,right0=left[0],right[0]
    cap=(left0[0]-right0[0],left0[1]-right0[1])
    cap_length2=cap[0]*cap[0]+cap[1]*cap[1]
    if not math.isfinite(cap_length2) or cap_length2<=epsilon*epsilon:
        return None
    cap_length=math.sqrt(cap_length2)
    cap_center=((left0[0]+right0[0])*.5,(left0[1]+right0[1])*.5)
    vehicle_forward=(math.cos(start_pose[2]),math.sin(start_pose[2]))
    cap_station=((cap_center[0]-start_pose[0])*vehicle_forward[0]+
                 (cap_center[1]-start_pose[1])*vehicle_forward[1])
    body_stations=[((x-start_pose[0])*vehicle_forward[0]+
                    (y-start_pose[1])*vehicle_forward[1])
                   for x,y in _geometry_coordinates(body)]
    # Keep the cap within the physical current footprint and behind base_link;
    # a path beginning ahead of the vehicle cannot excuse a large native gap.
    if not body_stations or cap_station>epsilon or cap_station<min(body_stations)-epsilon:
        return None
    # The cap normal points forward into the path, independent of bound order.
    normal=(cap[1]/cap_length,-cap[0]/cap_length)
    if normal[0]*(next_pose[0]-cap_center[0])+normal[1]*(next_pose[1]-cap_center[1])<0:
        normal=(-normal[0],-normal[1])
    parts=list(_geometry_parts(outside))
    if not parts or any(part.distance(LineString([left0,right0]))>epsilon for part in parts):
        return None
    coords=[coordinate for part in parts for coordinate in _geometry_coordinates(part)]
    if not coords:
        return None
    stations=[];lateral=[]
    for x,y in coords:
        dx=x-cap_center[0];dy=y-cap_center[1]
        stations.append(dx*normal[0]+dy*normal[1])
        lateral.append(((x-right0[0])*cap[0]+(y-right0[1])*cap[1])/cap_length2)
    if max(stations)>epsilon or min(lateral)<-epsilon or max(lateral)>1.+epsilon:
        return None
    # If the outside area touches either longitudinal side trace, this is a
    # real Native side-boundary crossing, not the artificial end cap.
    left_clearance=outside.distance(left_side);right_clearance=outside.distance(right_side)
    if min(left_clearance,right_clearance)<=epsilon:
        return None
    return dict(outside_area_m2=round(outside.area,8),
        max_overhang_behind_start_cap_m=round(max(0.,-min(stations)),8),
        cap_lateral_fraction_min=round(min(lateral),8),
        cap_lateral_fraction_max=round(max(lateral),8),
        outside_to_left_side_m=round(left_clearance,8),
        outside_to_right_side_m=round(right_clearance,8))


def validate_swept_body(points,native,map_area,*,on_rejection=None,
                        open_start_bounds=None,on_start_cap_overhang=None):
    samples=[]
    for i,(a,b) in enumerate(zip(points,points[1:])):
        d=math.dist(a[:2],b[:2]);delta=(b[2]-a[2]+math.pi)%(2*math.pi)-math.pi
        if d>3:raise ValueError('path discontinuity')
        count=max(1,math.ceil(d/.1),math.ceil(abs(delta)/math.radians(.5)))
        for j in range(count+1):
            t=j/count;pose=(a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1]),a[2]+t*delta)
            body=Polygon(footprint(*pose))
            map_ok=map_area.covers(body);native_ok=native.covers(body)
            if (not native_ok and map_ok and i==0 and open_start_bounds is not None):
                left_bound,right_bound=open_start_bounds
                evidence=open_start_cap_overhang_evidence(
                    body,native,left_bound,right_bound,pose,b)
                if evidence is not None:
                    if on_start_cap_overhang:on_start_cap_overhang(pose,evidence)
                    samples.append(pose)
                    continue
            if not map_ok or not native_ok:
                if on_rejection:on_rejection(i,j,count,t,a,b,pose,body,map_ok,native_ok)
                raise ValueError('padded body outside native/map area')
            samples.append(pose)
    return tuple(samples)


def validate_current_path(path,current_pose,map_path):
    """Same weather map/native checks for a freshly bound Native current Path.

    Freshness, UUID, RTC, goal, scene, physical STOP and admission stay with caller.
    """
    from .drivable_area import drivable_area
    from .live_validation import yaw
    area,invalid,digest=drivable_area(map_path)
    if path.header.frame_id!='map' or len(path.points)<3:raise ValueError('native map-frame path required')
    if any(int(lid)in invalid for p in path.points for lid in p.lane_ids):raise ValueError('requested route contains invalid map polygon')
    native=Polygon([(p.x,p.y)for p in path.left_bound]+[(p.x,p.y)for p in reversed(path.right_bound)])
    if not native.is_valid:raise ValueError('invalid native bounds')
    cur=(current_pose.position.x,current_pose.position.y,yaw(current_pose))
    points=[(p.point.pose.position.x,p.point.pose.position.y,yaw(p.point.pose))for p in path.points]
    i=min(range(len(points)),key=lambda i:math.dist(points[i][:2],cur[:2]));points=[cur]+points[i+1:]
    samples=validate_swept_body(points,native,area)
    if len(samples)<2:raise ValueError('native forward path empty')
    return dict(native_and_map_pass=True,margin_m=.15,map_sha256=digest,samples=len(samples),final_pose=points[-1]),samples
