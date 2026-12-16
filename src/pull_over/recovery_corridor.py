"""Restore a previously accepted road corridor after a stationary weather STOP.

No geometry is extended or buffered. Native Planner must regenerate its Path;
all original native/map/scene/full padded-body checks remain mandatory.
"""
import math
from shapely.geometry import Polygon
from shapely.ops import unary_union
from .geometry import footprint
from .automatic_selection import pose_tuple


def original_corridor_for_stationary_recovery(original, destination, current_pose,
                                               stop_strategy, lanelets):
    if stop_strategy != 'MINIMUM_RISK_STOP':
        raise ValueError('ORIGINAL_CORRIDOR_SCOPE_REQUIRES_MINIMUM_RISK_STOP')
    if not original or not original.get('segments'):
        raise ValueError('ORIGINAL_ACCEPTED_CORRIDOR_UNAVAILABLE')
    goal=pose_tuple(original['goal_pose'])
    dy=(goal[2]-destination[2]+math.pi)%(2*math.pi)-math.pi
    if math.dist(goal[:2],destination[:2])>.001 or abs(dy)>.001:
        raise ValueError('ORIGINAL_CORRIDOR_GOAL_MISMATCH')
    ids={int(p['id']) for s in original['segments'] for p in s['primitives']}
    if not ids or not ids.issubset(lanelets):
        raise ValueError('ORIGINAL_CORRIDOR_NOT_IN_CURRENT_NATIVE_MAP')
    areas=[]
    for lid in ids:
        lane=lanelets[lid]
        if lane.attributes['subtype']!='road':
            raise ValueError('ORIGINAL_CORRIDOR_REQUIRES_ORDINARY_ROAD')
        area=Polygon([(p.x,p.y) for p in lane.leftBound]+[(p.x,p.y) for p in reversed(lane.rightBound)])
        if not area.is_valid or area.is_empty:
            raise ValueError('ORIGINAL_CORRIDOR_INVALID_MAP_GEOMETRY')
        areas.append(area)
    body=Polygon(footprint(*current_pose))
    if not unary_union(areas).covers(body):
        raise ValueError('CURRENT_PADDED_BODY_NOT_IN_ORIGINAL_CORRIDOR')
    return {'source_route_uuid':original['uuid']['uuid'],
            'lanelets':sorted(ids),'segments':original['segments'],
            'scope':'stationary original-road weather recovery',
            'native_path_regeneration_required':True,'drive_authorized':False}
