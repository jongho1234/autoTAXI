"""Terminal condition for isolated native path queries, not vehicle arrival."""
import math
import re


def arc_terminal_query_index(points, proposed_index, stop_index, arrival_distance):
    """Sample an already-published ARC terminal exactly in isolated replay.

    Stationary synthetic queries inside native th_arrived_distance can advance
    the stage before the next query reaches its endpoint. Include the remaining
    native points in this query interval instead. No interpolation shortcut,
    physical command, connection, or relaxed footprint tolerance is introduced.
    """
    if (stop_index is None or not math.isfinite(arrival_distance)
            or not 0 < arrival_distance <= 2
            or not 0 <= proposed_index <= stop_index < len(points)):
        return proposed_index
    remaining = sum(math.hypot(b['x']-a['x'], b['y']-a['y'])
                    for a, b in zip(points[proposed_index:stop_index],
                                    points[proposed_index+1:stop_index+1]))
    return stop_index if remaining < arrival_distance else proposed_index


def selected_arc_stop_index(path, evidence, route_uuid):
    """Locate a selected native ARC leg's stop, only for isolated pose queries.

    A published path may extend beyond its zero-speed leg-change point. Do
    not invent a connection or drive to that extension. Require the selected
    route UUID, native stage metadata and the next native leg's exact start.
    This does not validate geometry or authorize physical movement.
    """
    selected = evidence.get('modified_goal') or {}
    if selected.get('uuid') != route_uuid:
        return None
    goal = selected.get('pose', {}).get('position')
    if not goal:
        return None
    stage = None
    for marker in evidence.get('info', {}).get('markers', []):
        match = re.fullmatch(r'ARC_(?:FORWARD|BACKWARD) (\d+)/(\d+)', marker.get('text', ''))
        if marker.get('ns') == 'planner_type' and match:
            p = marker['pose']['position']
            if math.hypot(p['x']-goal['x'], p['y']-goal['y']) < .02:
                stage = tuple(map(int, match.groups()))
    if stage is None or not 0 <= stage[0] <= stage[1]:
        return None
    current, last = stage
    target = goal
    if current < last:
        markers = [m for m in evidence.get('debug', {}).get('markers', [])
                   if m.get('ns') == f'partial_path_{current+1}'
                   and m.get('action') == 0 and m.get('type') == 0]
        if not markers:
            return None
        target = min(markers, key=lambda m: m['id'])['pose']['position']
    for i, point in enumerate(path.get('points', [])):
        p = point['point']['pose']['position']
        if (abs(point['point']['longitudinal_velocity_mps']) < 1e-6
                and math.hypot(p['x']-target['x'], p['y']-target['y']) < .02):
            return i if i > 0 else None
    return None


def selected_endpoint_reached(endpoint, query, selected, route_uuid):
    if not selected or selected.get('uuid') != route_uuid:
        return False
    goal = selected.get('pose', {}).get('position')
    if not goal:
        return False
    return (math.hypot(endpoint['x']-goal['x'], endpoint['y']-goal['y']) < .02
            and math.hypot(query['x']-goal['x'], query['y']-goal['y']) < .02)
