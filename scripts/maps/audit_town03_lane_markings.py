#!/usr/bin/env python3
"""Read-only comparison of Town03 runtime markings and Lanelet2 boundaries.

Uses the actual CARLA static map; never ticks, changes weather, moves actors,
requests a Route, or edits an OSM. Rendered mesh appearance is not certified.
"""
import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
from time import perf_counter


def marking_style(name):
    return {'Broken': 'dashed', 'Solid': 'solid',
            'SolidSolid': 'solid_solid', 'BrokenBroken': 'dashed_dashed'}.get(name)


def position_and_yaw(line, fraction):
    lengths = [math.dist(a[:2], b[:2]) for a, b in zip(line, line[1:])]
    remaining = sum(lengths) * fraction
    for a, b, length in zip(line, line[1:], lengths):
        if length > 0 and remaining <= length:
            t = remaining / length
            return tuple(a[k] + t * (b[k] - a[k]) for k in range(3)), math.atan2(b[1]-a[1], b[0]-a[0])
        remaining -= length
    a, b = line[-2:]
    return line[-1], math.atan2(b[1]-a[1], b[0]-a[0])


def angle_error(a, b):
    return abs(math.atan2(math.sin(a-b), math.cos(a-b)))


def waypoint_key(waypoint):
    return waypoint.road_id, waypoint.section_id, waypoint.lane_id


def consistent_waypoint(carla_map, point, yaw, nearest, reference, anchors):
    """Resolve overlapping junction roads by independently established lane ID.

    A nearest-point lookup can jump between overlapping connector roads. A
    majority match across this lanelet must exist before trying the reference
    road. The replacement must still satisfy the original distance/heading
    bounds; this never broadens the spatial acceptance criteria.
    """
    if reference is None or waypoint_key(nearest) == reference:
        return nearest, 'NEAREST'
    candidates = anchors.get(reference, [])
    if not candidates:
        return nearest, 'NEAREST_UNRESOLVED'
    def error(w):
        return math.hypot(w.transform.location.x-point[0], w.transform.location.y+point[1])
    anchor = min(candidates, key=error)
    lo, hi = max(0.0, anchor.s-1.5), anchor.s+1.5
    best = anchor
    for _ in range(14):
        a, b = lo+(hi-lo)/3, hi-(hi-lo)/3
        wa = carla_map.get_waypoint_xodr(reference[0], reference[2], a)
        wb = carla_map.get_waypoint_xodr(reference[0], reference[2], b)
        ea = error(wa) if wa and waypoint_key(wa)==reference else math.inf
        eb = error(wb) if wb and waypoint_key(wb)==reference else math.inf
        if ea < error(best):
            best = wa
        if eb < error(best):
            best = wb
        if ea < eb:
            hi = b
        else:
            lo = a
    heading = angle_error(yaw, -math.radians(best.transform.rotation.yaw))
    if error(best) <= 1.0 and heading <= math.radians(30):
        return best, 'CONSISTENT_OPENDRIVE_LANE'
    return nearest, 'NEAREST_UNRESOLVED'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', required=True, type=Path)
    parser.add_argument('--live-map', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--spacing-m', type=float, default=2.0)
    args = parser.parse_args()
    if args.spacing_m <= 0:
        parser.error('spacing must be positive')
    import carla
    from dynamic_routing.lanelet_graph import LaneletGraph
    from dynamic_routing.road_network import roundabout_junctions
    began = perf_counter()
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(5)
    world = client.get_world()
    carla_map = world.get_map()
    if 'Town03' not in carla_map.name:
        raise ValueError('Town03 required; world left unchanged')
    args.output.mkdir(parents=True, exist_ok=True)
    xodr = carla_map.to_opendrive()
    (args.output/'runtime_Town03.xodr').write_text(xodr)
    graph = LaneletGraph(str(args.map))
    metadata = {}
    references = {}
    anchors = {}
    for wp in carla_map.generate_waypoints(1.0):
        anchors.setdefault(waypoint_key(wp), []).append(wp)
    for lane, line in graph.lines.items():
        votes = []
        for f in (.2,.35,.5,.65,.8):
            point, yaw = position_and_yaw(line, f)
            wp = carla_map.get_waypoint(carla.Location(x=point[0], y=-point[1], z=point[2]),
                project_to_road=True, lane_type=carla.LaneType.Driving)
            if (math.hypot(wp.transform.location.x-point[0],wp.transform.location.y+point[1]) <= 1.0
                    and angle_error(yaw,-math.radians(wp.transform.rotation.yaw)) <= math.radians(30)):
                votes.append(waypoint_key(wp))
        majority = Counter(votes).most_common(1)
        references[lane] = majority[0][0] if majority and majority[0][1]>=3 else None
        point, _ = position_and_yaw(line,.5)
        wp = carla_map.get_waypoint(carla.Location(x=point[0],y=-point[1],z=point[2]),
            project_to_road=True,lane_type=carla.LaneType.Driving)
        metadata[lane] = {'road': wp.road_id, 'junction': wp.junction_id if wp.is_junction else None}
    _, rings = roundabout_junctions(graph, metadata)
    ring_lanes = {lane for ring in rings for lane in ring['lanes']}
    # Include short circular segments omitted by the display fitter. Require
    # their complete geometry to stay within the detected ring's annulus.
    for ring in rings:
        radii = [math.dist(p[:2], ring['center'])
                 for lane in ring['lanes'] for p in graph.lines[lane]]
        low, high = min(radii)-1.0, max(radii)+1.0
        for lane, line in graph.lines.items():
            if all(low <= math.dist(p[:2], ring['center']) <= high for p in line):
                ring_lanes.add(lane)
        ring['annulus_m'] = [low, high]
        ring['angles'] = sorted(ring['angles'])
    rows = []
    for lane_id, lane in sorted(graph.lanelets.items()):
        line = graph.lines[lane_id]
        count = max(1, math.ceil(graph.lengths[lane_id]/args.spacing_m))
        for index in range(count):
            fraction = (index+.5)/count
            point, yaw = position_and_yaw(line, fraction)
            wp = carla_map.get_waypoint(carla.Location(x=point[0], y=-point[1], z=point[2]),
                project_to_road=True, lane_type=carla.LaneType.Driving)
            wp, identity_source = consistent_waypoint(carla_map, point, yaw, wp,
                references[lane_id], anchors)
            loc = wp.transform.location
            error = math.hypot(point[0]-loc.x, point[1]+loc.y)
            heading = math.degrees(angle_error(yaw, -math.radians(wp.transform.rotation.yaw)))
            matched = error <= 1.0 and heading <= 30.0
            for side in ('left', 'right'):
                bound = getattr(lane, side+'Bound')
                target = getattr(graph.routing, side)(lane)
                marking = getattr(wp, side+'_lane_marking')
                neighbor = getattr(wp, 'get_'+side+'_lane')()
                same_direction_driving = (neighbor is not None and
                    neighbor.lane_type == carla.LaneType.Driving and
                    angle_error(math.radians(wp.transform.rotation.yaw),
                                math.radians(neighbor.transform.rotation.yaw)) < math.pi/4)
                api_allowed = bool(wp.lane_change & getattr(carla.LaneChange, side.capitalize()))
                expected_style = marking_style(str(marking.type))
                tags = dict(bound.attributes)
                if expected_style is None:
                    render = 'SOURCE_UNSPECIFIED_OR_COMPOSITE'
                elif not tags.get('subtype'):
                    render = 'MISSING_OSM_STYLE'
                else:
                    render = 'MATCH' if tags['subtype'] == expected_style else 'MISMATCH'
                native_allowed = target is not None
                legal_api = api_allowed and same_direction_driving
                # The requested roundabout policy prohibits lateral changes
                # even where the CARLA metadata describes a broken line.
                policy_allowed = legal_api and lane_id not in ring_lanes
                conflict = None
                if matched and native_allowed and expected_style in ('solid', 'solid_solid'):
                    conflict = 'NATIVE_CHANGE_ACROSS_SOLID'
                elif matched and native_allowed and not legal_api:
                    conflict = 'NATIVE_CHANGE_NOT_ALLOWED_BY_CARLA'
                elif matched and native_allowed and lane_id in ring_lanes:
                    conflict = 'ROUNDABOUT_POLICY_VIOLATION'
                elif matched and not native_allowed and legal_api:
                    conflict = ('CONSERVATIVE_ROUNDABOUT_BLOCK' if lane_id in ring_lanes
                                else 'CARLA_ALLOWED_NATIVE_BLOCKED')
                rows.append(dict(lanelet_id=lane_id, side=side, way_id=int(bound.id),
                    fraction=round(fraction,6), x=point[0], y=point[1],
                    carla_road_id=wp.road_id, carla_lane_id=wp.lane_id, carla_s=wp.s,
                    is_junction=wp.is_junction, roundabout=lane_id in ring_lanes,
                    match_error_m=error, heading_error_deg=heading, matched=matched,
                    waypoint_identity_source=identity_source,
                    carla_marking=str(marking.type), carla_marking_permission=str(marking.lane_change),
                    carla_lane_change=str(wp.lane_change), carla_neighbor_driving=same_direction_driving,
                    carla_allowed=legal_api, policy_allowed=policy_allowed,
                    osm_type=tags.get('type','UNSPECIFIED'), osm_subtype=tags.get('subtype','UNSPECIFIED'),
                    osm_change_left=tags.get('lane_change:left','UNSPECIFIED'),
                    osm_change_right=tags.get('lane_change:right','UNSPECIFIED'),
                    native_allowed=native_allowed, native_target=int(target.id) if target else None,
                    render_result=render if matched else 'UNMATCHED',
                    permission_result=conflict or ('MATCH' if matched else 'UNMATCHED')))
    def save_csv(name, selected):
        with (args.output/name).open('w') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader(); writer.writerows(selected)
    save_csv('boundary_samples.csv', rows)
    save_csv('roundabout_samples.csv', [r for r in rows if r['roundabout']])
    save_csv('mismatches.csv', [r for r in rows if r['matched'] and
        (r['render_result'] in ('MISMATCH','MISSING_OSM_STYLE') or
         r['permission_result'] not in ('MATCH','CONSERVATIVE_ROUNDABOUT_BLOCK'))])
    matched = [r for r in rows if r['matched']]
    solid_risks = [r for r in matched if r['permission_result']=='NATIVE_CHANGE_ACROSS_SOLID']
    summary = dict(scope='READ-ONLY STATIC MAP/ROUTING AUDIT; NOT DRIVING OR RENDERED-MESH VALIDATION',
        carla_map=carla_map.name, world_id=world.id, map_path=str(args.map),
        map_sha256=hashlib.sha256(args.map.read_bytes()).hexdigest(),
        runtime_xodr_sha256=hashlib.sha256(xodr.encode()).hexdigest(),
        road_lanelets=len(graph.lanelets), unique_boundary_ways=len({r['way_id'] for r in rows}),
        spacing_m=args.spacing_m, samples=len(rows), matched_samples=len(matched),
        unmatched_samples=len(rows)-len(matched),
        rendering=dict(Counter(r['render_result'] for r in rows)),
        permissions=dict(Counter(r['permission_result'] for r in rows)),
        solid_change_risk_pairs=sorted({(r['lanelet_id'],r['native_target'],r['way_id']) for r in solid_risks}),
        roundabout=dict(rings=rings, lanelets=sorted(ring_lanes),
            source_markings=dict(Counter(r['carla_marking'] for r in matched if r['roundabout'])),
            native_lateral_edges=sorted({(r['lanelet_id'],r['native_target']) for r in rows if r['roundabout'] and r['native_allowed']})),
        elapsed_s=perf_counter()-began)
    if args.live_map:
        live = LaneletGraph(str(args.live_map))
        lateral = lambda g: {(i, int(n.id)) for i,l in g.lanelets.items()
            for n in (g.routing.left(l),g.routing.right(l)) if n is not None}
        summary['live_map'] = dict(path=str(args.live_map),
            sha256=hashlib.sha256(args.live_map.read_bytes()).hexdigest(),
            same_lateral_routing=lateral(graph)==lateral(live))
    (args.output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary))


if __name__ == '__main__':
    main()
