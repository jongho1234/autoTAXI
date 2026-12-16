"""Ordered road polylines shared by the embedded panel and ROS markers.

Geometry is a projection of a validated directed lanelet witness, not a driving
trajectory. No map tags or Lanelet2 connections are synthesized here.
"""
import math


def project(line, xy):
    """Return distance, arc station, segment index and projected point."""
    walked, best = 0.0, None
    for i, (a, b) in enumerate(zip(line, line[1:])):
        dx, dy = b[0]-a[0], b[1]-a[1]
        length = math.hypot(dx, dy)
        f = max(0., min(1., ((xy[0]-a[0])*dx+(xy[1]-a[1])*dy)/length**2)) if length else 0.
        point = tuple(a[k]+f*(b[k]-a[k]) for k in range(len(a)))
        value = (math.hypot(point[0]-xy[0], point[1]-xy[1]), walked+f*length, i, point)
        if best is None or value[0] < best[0]:
            best = value
        walked += length
    return best


def length(line):
    return sum(math.dist(a[:2], b[:2]) for a, b in zip(line, line[1:]))


def slice_line(line, begin, end):
    """Clip by directed arc station, retaining all intervening vertices."""
    if len(line) < 2 or end <= begin+1e-8:
        return []
    result, station = [], 0.
    for a, b in zip(line, line[1:]):
        size = math.dist(a[:2], b[:2])
        if size and station+size > begin and station < end:
            lo, hi = max(0., (begin-station)/size), min(1., (end-station)/size)
            for f in (lo, hi):
                p = tuple(a[k]+f*(b[k]-a[k]) for k in range(len(a)))
                if not result or math.dist(result[-1][:2], p[:2]) > 1e-8:
                    result.append(p)
        station += size
    return result if len(result) >= 2 else []


def route_lines(graph, view, path, costs, start_xy, goal_xy):
    from dynamic_routing.road_network import display_route_sections, route_contributions
    from types import SimpleNamespace
    if costs is None:
        costs = SimpleNamespace(blocked=set(),components=lambda lane:(0.,0.))
    sections = (display_route_sections(graph, view, path, costs) if 'region_lanes' in view
                else route_contributions(graph,view,path,costs))
    parts = [p for p in sections if p['edge'] is not None]
    result = []
    for index, part in enumerate(parts):
        edge = part['edge']
        line = [tuple(p) for p in view['edges'][edge]['line']]
        if len(line) < 2:
            continue
        members = [lane for lane in part['lanelets'] if lane in graph.lines and
                   view['lane_to_edge'].get(lane) == edge]
        if not members:
            members = [lane for lane in part['lanelets'] if lane in graph.lines]
        if not members:
            continue
        witness = graph.lines[members[0]]
        middle = max(0, (len(witness)-2)//2)
        a, b = witness[middle:middle+2]
        q = project(line, a)
        if q is None:
            continue
        c, d = line[q[2]:q[2]+2]
        if (d[0]-c[0])*(b[0]-a[0])+(d[1]-c[1])*(b[1]-a[1]) < 0:
            line.reverse()
        begin, end = 0., length(line)
        if index == 0 and start_xy is not None:
            begin = project(line, start_xy)[1]
        if index == len(parts)-1 and goal_xy is not None:
            end = project(line, goal_xy)[1]
        clipped = slice_line(line, begin, end)
        if clipped:
            result.append({'edge': edge, 'line': clipped, 'lanelets': part['lanelets']})
    return result
