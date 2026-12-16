"""Road nodes/edges for teaching; lanelet details remain a separate display."""
import math
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
from dynamic_routing.road_network import road_sequence, sample_line, display_route_sections
from dynamic_routing.route_geometry import route_lines

NORMAL = (0.30, 0.33, 0.36)
NODE = (0.76, 0.79, 0.83)
ROUTE = (0.05, 0.95, 0.15)
CONGESTED = (1.0, 0.48, 0.05)
BLOCKED = (1.0, 0.08, 0.08)
ALTERNATIVE = (1.0, 0.85, 0.08)
EGO = (0.08, 0.45, 1.0)
GOAL = (0.8, 0.15, 1.0)
LABEL = (1.0, 1.0, 1.0)


def color(rgb):
    return ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0)


def clear(frame_id, stamp):
    marker = Marker()
    marker.header.frame_id, marker.header.stamp = frame_id, stamp
    marker.action = Marker.DELETEALL
    return marker


def line_marker(edge_id, coords, rgb, width, stamp, namespace, height):
    marker = Marker()
    marker.header.frame_id, marker.header.stamp = 'map', stamp
    marker.ns, marker.id = namespace, int(edge_id)
    marker.type, marker.action = Marker.LINE_STRIP, Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.scale.x, marker.color = width, color(rgb)
    marker.points = [Point(x=float(x), y=float(y), z=float(z + height)) for x, y, z in coords]
    return marker


def point_marker(marker_id, xy, rgb, stamp, namespace, size=10.0):
    marker = Marker()
    marker.header.frame_id, marker.header.stamp = 'map', stamp
    marker.ns, marker.id = namespace, int(marker_id)
    marker.type, marker.action = Marker.SPHERE, Marker.ADD
    marker.pose.position = Point(x=float(xy[0]), y=float(xy[1]), z=float(xy[2]) + 3.0 if len(xy) > 2 else 3.0)
    marker.pose.orientation.w = 1.0
    marker.scale.x = marker.scale.y = marker.scale.z = size
    marker.color = color(rgb)
    return marker


def _text(marker_id, label, xyz, size, rgb, stamp, namespace):
    marker = Marker()
    marker.header.frame_id, marker.header.stamp = 'map', stamp
    marker.ns, marker.id = namespace, int(marker_id)
    marker.type, marker.action = Marker.TEXT_VIEW_FACING, Marker.ADD
    marker.pose.position = Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
    marker.pose.orientation.w = 1.0
    marker.scale.z, marker.color, marker.text = size, color(rgb), label
    return marker


def road_color(lane_id, costs):
    if lane_id in costs.blocked:
        return BLOCKED
    if lane_id in costs.congested() or lane_id in costs.partial_obstacles:
        return CONGESTED
    return NORMAL


def edge_color(edge, costs):
    colors = [road_color(lane, costs) for lane in edge.get('state_lanelets', edge['lanelets'])]
    return BLOCKED if BLOCKED in colors else CONGESTED if CONGESTED in colors else NORMAL


def graph_markers(graph, costs, stamp, view=None):
    markers = [clear('map', stamp)]
    if view is None:
        for lane, coords in graph.lines.items():
            markers.append(line_marker(lane, coords, road_color(lane, costs), 0.7,
                                       stamp, 'lanelet_graph', 0.5))
    else:
        for edge_id, edge in view['edges'].items():
            rgb = edge_color(edge, costs)
            markers.append(line_marker(edge_id, edge['line'], rgb,
                                       3.8 if rgb != NORMAL else 1.5,
                                       stamp, 'road_edges', 0.5))
            if len(edge['directions']) == 1:
                markers.append(direction_arrow(edge_id, edge, rgb, stamp))
        for node_id, point in view['nodes'].items():
            hidden = view.get('junctions', {}).get(node_id, {}).get('lanelets', [])
            rgb = edge_color({'lanelets': hidden}, costs) if hidden else NORMAL
            markers.append(point_marker(node_id, point, NODE if rgb == NORMAL else rgb,
                                        stamp, 'road_nodes', 5.5))
    return MarkerArray(markers=markers)


def route_markers(graph, costs, path, ego_xy, goal_xy, stamp, view=None):
    markers = [clear('map', stamp)]
    if view is None:
        for lane in path:
            rgb = road_color(lane, costs)
            markers.append(line_marker(lane, graph.lines[lane], ROUTE if rgb == NORMAL else rgb,
                                       2.5, stamp, 'lanelet_route', 1.0))
    else:
        seen = set()
        for visit, item in enumerate(route_lines(graph, view, path, costs, ego_xy, goal_xy)):
            edge_id = item['edge']
            marker_id = edge_id if edge_id not in seen else 100000+visit
            seen.add(edge_id)
            rgb = edge_color(view['edges'][edge_id], costs)
            markers.append(line_marker(marker_id, item['line'], ROUTE if rgb == NORMAL else rgb,
                                       3.6, stamp, 'optimal_road', 1.0))
    for marker_id, xy, rgb, text in ((1, ego_xy, EGO, 'Here'), (2, goal_xy, GOAL, 'GOAL')):
        if xy is not None:
            markers.append(point_marker(marker_id, xy, rgb, stamp, 'end_points'))
            markers.append(_text(marker_id, text, (xy[0], xy[1] + 9, 5.0),
                                 10.0, rgb, stamp, 'end_labels'))
    return MarkerArray(markers=markers)


def alternative_markers(graph, path, stamp, view=None, optimal=(), costs=None,
                        start_xy=None, goal_xy=None):
    """Yellow marks different roads; shared roads remain green regardless of lane."""
    markers = [clear('map', stamp)]
    if not path:
        return MarkerArray(markers=markers)
    highlighted = (route_edges(graph, view, path, costs) - route_edges(graph, view, optimal, costs)
                   if view else set(path) - set(optimal))
    lines = [(item['edge'], item['line']) for item in
             route_lines(graph, view, path, costs, start_xy, goal_xy)
             if item['edge'] in highlighted] if view else [
                 (lane, graph.lines[lane]) for lane in path if lane in highlighted]
    display_lines = dict(lines)
    for edge_id, coords in lines:
        display_lines[edge_id] = coords
        marker = line_marker(edge_id, [], ALTERNATIVE, 3.0, stamp, 'alternative_roads', 1.2)
        marker.type = Marker.LINE_LIST
        if costs and view:
            rgb = edge_color(view['edges'][edge_id], costs)
            # The orange solid graph underneath carries congestion state.
            marker.color = color(BLOCKED if rgb == BLOCKED else ALTERNATIVE)
        marker.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2] + 1.2))
                         for p in dashed_line(coords)]
        markers.append(marker)
    if view and 'region_lanes' in view:
        # Preserve ordered visits: a valid detour may use opposite lanes of one road.
        visits = {}
        for index, part in enumerate(display_route_sections(graph, view, path, costs)):
            edge_id = part['edge']
            if edge_id not in highlighted:
                continue
            edge = view['edges'][edge_id]
            if costs and edge_color(edge, costs) == BLOCKED:
                continue
            coords = display_lines[edge_id]
            directions = [d for d in edge['directions']
                          if set(d['entries']) & set(part['lanelets'])]
            if len(directions) == 1:
                forward = directions[0]['from'] == edge['nodes'][0]
                middle = sample_line(coords, .5)
                j, _, _ = _project_on_line(edge['line'], middle)
                _, tangent = line_midpoint(coords)
                if sum((edge['line'][j+1][a]-edge['line'][j][a])*tangent[a]
                       for a in (0, 1)) < 0:
                    forward = not forward
            else:
                lane = next((l for l in part['lanelets'] if l in edge['lanelets']), None)
                if lane is None:
                    continue
                actual = graph.lines[lane]
                mid = sample_line(actual, .5)
                j, _, _ = _project_on_line(coords, mid)
                forward = sum((coords[j+1][a]-coords[j][a]) *
                              (actual[-1][a]-actual[0][a]) for a in (0, 1)) >= 0
            key = (edge_id, forward)
            if key in visits:
                continue
            visits[key] = True
            # Opposing visits get separate positions on the same representative line.
            fraction = .35 if forward else .65
            a, b = sample_line(coords, fraction-.06), sample_line(coords, fraction+.06)
            if not forward:
                a, b = b, a
            arrow = line_marker(index, [a, b], ALTERNATIVE, .9,
                                stamp, 'alternative_directions', 2.0)
            arrow.type = Marker.ARROW
            arrow.scale.y, arrow.scale.z = 3.0, 3.5
            markers.append(arrow)
    return MarkerArray(markers=markers)


def dashed_line(coords, dash=5.5, period=9.0):
    """LINE_LIST pairs along the polyline, including bends inside each dash."""
    points, distance = [], 0.0
    for a, b in zip(coords, coords[1:]):
        length = math.dist(a[:2], b[:2])
        if length <= 1e-9:
            continue
        for cycle in range(math.floor(distance/period), math.floor((distance+length)/period)+1):
            start = max(distance, cycle*period)
            end = min(distance+length, cycle*period+dash)
            if end > start:
                points.extend(tuple(a[axis]+t*(b[axis]-a[axis]) for axis in range(3))
                              for t in ((start-distance)/length, (end-distance)/length))
        distance += length
    return points


def route_edges(graph, view, path, costs):
    if 'region_lanes' not in view:
        return set(road_sequence(path, view))
    return {item['edge'] for item in display_route_sections(graph, view, path, costs)
            if item['edge'] is not None}


def direction_arrow(edge_id, edge, rgb, stamp):
    coords = edge['line']
    if edge['directions'][0]['from'] != edge['nodes'][0]:
        coords = list(reversed(coords))
    a, b = sample_line(coords, .36), sample_line(coords, .60)
    marker = line_marker(edge_id, [a, b], NODE if rgb == NORMAL else rgb,
                         .8, stamp, 'directions', 2.0)
    marker.type = Marker.ARROW
    marker.scale.y, marker.scale.z = 2.7, 3.2
    return marker


def road_cost_markers(view, values, stamp, contributions=(), config=None, alternative_contributions=(), endpoints=()):
    """Mean directional road costs; actual route totals are separate."""
    config = config or {}
    markers, occupied = [clear('map', stamp)], []
    xs, ys = [p[0] for p in view['nodes'].values()], [p[1] for p in view['nodes'].values()]
    occupied.extend([((min(xs)+max(xs))/2, max(ys)+27, 300, 28),
                     ((min(xs)+max(xs))/2, min(ys)-32, 400, 50)])
    occupied.extend((xy[0],xy[1]+9,40,18) for xy in endpoints if xy is not None)
    def aggregate(parts):
        result = {}
        for item in parts:
            if item['edge'] is not None:
                sums = result.setdefault(item['edge'], {name: 0.0 for name in
                    ('base', 'transition', 'congestion', 'obstacle', 'total')})
                for name in sums:
                    sums[name] += item.get(name, 0.0)
        return result
    chosen, alternate = aggregate(contributions), aggregate(alternative_contributions)
    order = sorted(view['edges'], key=lambda edge: (not values[edge]['affected_lanelets'],
                                                   edge not in chosen, not (edge in chosen and view['edges'][edge].get('ring_sector')),
                                                   edge not in alternate, edge))
    size = config.get('label_size_m', 9.0)
    for edge_id in order:
        point, tangent = line_midpoint(view['edges'][edge_id]['line'])
        edge = values[edge_id]
        label = f'Road {edge_id}\nAvg: {display_average_cost(edge)}'
        width = max(len(line) for line in label.splitlines())*size*.55
        height = len(label.splitlines())*size*1.2
        position = None
        for offset in (10, -10, 20, -20, 30, -30):
            candidate = (point[0]-tangent[1]*offset, point[1]+tangent[0]*offset, point[2]+5)
            if any(abs(candidate[0]-x) < (width+w)/2+3 and abs(candidate[1]-y) < (height+h)/2+3
                   for x,y,w,h in occupied):
                continue
            if any(abs(candidate[0]-p[0]) < width/2+4 and abs(candidate[1]-p[1]) < height/2+4
                   for p in view['nodes'].values()):
                continue
            position = candidate
            break
        if position is None:
            continue  # Every cost and full breakdown remains in JSON / `roads`.
        occupied.append((*position[:2], width, height))
        rgb = BLOCKED if edge['blocked'] else CONGESTED if edge['affected_lanelets'] else LABEL
        markers.append(_text(edge_id, label, position, size, rgb, stamp, 'road_costs'))
    return MarkerArray(markers=markers)


def cost_label_markers(view, total_cost, alternative_cost, stamp, route_available,
                       route_status="NO ROUTE", alternative_status="NO ALTERNATIVE ROUTE"):
    # Clear the old map text. The existing RViz display renders the two Korean
    # route totals in Qt: Ogre's marker font does not contain Korean glyphs.
    return MarkerArray(markers=[clear('map', stamp)])


def display_average_cost(value):
    """Arithmetic mean across directions; never hide an unavailable direction."""
    totals = [d['total'] for d in value['directions']]
    if not totals or any(v is None or not math.isfinite(v) for v in totals):
        return 'INF (BLOCKED)' if value['blocked'] else 'INF (direction unavailable)'
    return f'{sum(totals) / len(totals):.1f}'


def road_hover_info(view, values, contributions):
    """Display mean only; route totals retain their original directed costs."""
    return {'roads': [{'id': edge_id, 'total': display_average_cost(values[edge_id]),
                       'line': edge['line']} for edge_id, edge in view['edges'].items()]}


def line_midpoint(coords):
    point = sample_line(coords, 0.5)
    a, b = sample_line(coords, 0.49), sample_line(coords, 0.51)
    length = max(math.dist(a[:2], b[:2]), 1e-6)
    return point, ((b[0] - a[0]) / length, (b[1] - a[1]) / length)


def _project_on_line(coords, xy):
    best = (math.inf, 0, coords[0], 0.0)
    for index, (a,b) in enumerate(zip(coords, coords[1:])):
        dx,dy = b[0]-a[0], b[1]-a[1]
        length2 = dx*dx+dy*dy
        fraction = max(0.,min(1.,((xy[0]-a[0])*dx+(xy[1]-a[1])*dy)/length2)) if length2 else 0.
        point = tuple(a[axis]+fraction*(b[axis]-a[axis]) for axis in range(3))
        candidate = (math.dist(point[:2],xy[:2]),index,point,fraction)
        if candidate[0] < best[0]:
            best = candidate
    return best[1],best[2],best[3]


def selected_line(graph, view, edge_id, path, costs, start_xy, goal_xy):
    """Do not highlight the untraveled part of a merged first/last road."""
    coords = list(view['edges'][edge_id]['line'])
    parts = display_route_sections(graph,view,path,costs) if 'region_lanes' in view else []
    first = next((p['edge'] for p in parts if p['edge'] is not None),None)
    last = next((p['edge'] for p in reversed(parts) if p['edge'] is not None),None)
    if edge_id not in (first,last) or not path:
        return coords
    pose = start_xy if edge_id == first else goal_xy
    lane = path[0] if edge_id == first else path[-1]
    if pose is None:
        return coords
    index,_,_ = _project_on_line(coords,pose)
    tangent = (coords[index+1][0]-coords[index][0],coords[index+1][1]-coords[index][1])
    actual = (graph.lines[lane][-1][0]-graph.lines[lane][0][0],
              graph.lines[lane][-1][1]-graph.lines[lane][0][1])
    if tangent[0]*actual[0]+tangent[1]*actual[1] < 0:
        coords.reverse()
    if edge_id == first and start_xy is not None:
        index,point,_ = _project_on_line(coords,start_xy)
        coords = [point]+coords[index+1:]
    if edge_id == last and goal_xy is not None and len(coords)>1:
        index,point,_ = _project_on_line(coords,goal_xy)
        coords = coords[:index+1]+[point]
    return coords
