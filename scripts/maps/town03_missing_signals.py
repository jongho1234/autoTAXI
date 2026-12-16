"""Add the Town03 CARLA signals that the chord-heading matcher left out.

match_signal_lanelets.py compares a stop waypoint with the straight start-to-end
heading of a lanelet and drops the whole actor when one waypoint is unmatched or
two waypoints share a lanelet. Nine of the 38 actors were lost that way, so
Autoware drove through their stop lines without ever planning a stop. Here the
heading is taken from the centreline beside the waypoint and duplicate waypoints
on one lanelet are merged. Existing signals, coordinates and joins are unchanged.
"""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from match_signal_lanelets import inside

INVENTORY = Path(__file__).resolve().parents[2] / 'config/maps/town03_signal_inventory.json'
MIN_HEADING_COS = 0.95


def _tags(element):
    return {t.get('k'): t.get('v') for t in element.findall('tag')}


def _resample(points, count=40):
    steps = [0.0]
    for a, b in zip(points, points[1:]):
        steps.append(steps[-1] + math.dist(a, b))
    result, index = [], 0
    for k in range(count + 1):
        wanted = steps[-1] * k / count
        while index < len(points) - 2 and steps[index + 1] < wanted:
            index += 1
        ratio = (wanted - steps[index]) / max(1e-9, steps[index + 1] - steps[index])
        a, b = points[index], points[index + 1]
        result.append((a[0] + ratio * (b[0] - a[0]), a[1] + ratio * (b[1] - a[1])))
    return result


def _affine_fit(local, geographic):
    """Least-squares (x, y) -> (lat, lon), centred so the 2x2 solve is well conditioned."""
    count = len(local)
    mx, my = (sum(p[k] for p in local) / count for k in (0, 1))
    sxx = sum((p[0] - mx) ** 2 for p in local)
    syy = sum((p[1] - my) ** 2 for p in local)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in local)
    determinant = sxx * syy - sxy * sxy
    terms = []
    for k in (0, 1):
        mean = sum(g[k] for g in geographic) / count
        bx = sum((p[0] - mx) * (g[k] - mean) for p, g in zip(local, geographic))
        by = sum((p[1] - my) * (g[k] - mean) for p, g in zip(local, geographic))
        terms.append((mean, (bx * syy - by * sxy) / determinant, (by * sxx - bx * sxy) / determinant))

    def convert(x, y):
        return tuple(mean + a * (x - mx) + b * (y - my) for mean, a, b in terms)

    residual = max(abs(value - wanted) for p, g in zip(local, geographic)
                   for value, wanted in zip(convert(*p), g))
    if residual >= 1e-7:
        raise ValueError(f'Local-to-geographic fit is uncertain: {residual}')
    return convert


def road_lanelets(root):
    nodes = {n.get('id'): (float(_tags(n)['local_x']), float(_tags(n)['local_y']))
             for n in root.findall('node')}
    ways = {w.get('id'): [nodes[r.get('ref')] for r in w.findall('nd')] for w in root.findall('way')}
    result = {}
    for relation in root.findall('relation'):
        tags = _tags(relation)
        if tags.get('type') != 'lanelet' or tags.get('subtype') != 'road':
            continue
        bound = {m.get('role'): ways[m.get('ref')] for m in relation.findall('member')
                 if m.get('role') in ('left', 'right')}
        left, right = bound['left'], bound['right']
        result[int(relation.get('id'))] = dict(
            polygon=left + right[::-1],
            centre=[((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
                    for a, b in zip(_resample(left), _resample(right))])
    return result


def aligned_lanelets(stop, lanes):
    """All road lanelets containing the stop waypoint and locally following it."""
    yaw = -math.radians(stop['yaw'])
    forward = (math.cos(yaw), math.sin(yaw))
    point = (stop['location']['x'] - forward[0], -stop['location']['y'] - forward[1])
    found = []
    for lane_id, lane in lanes.items():
        if not inside(point, lane['polygon']):
            continue
        centre = lane['centre']
        index = min(range(len(centre)), key=lambda k: math.dist(centre[k], point))
        a, b = centre[max(0, index - 1)], centre[min(len(centre) - 1, index + 1)]
        cosine = ((b[0] - a[0]) * forward[0] + (b[1] - a[1]) * forward[1]) / math.dist(a, b)
        if cosine > MIN_HEADING_COS:
            found.append(lane_id)
    return sorted(found)


def add_missing_signals(data, manifest, inventory=INVENTORY):
    """Return the map bytes with the missing signals and the new manifest records."""
    inventory = json.loads(Path(inventory).read_text())
    root = ET.fromstring(data)
    lanes = road_lanelets(root)
    relations = {int(r.get('id')): r for r in root.findall('relation')}
    used = {int(e.get('id')) for e in root if e.get('id')}
    known = {str(s['opendrive_id']) for s in manifest['signals']}
    local, geographic = [], []
    for element in root.findall('node'):
        tags = _tags(element)
        local.append((float(tags['local_x']), float(tags['local_y'])))
        geographic.append((float(element.get('lat')), float(element.get('lon'))))
    convert = _affine_fit(local, geographic)

    def put(parent, tag, identifier, **tags):
        item = ET.SubElement(parent, tag, id=str(identifier), version='1')
        return item, [ET.SubElement(item, 'tag', k=k, v=str(v)) for k, v in tags.items()]

    def node(x, y, z, identifier):
        lat, lon = convert(x, y)
        item, _ = put(root, 'node', identifier, local_x=f'{x:.6f}', local_y=f'{y:.6f}', ele=f'{z:.6f}')
        item.set('lat', f'{lat:.12f}')
        item.set('lon', f'{lon:.12f}')
        return identifier

    def way(points, identifier, **tags):
        item, _ = put(root, 'way', identifier, **tags)
        for offset, reference in enumerate(points):
            item.insert(offset, ET.Element('nd', ref=str(reference)))
        return identifier

    records, unresolved = [], []
    for signal in inventory['signals']:
        name = str(signal['opendrive_id'])
        if name in known:
            continue
        groups = {}
        for stop in signal['stop_waypoints']:
            matched = tuple(aligned_lanelets(stop, lanes))
            if not matched:
                unresolved.append(dict(opendrive_id=name, x=stop['location']['x'], y=-stop['location']['y']))
                continue
            groups.setdefault(matched, stop)
        for index, (matched, stop) in enumerate(groups.items()):
            base = 970_000_000 + int(name) * 100 + index * 10
            if index > 9 or used & set(range(base, base + 10)):
                raise ValueError(f'Signal {name} id range collides with the map')
            position, yaw = stop['location'], -math.radians(stop['yaw'])
            nx, ny, half = -math.sin(yaw), math.cos(yaw), stop['width'] / 2
            x, y, z = position['x'], -position['y'], position['z']
            line = way([node(x + nx * half, y + ny * half, z, base),
                        node(x - nx * half, y - ny * half, z, base + 1)],
                       base + 2, type='stop_line', subtype='solid')
            box = min(signal['light_boxes'], key=lambda item:
                      (item['location']['x'] - x) ** 2 + (item['location']['y'] + y) ** 2)
            centre, extent = box['location'], box['extent']
            angle = math.radians(box['rotation']['yaw'])
            dx, dy = math.cos(angle) * extent['x'], math.sin(angle) * extent['x']
            low = centre['z'] - extent['z']
            light = way([node(centre['x'] - dx, -centre['y'] + dy, low, base + 3),
                         node(centre['x'] + dx, -centre['y'] - dy, low, base + 4)],
                        base + 5, type='traffic_light', subtype='red_yellow_green',
                        height=f"{2 * extent['z']:.6f}")
            regulatory, _ = put(root, 'relation', base + 9, type='regulatory_element', subtype='traffic_light')
            regulatory.insert(0, ET.Element('member', type='way', ref=str(line), role='ref_line'))
            regulatory.insert(1, ET.Element('member', type='way', ref=str(light), role='refers'))
            for lane_id in matched:
                relations[lane_id].insert(0, ET.Element('member', type='relation', ref=str(base + 9),
                                                        role='regulatory_element'))
            records.append(dict(opendrive_id=name, lanelet_id=matched[0], lanelet_ids=list(matched),
                                regulatory_element_id=base + 9, stop_line_id=line))
    order = {'node': 0, 'way': 1, 'relation': 2}
    root[:] = sorted(root, key=lambda item: order.get(item.tag, -1))
    return ET.tostring(root, encoding='UTF-8', xml_declaration=True), records, unresolved


def weld_shoulder_joints(data, tolerance_m=0.01):
    """Join consecutive shoulder lanelets whose outer bounds meet in two nodes.

    The halves are about 2 mm apart but use different node ids, so Lanelet2 sees
    a dead end and the goal planner cannot pull over across the joint. Only the
    outer (right) node is merged and only where the inner node is already shared,
    which leaves road connectivity and all coordinates untouched.
    """
    root = ET.fromstring(data)
    nodes = {n.get('id'): (float(_tags(n)['local_x']), float(_tags(n)['local_y']))
             for n in root.findall('node')}
    ways = {w.get('id'): w for w in root.findall('way')}
    ends = {}
    for relation in root.findall('relation'):
        if _tags(relation).get('subtype') != 'road_shoulder':
            continue
        bound = {m.get('role'): [r.get('ref') for r in ways[m.get('ref')].findall('nd')]
                 for m in relation.findall('member') if m.get('role') in ('left', 'right')}
        ends[relation.get('id')] = (bound['left'], bound['right'])
    merged = {}
    for left, right in ends.values():
        for next_left, next_right in ends.values():
            old, new = right[-1], next_right[0]
            if (left[-1] == next_left[0] and old != new
                    and math.dist(nodes[old], nodes[new]) <= tolerance_m):
                if old in merged or new in merged or old in merged.values():
                    raise ValueError(f'Ambiguous shoulder joint at node {old}')
                merged[old] = new
    for way in ways.values():
        for reference in way.findall('nd'):
            reference.set('ref', merged.get(reference.get('ref'), reference.get('ref')))
    return ET.tostring(root, encoding='utf-8', xml_declaration=True), len(merged)
