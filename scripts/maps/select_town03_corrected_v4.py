"""Select audited v4 with its exact join and evidence-bound marking policy.

Keeps the signal manifest bound to the exact resulting map; never edits a source.
"""
import argparse
import hashlib
import math
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path
from select_town03_corrected_v2 import join_7473_to_1027
from town03_v4_markings import apply_overrides
from town03_missing_signals import add_missing_signals, weld_shoulder_joints
from town03_v4_roundabout import open_roundabout
from town03_v4_road_markings import (
    apply_verified_markings, apply_verified_lane_change_permissions,
    PLAN as ROAD_MARKING_PLAN)

BASE_SHA256 = '4aa0044faf8191f2bc82facbdef60ee6451efe38ce459a2e1e2d6554f8bef7d5'
CORRECTED_SHA256 = 'ccddb416058845e1019549eeda3ceb8d673c1bdc7ca894ce1c38ec3124fffa4a'
BASELINE_RUNTIME_SHA256 = '6d5fb4c06c6c9952626cdf8ef58967769e0543f2f9e8173d336d2d17120dcb05'
MARKED_RUNTIME_SHA256 = '1cd61d2b50907ebcc87584e4973fc18827564682fc2d139fe45179a802117b68'
RUNTIME_SHA256 = '034db9cde7fa58af1ae4f06e65950e6c728ecb95121d043b45d17ba11bf7dc85'
LANE_CHANGE_RUNTIME_SHA256 = '60523ebfc16aecb446d63fd89e1a5807ef8e238f1b3fca2cc33b0660a97e9a38'
# Same map plus the nine CARLA signals the original chord-heading match dropped.
SIGNAL_RUNTIME_SHA256 = '8048c4ccf21c4b5431a77849f9b8c3c22054b1eb3c5915df43f9d565683b09d1'
SHOULDER_RUNTIME_SHA256 = '72320cc0bcd9b4df89dab571741392d01950ab63f74f2e21175ad03a86ed07ec'
# Same map with the two ring lanes joined and the roundabout described to Autoware.
ROUNDABOUT_RUNTIME_SHA256 = 'c379d61e39a51ef0fb1ae7fb4159f4005de09852872d240e228697649440ebf0'
# Same map without the two collapsed shoulders that shadowed the real ones on road 52.
SHOULDER_CLEAN_RUNTIME_SHA256 = '160da91a563d5e09a34ec084f5cc70bd5feda3c4389c179fcac35278754cb775'
# Each collapsed lanelet reuses the whole road edge of the shoulder named beside it.
COLLAPSED_SHOULDERS = {'10208567': '10208639', '10208573': '10208705'}
SHORT_CHANGE_WAY = '2454'  # the line between 2460 and 2467
SHORT_CHANGE_RUNTIME_SHA256 = '119179adb3d2c14b039d6c51b4be51246298674c8ad9f505ca6306d2ed3d29d0'
MARKING_PLAN = Path(__file__).resolve().parents[2]/'config/maps/town03_v4_markings.json'

# CARLA-static-verified exact forward joins from the active corrected_v4 map
# audit. 1549->8337 is already applied separately above. Unverified connectors
# and lateral lane-change candidates remain excluded; the two road-11 lane
# continuations below each have their own OpenDRIVE and endpoint evidence.
VERIFIED_EXACT_FORWARD_JOINS = (
    (1013, 7338), (1013, 7512), (1041, 7663), (1293, 7677),
    (1549, 7971), (1563, 8524), (1563, 8608), (1577, 8900),
    (1591, 6358), (1591, 6616), (1605, 9987), (1647, 10245),
    (2383, 10703), (2411, 7730), (2425, 12582), (2439, 5779),
    (2453, 6211), (2467, 9148), (2523, 5547), (2721, 12965),
    (2863, 12707), (3784, 10158), (3812, 11105), (4290, 11194),
    (4768, 5726), (4796, 13211), (5547, 4796), (5712, 2509),
    (5740, 4290), (5930, 2467), (6111, 2425), (6399, 1577),
    (6493, 1577), (7622, 1013), (7730, 1041), (7889, 2397),
    (8378, 1563), (8524, 2721), (8643, 1549), (8859, 1591),
    (9010, 2721), (9987, 3812), (10144, 1619), (10172, 3410),
    (10292, 1675), (10352, 10306), (10662, 2411), (10940, 2369),
    (11180, 4768), (11322, 2863), (12448, 12394), (13341, 4782),
    (930000032, 7293),
)

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def drop_collapsed_shoulders(data):
    """Remove shoulders that share the road edge of a complete neighbour.

    They came from the 0.2 m CARLA road 51: the inner bound is road 52's whole
    30.9 m edge, the outer one a stub. Autoware looks a shoulder up by that edge,
    took the stub and never started pulling over beside lanelet 2812.
    """
    root = ET.fromstring(data)
    bounds = {relation.get('id'): {m.get('role'): m.get('ref') for m in relation.findall('member')}
              for relation in root.findall('relation')}
    for stub, real in COLLAPSED_SHOULDERS.items():
        if bounds[stub]['left'] != bounds[real]['left']:
            raise ValueError(f'Shoulders {stub}/{real} no longer share a road edge')
        data, count = re.subn(rb'\s*<relation id="' + stub.encode() + rb'".*?</relation>', b'', data, flags=re.S)
        if count != 1:
            raise ValueError(f'Cannot isolate shoulder {stub}; map left unchanged')
    return data


def close_short_lane_change(data):
    """Forbid changing lanes between 2460 and 2467, 7.5 m before 2467 turns off.

    A change needs about 25 m. Native routes used it to reach 9148 and the car
    then waited at the junction for ever. The lanes after it stay open.
    """
    pattern = rb'<way id="' + SHORT_CHANGE_WAY.encode() + rb'".*?</way>'
    ways = re.findall(pattern, data, flags=re.S)
    if len(ways) != 1 or ways[0].count(b'v="dashed"') != 1 or ways[0].count(b'v="yes"') != 2:
        raise ValueError('Short lane-change boundary differs; map left unchanged')
    closed = ways[0].replace(b'v="dashed"', b'v="solid"').replace(b'v="yes"', b'v="no"')
    return data.replace(ways[0], closed)


def join_roundabout_entry(data):
    """Restore CARLA-verified entry/section forward connections.

    This join was already known to dynamic_routing.map_repairs, but only
    applied to its private display graph. Native MissionPlanner needs it too.
    No physical coordinate, marking or lateral permission changes.
    """
    root = ET.fromstring(data)
    nodes = {n.get('id'):n for n in root.findall('node')}
    signature = lambda n: ({k:v for k,v in n.attrib.items() if k!='id'},
        {t.get('k'):t.get('v') for t in n.findall('tag')})
    # 10366 -> 10416 is the next OpenDRIVE lane-section boundary on road
    # 1197/-4. Both are normal forward continuations, not lateral changes.
    # 12132 -> 12078 continues the outer exit on CARLA road 1684. Losing
    # this edge forces a lane change on the short approach before the circle
    # instead of allowing the long dashed exit lane 2383 -> 2376.
    for duplicate,canonical,count in [
        ('1700','1692',1), ('10357','10365',2), ('12075','12067',1)
    ]:
        if signature(nodes[duplicate])!=signature(nodes[canonical]):
            raise ValueError('Roundabout endpoints differ; map left unchanged')
        old=f'<nd ref="{duplicate}"'.encode()
        if data.count(old)!=count:
            raise ValueError('Unexpected roundabout entry references; map left unchanged')
        data=data.replace(old,f'<nd ref="{canonical}"'.encode())
    return data


def join_outer_road_continuation(data):
    """Join the CARLA-verified outer-lane continuation 8049 -> 1563.

    Only the terminal node reference of lanelet 8049's left boundary is
    canonicalized. The coincident source node is also used by an unrelated
    boundary, so a global node replacement would create unintended topology.
    This is a forward continuation, not a lane-change permission.
    """
    root = ET.fromstring(data)
    nodes = {n.get('id'): n for n in root.findall('node')}
    ways = {w.get('id'): w for w in root.findall('way')}
    relations = {r.get('id'): r for r in root.findall('relation')}

    def signature(node):
        return ({k: v for k, v in node.attrib.items() if k != 'id'},
                [(t.get('k'), t.get('v')) for t in node.findall('tag')])

    if signature(nodes['1560']) != signature(nodes['1552']):
        raise ValueError('Outer continuation endpoints differ; map left unchanged')
    refs = [nd.get('ref') for nd in ways['8012'].findall('nd')]
    if not refs or refs[-1] != '1560' or refs.count('1560') != 1:
        raise ValueError('Unexpected 8049 boundary endpoint references; map left unchanged')
    if sum(nd.get('ref') == '1560' for way in root.findall('way')
           for nd in way.findall('nd')) != 2:
        raise ValueError('Unexpected duplicate endpoint use; map left unchanged')
    # Verify this is the intended shared left-boundary continuation, with no
    # lateral or regulatory edits involved.
    members = lambda rel, role: [m.get('ref') for m in rel.findall('member')
                                 if m.get('type') == 'way' and m.get('role') == role]
    if members(relations['8049'], 'left') != ['8012'] or \
            members(relations['1563'], 'left') != ['1550']:
        raise ValueError('Outer continuation lanelet boundaries changed; map left unchanged')

    match = re.search(rb'(<way id="8012"(?:\s|>).*?</way>)', data, flags=re.S)
    if not match or match.group(1).count(b'<nd ref="1560"') != 1:
        raise ValueError('Cannot isolate 8049 boundary endpoint; map left unchanged')
    updated = match.group(1).replace(b'<nd ref="1560"', b'<nd ref="1552"', 1)
    return data[:match.start(1)] + updated + data[match.end(1):]


def join_verified_1549_to_8337(data):
    """Restore the CARLA-verified forward connector from display edge 9.

    Lanelet 1549 reaches connector lanelet 8337 through an exactly coincident
    left-boundary endpoint. Only 8337's first reference is canonicalized;
    node 1548 is also used by another way, so global aliasing would alter
    unrelated topology. The matching right-boundary endpoint is already
    shared. This adds a longitudinal turn, not a lateral lane-change edge.
    """
    root = ET.fromstring(data)
    nodes = {node.get('id'): node for node in root.findall('node')}
    ways = {way.get('id'): way for way in root.findall('way')}
    relations = {relation.get('id'): relation for relation in root.findall('relation')}

    def boundary(lane_id, role):
        members = [member.get('ref') for member in relations[lane_id].findall('member')
                   if member.get('type') == 'way' and member.get('role') == role]
        if len(members) != 1:
            raise ValueError(f'Unexpected lanelet {lane_id} {role} boundary')
        return ways[members[0]]

    def signature(node):
        return ({key: value for key, value in node.attrib.items() if key != 'id'},
                [(tag.get('k'), tag.get('v')) for tag in node.findall('tag')])

    source_left = boundary('1549', 'left')
    target_left = boundary('8337', 'left')
    source_right = boundary('1549', 'right')
    target_right = boundary('8337', 'right')
    source_left_refs = [nd.get('ref') for nd in source_left.findall('nd')]
    target_left_refs = [nd.get('ref') for nd in target_left.findall('nd')]
    source_right_refs = [nd.get('ref') for nd in source_right.findall('nd')]
    target_right_refs = [nd.get('ref') for nd in target_right.findall('nd')]
    if not source_left_refs or not target_left_refs or not source_right_refs or not target_right_refs:
        raise ValueError('Unexpected empty 1549/8337 boundary')
    duplicate, canonical = target_left_refs[0], source_left_refs[-1]
    if (duplicate, canonical) != ('1548', '1540'):
        raise ValueError('Unexpected 1549->8337 left endpoint references')
    if signature(nodes[duplicate]) != signature(nodes[canonical]):
        raise ValueError('1549/8337 endpoints differ; map left unchanged')
    if source_right_refs[-1] != target_right_refs[0] or source_right_refs[-1] != '1547':
        raise ValueError('1549->8337 right boundary is no longer shared')
    if sum(nd.get('ref') == duplicate for way in root.findall('way')
           for nd in way.findall('nd')) != 2:
        raise ValueError('Unexpected duplicate endpoint references')

    way_id = next(member.get('ref') for member in relations['8337'].findall('member')
                   if member.get('type') == 'way' and member.get('role') == 'left')
    match = re.search(rb'(<way id="' + way_id.encode() + rb'"(?:\s|>).*?</way>)',
                      data, flags=re.S)
    if not match or match.group(1).count(b'<nd ref="1548"') != 1:
        raise ValueError('Cannot isolate lanelet 8337 left-boundary endpoint')
    updated = match.group(1).replace(b'<nd ref="1548"', b'<nd ref="1540"', 1)
    return data[:match.start(1)] + updated + data[match.end(1):]


def join_verified_exact_forward_links(data):
    """Canonicalize only endpoints for the audited forward joins.

    Every candidate was checked against CARLA Waypoint.next() and has exact
    coincident left/right boundaries. The scoped list excludes short synthetic
    connectors and every lateral lane-change candidate. Native Lanelet2
    regression tests assert the resulting routing-graph delta exactly.
    """
    root = ET.fromstring(data)
    nodes = {node.get('id'): node for node in root.findall('node')}
    ways = {way.get('id'): way for way in root.findall('way')}
    relations = {relation.get('id'): relation for relation in root.findall('relation')}
    aliases = {}

    def canonical(point):
        seen = set()
        while point in aliases:
            if point in seen:
                raise ValueError('Forward-join point alias cycle')
            seen.add(point)
            point = aliases[point]
        return point

    def boundary(lane_id, role):
        relation = relations.get(str(lane_id))
        members = ([] if relation is None else
                   [member.get('ref') for member in relation.findall('member')
                    if member.get('type') == 'way' and member.get('role') == role])
        if len(members) != 1 or members[0] not in ways:
            raise ValueError(f'Forward join {lane_id}: invalid {role} boundary')
        return ways[members[0]]

    def node_signature(node):
        return ({key: value for key, value in node.attrib.items() if key != 'id'},
                [(tag.get('k'), tag.get('v')) for tag in node.findall('tag')])

    for source, target in VERIFIED_EXACT_FORWARD_JOINS:
        source_left, target_left = boundary(source, 'left'), boundary(target, 'left')
        source_right, target_right = boundary(source, 'right'), boundary(target, 'right')
        pairs = (
            ([nd.get('ref') for nd in source_left.findall('nd')][-1:],
             [nd.get('ref') for nd in target_left.findall('nd')][:1]),
            ([nd.get('ref') for nd in source_right.findall('nd')][-1:],
             [nd.get('ref') for nd in target_right.findall('nd')][:1]),
        )
        for source_refs, target_refs in pairs:
            if len(source_refs) != 1 or len(target_refs) != 1:
                raise ValueError(f'Forward join {source}->{target}: empty boundary')
            first, second = int(source_refs[0]), int(target_refs[0])
            if str(first) not in nodes or str(second) not in nodes:
                raise ValueError(f'Forward join {source}->{target}: missing endpoint')
            if node_signature(nodes[str(first)]) != node_signature(nodes[str(second)]):
                raise ValueError(
                    f'Forward join {source}->{target}: endpoints differ ({first}/{second})')
            first, second = canonical(first), canonical(second)
            if first != second:
                aliases[max(first, second)] = min(first, second)

    pattern = re.compile(rb'(<nd\s+ref=")(\d+)(")')
    return pattern.sub(lambda match: match.group(1) +
                       str(canonical(int(match.group(2)))).encode() + match.group(3), data)


def add_road11_roundabout_connector(data):
    """Restore road 11/-4's omitted initial interval using audited endpoints.

    Lanelet 10447 ends at road 11 s=0.0. Lanelet 2548 starts at about s=0.128
    on the same road (road 11 is 0.162814 m long), then continues into road 35.
    OpenDRIVE's lane successor/predecessor relations preserve lane -4 forward.
    The 0.149 m Native connector uses only the four audited cross-section
    nodes and inherits unchanged solid/dashed, no-change boundary rules. Its
    orientation is source-to-target; no reverse or lateral link is introduced.
    """
    root = ET.fromstring(data)
    nodes = {node.get('id'): node for node in root.findall('node')}
    ways = {way.get('id'): way for way in root.findall('way')}
    relations = {relation.get('id'): relation for relation in root.findall('relation')}
    source_id, target_id = '10447', '2548'
    connector_id, left_way_id, right_way_id = '940000003', '940000001', '940000002'
    if source_id not in relations or target_id not in relations:
        raise ValueError('Road-11 connector source/target Lanelets are missing')
    if connector_id in relations or left_way_id in ways or right_way_id in ways:
        raise ValueError('Road-11 connector IDs already exist; map left unchanged')

    def members(relation):
        return {member.get('role'): member.get('ref') for member in relation.findall('member')
                if member.get('type') == 'way'}

    source, target = relations[source_id], relations[target_id]
    source_members, target_members = members(source), members(target)
    if set(source_members) != {'left', 'right'} or set(target_members) != {'left', 'right'}:
        raise ValueError('Unexpected road-11 connector boundary roles')
    expected_refs = {
        ('left', 'source'): ('10418', '10446'),
        ('left', 'target'): ('2543', '2545'),
        ('right', 'source'): ('10417', '10445'),
        ('right', 'target'): ('2542', '2544'),
    }
    for (side, endpoint), (way_id, node_id) in expected_refs.items():
        way = ways.get(way_id)
        refs = [] if way is None else [nd.get('ref') for nd in way.findall('nd')]
        actual = refs[-1] if endpoint == 'source' and refs else (refs[0] if refs else None)
        expected_way = source_members[side] if endpoint == 'source' else target_members[side]
        if way_id != expected_way or actual != node_id:
            raise ValueError(f'Unexpected road-11 {side} {endpoint} endpoint')

    def boundary_tags(way):
        return [(tag.get('k'), tag.get('v')) for tag in way.findall('tag')]

    left_source, left_target = ways[source_members['left']], ways[target_members['left']]
    right_source, right_target = ways[source_members['right']], ways[target_members['right']]
    if (boundary_tags(left_source) != boundary_tags(left_target) or
            boundary_tags(right_source) != boundary_tags(right_target)):
        raise ValueError('Road-11 boundary rules differ across the connector')
    if any(dict(boundary_tags(way)).get(key) != 'no'
           for way in (left_source, left_target, right_source, right_target)
           for key in ('lane_change', 'lane_change:left', 'lane_change:right')):
        raise ValueError('Road-11 connector boundaries do not preserve no-change rules')
    if [(tag.get('k'), tag.get('v')) for tag in source.findall('tag')] != \
            [(tag.get('k'), tag.get('v')) for tag in target.findall('tag')]:
        raise ValueError('Road-11 connector Lanelet attributes differ')

    def xy(node_id):
        node = nodes[node_id]
        tags = {tag.get('k'): tag.get('v') for tag in node.findall('tag')}
        return float(tags['local_x']), float(tags['local_y'])

    left_gap = math.dist(xy('10446'), xy('2545'))
    right_gap = math.dist(xy('10445'), xy('2544'))
    center_gap = math.dist(
        ((xy('10446')[0] + xy('10445')[0]) / 2,
         (xy('10446')[1] + xy('10445')[1]) / 2),
        ((xy('2545')[0] + xy('2544')[0]) / 2,
         (xy('2545')[1] + xy('2544')[1]) / 2),
    )
    # Guard against applying this evidence-bound repair to a different map.
    if not (0.07 <= left_gap <= 0.11 and 0.18 <= right_gap <= 0.24 and
            0.13 <= center_gap <= 0.20):
        raise ValueError('Road-11 endpoint geometry differs from audited connector')

    additions = []
    for way_id, start_node, end_node, template in (
            (left_way_id, '10446', '2545', left_source),
            (right_way_id, '10445', '2544', right_source)):
        lines = [f'<way id="{way_id}" visible="true" version="1">',
                 f'<nd ref="{start_node}" />', f'<nd ref="{end_node}" />']
        lines.extend(f'<tag k="{tag.get("k")}" v="{tag.get("v")}" />'
                     for tag in template.findall('tag'))
        lines.append('</way>')
        additions.append('\n  '.join(lines))
    relation_tags = [(tag.get('k'), tag.get('v')) for tag in source.findall('tag')]
    relation_lines = [f'<relation id="{connector_id}" visible="true" version="1">',
                      f'<member type="way" ref="{left_way_id}" role="left" />',
                      f'<member type="way" ref="{right_way_id}" role="right" />']
    relation_lines.extend(f'<tag k="{key}" v="{value}" />'
                          for key, value in relation_tags)
    relation_lines.append('</relation>')
    additions.append('\n  '.join(relation_lines))
    marker = b'</osm>'
    if data.count(marker) != 1:
        raise ValueError('Unexpected OSM document ending')
    block = ('\n  ' + '\n  '.join(additions) + '\n').encode('utf-8')
    return data.replace(marker, block + marker)


def add_road11_lane5_connector(data):
    """Restore the OpenDRIVE road 11/-5 continuation to Lanelet 2555.

    OpenDRIVE road 11/-5 is driving, has a forward lane successor -5 into
    road 35/-5, and carries solid/laneChange=none marking. The OSM source
    Lanelet 10478 ends at road 11 s~=0.001; target 2555 starts at road 35 s=0.
    Its mixed source outer-boundary way is deliberately left unchanged; only
    this connector uses the audited road-11 marking (dashed inside, solid
    outside), with lane changes forbidden on both sides.
    """
    root = ET.fromstring(data)
    nodes = {node.get('id'): node for node in root.findall('node')}
    ways = {way.get('id'): way for way in root.findall('way')}
    relations = {relation.get('id'): relation for relation in root.findall('relation')}
    source_id, target_id = '10478', '2555'
    connector_id, left_way_id, right_way_id = '940000004', '940000005', '940000006'
    if source_id not in relations or target_id not in relations:
        raise ValueError('Road-11/-5 connector source/target Lanelets are missing')
    if connector_id in relations or left_way_id in ways or right_way_id in ways:
        raise ValueError('Road-11/-5 connector IDs already exist; map left unchanged')

    def members(relation):
        return {member.get('role'): member.get('ref') for member in relation.findall('member')
                if member.get('type') == 'way'}

    source, target = relations[source_id], relations[target_id]
    source_members, target_members = members(source), members(target)
    if source_members != {'left': '10449', 'right': '10448'} or \
            target_members != {'left': '2550', 'right': '2549'}:
        raise ValueError('Unexpected road-11/-5 Lanelet boundary references')
    expected_refs = {
        ('left', 'source'): ('10449', '10477'),
        ('left', 'target'): ('2550', '2552'),
        ('right', 'source'): ('10448', '10476'),
        ('right', 'target'): ('2549', '2551'),
    }
    for (side, endpoint), (way_id, node_id) in expected_refs.items():
        refs = [nd.get('ref') for nd in ways[way_id].findall('nd')]
        actual = refs[-1] if endpoint == 'source' else refs[0]
        if actual != node_id:
            raise ValueError(f'Unexpected road-11/-5 {side} {endpoint} endpoint')

    def tags(element):
        return {tag.get('k'): tag.get('v') for tag in element.findall('tag')}

    left_source, left_target = ways['10449'], ways['2550']
    right_source, right_target = ways['10448'], ways['2549']
    if tags(left_source) != tags(left_target) or tags(left_source).get('subtype') != 'dashed':
        raise ValueError('Road-11/-5 inside boundary marking differs across the connector')
    no_change = ('lane_change', 'lane_change:left', 'lane_change:right')
    if any(tags(way).get(key) != 'no'
           for way in (left_source, left_target, right_source, right_target)
           for key in no_change):
        raise ValueError('Road-11/-5 boundaries do not preserve no-change rules')
    if ('subtype' in tags(right_source) or 'type' in tags(right_source) or
            tags(right_target).get('subtype') != 'solid' or
            tags(right_target).get('type') != 'line_thin'):
        raise ValueError('Road-11/-5 outer-boundary marking differs from audited XODR')
    if [(tag.get('k'), tag.get('v')) for tag in source.findall('tag')] != \
            [(tag.get('k'), tag.get('v')) for tag in target.findall('tag')]:
        raise ValueError('Road-11/-5 connector Lanelet attributes differ')

    def xy(node_id):
        attrs = tags(nodes[node_id])
        return float(attrs['local_x']), float(attrs['local_y'])

    left_gap = math.dist(xy('10477'), xy('2552'))
    right_gap = math.dist(xy('10476'), xy('2551'))
    center_gap = math.dist(
        ((xy('10477')[0] + xy('10476')[0]) / 2,
         (xy('10477')[1] + xy('10476')[1]) / 2),
        ((xy('2552')[0] + xy('2551')[0]) / 2,
         (xy('2552')[1] + xy('2551')[1]) / 2),
    )
    if not (0.10 <= left_gap <= 0.13 and 0.22 <= right_gap <= 0.26 and
            0.16 <= center_gap <= 0.20):
        raise ValueError('Road-11/-5 endpoint geometry differs from audited connector')

    additions = []
    for way_id, start_node, end_node, template in (
            (left_way_id, '10477', '2552', left_source),
            # The source way is explicitly mixed/unspecified over its full
            # length; use the XODR-confirmed solid section from target 2555.
            (right_way_id, '10476', '2551', right_target)):
        lines = [f'<way id="{way_id}" visible="true" version="1">',
                 f'<nd ref="{start_node}" />', f'<nd ref="{end_node}" />']
        lines.extend(f'<tag k="{tag.get("k")}" v="{tag.get("v")}" />'
                     for tag in template.findall('tag'))
        lines.append('</way>')
        additions.append('\n  '.join(lines))
    relation_lines = [f'<relation id="{connector_id}" visible="true" version="1">',
                      f'<member type="way" ref="{left_way_id}" role="left" />',
                      f'<member type="way" ref="{right_way_id}" role="right" />']
    relation_lines.extend(f'<tag k="{tag.get("k")}" v="{tag.get("v")}" />'
                          for tag in source.findall('tag'))
    relation_lines.append('</relation>')
    additions.append('\n  '.join(relation_lines))
    marker = b'</osm>'
    if data.count(marker) != 1:
        raise ValueError('Unexpected OSM document ending')
    block = ('\n  ' + '\n  '.join(additions) + '\n').encode('utf-8')
    return data.replace(marker, block + marker)

def add_road81_roundabout_connector(data):
    """Restore only the missing road 81/-2 forward interval (0.463423 m).

    CARLA/OpenDRIVE verifies 1431/-1 -> 81/-2 -> 60/-2. Reuse the four
    existing boundary endpoints; do not move nodes or add lateral permission.
    """
    root = ET.fromstring(data)
    ways = {w.get('id'): w for w in root.findall('way')}
    nodes = {n.get('id'): n for n in root.findall('node')}
    relations = {r.get('id'): r for r in root.findall('relation')}
    new_ids = {'940000007', '940000008', '940000009'}
    if new_ids & {e.get('id') for e in root}:
        raise ValueError('Road-81 connector IDs already exist; map left unchanged')
    expected = [('11231', 'left', '11196', '11230', -1),
                ('11231', 'right', '11195', '11229', -1),
                ('3008', 'left', '2865', '2867', 0),
                ('3008', 'right', '2864', '2866', 0)]
    for lane, side, way, point, index in expected:
        members = {m.get('role'): m.get('ref')
                   for m in relations[lane].findall('member')}
        if members.get(side) != way or ways[way].findall('nd')[index].get('ref') != point:
            raise ValueError('Road-81 boundary endpoints differ from audited map')
    def xy(point):
        tags = {t.get('k'): t.get('v') for t in nodes[point].findall('tag')}
        return float(tags['local_x']), float(tags['local_y'])
    for start, end in [('11230', '2867'), ('11229', '2866')]:
        if not 0.45 < math.dist(xy(start), xy(end)) < 0.48:
            raise ValueError('Road-81 gap differs from verified OpenDRIVE interval')
    for start, end in [('11230', '11229'), ('2867', '2866')]:
        if not 3.49 < math.dist(xy(start), xy(end)) < 3.51:
            raise ValueError('Road-81 driving width differs from verified 3.5 m')
    additions = []
    for way, start, end in [('940000007', '11230', '2867'),
                            ('940000008', '11229', '2866')]:
        w = ET.Element('way', id=way, visible='true', version='1')
        ET.SubElement(w, 'nd', ref=start)
        ET.SubElement(w, 'nd', ref=end)
        for key, value in [('type', 'line_thin'), ('subtype', 'solid'),
                           ('lane_change', 'no'), ('lane_change:left', 'no'),
                           ('lane_change:right', 'no')]:
            ET.SubElement(w, 'tag', k=key, v=value)
        additions.append(ET.tostring(w, encoding='unicode'))
    lane = ET.Element('relation', id='940000009', visible='true', version='1')
    for side, way in [('left', '940000007'), ('right', '940000008')]:
        ET.SubElement(lane, 'member', type='way', ref=way, role=side)
    for tag in relations['11231'].findall('tag'):
        ET.SubElement(lane, 'tag', attrib=dict(tag.attrib))
    additions.append(ET.tostring(lane, encoding='unicode'))
    if data.count(b'</osm>') != 1:
        raise ValueError('Unexpected OSM document ending')
    return data.replace(b'</osm>', ('\n  ' + '\n  '.join(additions) + '\n</osm>').encode())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base', type=Path)
    parser.add_argument('corrected', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--manifest', type=Path, required=True)
    args = parser.parse_args()
    if args.output.resolve() in (args.base.resolve(), args.corrected.resolve()):
        raise ValueError('Output must be a separate file')
    if sha(args.base) != BASE_SHA256 or sha(args.corrected) != CORRECTED_SHA256:
        raise ValueError('Town03 map differs from the audited v2 input or output; refusing to apply')
    manifest = json.loads(args.manifest.read_text())
    if manifest['output_sha256'] != BASE_SHA256:
        raise ValueError('Signal manifest does not match the audited input map')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    runtime = join_7473_to_1027(args.corrected.read_bytes())
    runtime = apply_overrides(runtime,json.loads(MARKING_PLAN.read_text()))
    runtime = join_roundabout_entry(runtime)
    runtime = join_outer_road_continuation(runtime)
    runtime = join_verified_1549_to_8337(runtime)
    runtime = join_verified_exact_forward_links(runtime)
    runtime = add_road11_roundabout_connector(runtime)
    runtime = add_road11_lane5_connector(runtime)
    if hashlib.sha256(runtime).hexdigest() != BASELINE_RUNTIME_SHA256:
        raise ValueError('Baseline map differs from audited join/marking corrections')
    runtime, road_marking_report = apply_verified_markings(runtime)
    if hashlib.sha256(runtime).hexdigest() != MARKED_RUNTIME_SHA256:
        raise ValueError('Marked map differs from verified interval/permission corrections')
    runtime = add_road81_roundabout_connector(runtime)
    if hashlib.sha256(runtime).hexdigest() != RUNTIME_SHA256:
        raise ValueError('Runtime map differs from verified interval/permission corrections')
    runtime, lane_change_report = apply_verified_lane_change_permissions(runtime)
    if hashlib.sha256(runtime).hexdigest() != LANE_CHANGE_RUNTIME_SHA256:
        raise ValueError('Runtime map differs from topology-reviewed lane-change corrections')
    runtime, added_signals, unresolved = add_missing_signals(runtime, manifest)
    if unresolved or hashlib.sha256(runtime).hexdigest() != SIGNAL_RUNTIME_SHA256:
        raise ValueError(f'Signal completion differs from the reviewed map; unresolved={unresolved}')
    runtime, welded_joints = weld_shoulder_joints(runtime)
    if hashlib.sha256(runtime).hexdigest() != SHOULDER_RUNTIME_SHA256:
        raise ValueError('Shoulder joints differ from the reviewed map')
    runtime, roundabout_report = open_roundabout(runtime)
    if hashlib.sha256(runtime).hexdigest() != ROUNDABOUT_RUNTIME_SHA256:
        raise ValueError('Roundabout lanes differ from the reviewed map')
    runtime = drop_collapsed_shoulders(runtime)
    if hashlib.sha256(runtime).hexdigest() != SHOULDER_CLEAN_RUNTIME_SHA256:
        raise ValueError('Shoulders differ from the reviewed map')
    runtime = close_short_lane_change(runtime)
    if hashlib.sha256(runtime).hexdigest() != SHORT_CHANGE_RUNTIME_SHA256:
        raise ValueError('The closed short lane change differs from the reviewed map')
    args.output.write_bytes(runtime)
    manifest['output_sha256'] = SHORT_CHANGE_RUNTIME_SHA256
    manifest['closed_short_lane_change'] = {'boundary_way': SHORT_CHANGE_WAY, 'lanelets': [2460, 2467]}
    manifest['dropped_collapsed_shoulders'] = COLLAPSED_SHOULDERS
    manifest['roundabout'] = roundabout_report
    manifest['welded_shoulder_joints'] = welded_joints
    manifest['signals'] = manifest['signals'] + added_signals
    manifest['completed_opendrive_ids'] = sorted({s['opendrive_id'] for s in added_signals})
    manifest['excluded_opendrive_ids'] = []
    manifest['exact_forward_join'] = {'source': 7473, 'target': 1027,
                                     'duplicate_node': 1024, 'canonical_node': 1016}
    manifest['marking_plan_sha256'] = sha(MARKING_PLAN)
    manifest['roundabout_entry_join'] = {'source':7250,'target':1703,
        'duplicate_node':1700,'canonical_node':1692}
    manifest['roundabout_section_join'] = {'source':10366,'target':10416,
        'duplicate_node':10357,'canonical_node':10365}
    manifest['roundabout_exit_join'] = {'source':12132,'target':12078,
        'duplicate_node':12075,'canonical_node':12067}
    manifest['outer_road_continuation'] = {'source':8049,'target':1563,
        'duplicate_node':1560,'canonical_node':1552,
        'boundary_way':8012,'scope':'terminal reference only'}
    manifest['verified_forward_connector'] = {'source':1549,'connector':8337,
        'duplicate_node':1548,'canonical_node':1540,
        'boundary_way':8298,'carla_sequence':[[3,0,3],[817,0,1]],
        'scope':'connector left-boundary first reference only'}
    manifest['verified_exact_forward_joins'] = {
        'count':len(VERIFIED_EXACT_FORWARD_JOINS),
        'lanelet_pairs':[list(pair) for pair in VERIFIED_EXACT_FORWARD_JOINS],
        'evidence':'CARLA Waypoint.next; coincident left/right endpoints',
        'excluded':'short connectors and lane-change candidates'}
    manifest['roundabout_road11_forward_connector'] = {
        'opendrive_road':11, 'opendrive_lane':-4,
        'source_lanelet':10447, 'connector_lanelet':940000003,
        'target_lanelet':2548, 'boundary_ways':[940000001,940000002],
        'evidence':('OpenDRIVE road 11 lane -4 s=0.0 -> s~=0.128; '
                    'target Lanelet 2548 continues into road 35; '
                    'audited endpoint geometry and lane predecessor/successor'),
        'lane_change_rules':'copied unchanged from source/target boundaries; no/no/no'}
    manifest['roundabout_road11_lane5_forward_connector'] = {
        'opendrive_road':11, 'opendrive_lane':-5,
        'source_lanelet':10478, 'connector_lanelet':940000004,
        'target_lanelet':2555, 'boundary_ways':[940000005,940000006],
        'evidence':('OpenDRIVE road 11 lane -5 driving successor -5 -> road 35 lane -5; '
                    'roadMark solid/laneChange none; road 35 lane -5 links through '
                    'junction 1082 to road 1122 lane -3; audited endpoint geometry'),
        'boundary_markings':'inside dashed; outside solid from this XODR interval',
        'lane_change_rules':'no/no/no; no lateral routing edge'}
    manifest['verified_road_markings'] = road_marking_report
    manifest['roundabout_road81_forward_connector'] = {
        'source_lanelet':11231, 'connector_lanelet':940000009, 'target_lanelet':3008,
        'boundary_ways':[940000007,940000008],
        'carla_sequence':[[1431,0,-1],[81,0,-2],[60,0,-2]],
        'opendrive_length_m':0.46342335590115624,
        'lane_change_rules':'solid/no/no/no on both boundaries; forward only'}
    manifest['verified_road_marking_plan_sha256'] = sha(ROAD_MARKING_PLAN)
    manifest['roundabout_lane_change'] = 'broken line between the two ring lanes'
    manifest['verified_lane_change_permissions'] = lane_change_report
    manifest['lane_change_variant'] = 'corrected_v4'
    args.output.with_suffix('.manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(json.dumps({'variant':'corrected_v4', 'base_sha256':BASE_SHA256,
                      'output_sha256':SHOULDER_CLEAN_RUNTIME_SHA256, 'output':str(args.output)}))

if __name__ == '__main__':
    main()
