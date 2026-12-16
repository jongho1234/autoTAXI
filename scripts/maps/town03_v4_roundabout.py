"""Open the two-lane Town03 roundabout for lane changes and describe it to Autoware.

Every ring section listed here is painted broken/both between its lanes in CARLA
(config/maps/town03_lane_change_evidence/roundabout_pairs.json). The source map
draws that line twice, once per lane, so Lanelet2 sees no neighbour. The two
copies are merged and the roundabout regulatory element (entry, internal and exit
lanelets) is added for Autoware's yield-on-entry module and turn signals.
"""
import copy
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

EVIDENCE = (Path(__file__).resolve().parents[2] /
            'config/maps/town03_lane_change_evidence/roundabout_pairs.json')
REGULATORY_ELEMENT_ID = '970300001'
MAX_SEPARATION_M = 0.12
# A few samples project onto connectors crossing the ring.
MIN_CONFIRMED_RATIO = 0.85
# (inner lane, outer lane), counter-clockwise.
RING_PAIRS = (
    (11365, 11394), (1734, 1743), (11913, 11952), (1750, 1757), (12619, 12656),
    (1714, 1725), (10447, 10478), (940000003, 940000004), (2548, 2555),
    (9735, 9804), (2562, 2569), (2576, 2583), (11807, 11874), (2590, 2597))
ENTRY = (9459, 9530, 11454, 11532, 11603, 12515, 12568)
EXIT = (9873, 9942, 10485, 10492, 10523, 10554, 11959, 11966, 11997, 12028)
# Last metre of an entry, already on the ring.
MERGED_ENTRY_ENDS = (11401, 12455, 12462)
# These entries run on for another 20 m on top of the ring lane they joined.
# Autoware would wait until no circulating car comes near that whole stretch, so
# the entry ends where it has joined: (entry, joined after m, new ring lanelet).
OVERLONG_ENTRIES = ((11532, 13.5, 940000011), (11603, 11., 940000012),
                    (9459, 13.8, 940000013), (9530, 7.2, 940000014))


def _tags(element):
    return {t.get('k'): t.get('v') for t in element.findall('tag')}


def _set_tags(element, values):
    for key, value in values.items():
        found = [t for t in element.findall('tag') if t.get('k') == key]
        for tag in found or [ET.SubElement(element, 'tag', k=key)]:
            tag.set('v', value)


def _split_entry(root, ways, lanes, member, users, xy, entry, distance, new_id):
    """Cut a lanelet across; both parts share the two nodes of the cut."""
    sides = {side: member(entry, side) for side in ('left', 'right')}
    points = {side: [n.get('ref') for n in ways[m.get('ref')].findall('nd')]
              for side, m in sides.items()}
    if len(points['left']) != len(points['right']) or any(
            users(m.get('ref')) != [str(entry)] for m in sides.values()):
        raise ValueError(f'Entry {entry} boundaries are not its own')
    middle = [tuple((a + b) / 2 for a, b in zip(xy(left), xy(right)))
              for left, right in zip(points['left'], points['right'])]
    walked, cut = 0., None
    for index, (a, b) in enumerate(zip(middle, middle[1:]), 1):
        walked += math.dist(a, b)
        if walked >= distance:
            cut = index
            break
    if cut is None or not 1 < cut < len(middle) - 2:
        raise ValueError(f'Entry {entry} has no room for a cut at {distance} m')
    lane = copy.deepcopy(lanes[str(entry)])
    lane.set('id', str(new_id))
    for offset, (side, reference) in enumerate(sides.items()):
        way_id = str(new_id + 10 * (offset + 1))
        if str(new_id) in lanes or way_id in ways:
            raise ValueError('Roundabout lanelet ids are taken')
        way = ways[reference.get('ref')]
        tail = copy.deepcopy(way)
        tail.set('id', way_id)
        for element, keep in ((way, range(cut + 1)), (tail, range(cut, len(middle)))):
            for index, point in enumerate(element.findall('nd')):
                if index not in keep:
                    element.remove(point)
        root.insert(list(root).index(way) + 1, tail)
        ways[way_id] = tail
        next(m for m in lane.findall('member') if m.get('role') == side).set('ref', way_id)
    root.append(lane)
    lanes[str(new_id)] = lane


def open_roundabout(data, evidence=None):
    evidence = json.loads(EVIDENCE.read_text()) if evidence is None else evidence
    digest = hashlib.sha256(data).hexdigest()
    if evidence['input_map_sha256'] != digest:
        raise ValueError('Roundabout evidence was taken on a different map')
    confirmed = set()
    for pair in evidence['pairs']:
        if all(pair[side + '_bad_n'] <= (1 - MIN_CONFIRMED_RATIO) * pair[side + '_samples']
               for side in ('inner', 'outer')):
            confirmed.add((pair['inner'], pair['outer']))
    if confirmed != set(RING_PAIRS):
        raise ValueError('CARLA does not confirm a broken line on the whole ring')

    root = ET.fromstring(data)
    ways = {w.get('id'): w for w in root.findall('way')}
    nodes = {n.get('id'): n for n in root.findall('node')}
    lanes = {r.get('id'): r for r in root.findall('relation')}
    if REGULATORY_ELEMENT_ID in lanes:
        raise ValueError('Roundabout regulatory element already exists')

    def member(lane, role):
        found = [m for m in lanes[str(lane)].findall('member') if m.get('role') == role]
        if len(found) != 1:
            raise ValueError(f'Lanelet {lane} has no single {role} boundary')
        return found[0]

    def users(way):
        return [r.get('id') for r in lanes.values() for m in r.findall('member')
                if m.get('type') == 'way' and m.get('ref') == way]

    def xy(node):
        tags = _tags(nodes[node])
        return float(tags['local_x']), float(tags['local_y'])

    moved, joints = {}, []
    for inner, outer in RING_PAIRS:
        shared, copy = member(inner, 'right'), member(outer, 'left')
        keep, drop = ways[shared.get('ref')], ways[copy.get('ref')]
        if users(drop.get('id')) != [str(outer)] or users(keep.get('id')) != [str(inner)]:
            raise ValueError('Ring boundary is used outside the reviewed pair')
        kept = [n.get('ref') for n in keep.findall('nd')]
        dropped = [n.get('ref') for n in drop.findall('nd')]
        for old, new in ((dropped[0], kept[0]), (dropped[-1], kept[-1])):
            gap = math.dist(xy(old), xy(new))
            if gap > MAX_SEPARATION_M:
                raise ValueError(f'Ring lanes {inner}/{outer} are {gap:.3f} m apart')
            if moved.setdefault(old, new) != new:
                raise ValueError('Ring joint would move to two places')
            joints.append(gap)
        copy.set('ref', keep.get('id'))
        root.remove(drop)
        _set_tags(keep, {'type': 'line_thin', 'subtype': 'dashed', 'lane_change': 'yes',
                         'lane_change:left': 'yes', 'lane_change:right': 'yes'})
    # Entries and exits touch the removed copies: keep them attached to the ring.
    for way in root.findall('way'):
        for point in way.findall('nd'):
            if point.get('ref') in moved:
                point.set('ref', moved[point.get('ref')])

    for entry, distance, new_id in OVERLONG_ENTRIES:
        _split_entry(root, ways, lanes, member, users, xy, entry, distance, new_id)

    internal = ([lane for pair in RING_PAIRS for lane in pair] + list(MERGED_ENTRY_ENDS) +
                [new_id for _, _, new_id in OVERLONG_ENTRIES])
    element = ET.SubElement(root, 'relation', id=REGULATORY_ELEMENT_ID, visible='true',
                            version='1')
    for role, members in (('entry', ENTRY), ('exit', EXIT), ('internal', internal)):
        for lane in members:
            ET.SubElement(element, 'member', type='relation', role=role, ref=str(lane))
            ET.SubElement(lanes[str(lane)], 'member', type='relation',
                          role='regulatory_element', ref=REGULATORY_ELEMENT_ID)
    _set_tags(element, {'type': 'regulatory_element', 'subtype': 'roundabout'})
    ET.indent(root, space='  ')
    result = ET.tostring(root, encoding='UTF-8', xml_declaration=True) + b'\n'
    return result, {
        'input_sha256': digest, 'output_sha256': hashlib.sha256(result).hexdigest(),
        'lane_change_pairs': [list(pair) for pair in RING_PAIRS],
        'max_joint_move_m': max(joints), 'regulatory_element': int(REGULATORY_ELEMENT_ID),
        'entry': list(ENTRY), 'exit': list(EXIT), 'internal': internal}
