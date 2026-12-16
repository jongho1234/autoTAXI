"""Recover CARLA-verified Town03 export gaps in an isolated map copy.

CARLA static Waypoint.next() verifies permitted travel; no actors or ticking.
No proximity search adds connections. The installed Autoware map is read-only.
"""
from collections import deque, defaultdict
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from dynamic_routing.road_network import sample_line

# Missing longitudinal joins at four visible intersections. Both boundary
# coordinates coincide exactly; only the exported Point IDs differ.
EXACT_JOINS = ((7622, 1013), (1041, 7663), (7250, 1703), (1675, 7293),
               (1647, 10245), (10292, 1675), (2467, 9148))
SHORT_JOIN = (11231, 3008)  # CARLA road 1431/-1 -> 81/-2 -> 60/-2.
REPAIR_VERSION = 5


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def lane_change_boundary_block_reason(way, lanelet_relations=()):
    """Only absent marking/rule metadata may be synthesized on a boundary."""
    way_tags = [(tag.get('k', ''), tag.get('v', '')) for tag in way.findall('tag')]
    relation_tags = [
        (tag.get('k', ''), tag.get('v', ''))
        for relation in lanelet_relations for tag in relation.findall('tag')
    ]
    explicit_rules = [(key, value) for key, value in way_tags + relation_tags
                      if key == 'lane_change' or key.startswith('lane_change:')]
    if explicit_rules:
        return 'EXPLICIT_LANE_CHANGE_RULE', explicit_rules
    marking = [(key, value) for key, value in way_tags if key in ('type', 'subtype')]
    if marking:
        return 'EXISTING_LINE_MARKING', marking
    return None, []


def _persist_graph_validation(report):
    report_path = report.get('validation_report_path')
    if not report_path and report.get('output_map'):
        report_path = str(Path(report['output_map']).with_suffix('.repairs.json'))
    if report_path:
        path = Path(report_path)
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = path.with_suffix(path.suffix + '.tmp')
        temporary.write_text(json.dumps(report, indent=2) + '\n')
        temporary.replace(path)


def validate_repaired_graph(original, corrected, report):
    """Validate actual routing changes separately from verified candidates.

    Every reported repair must materialize in Native Lanelet2. CARLA-verified
    lane-change candidates are reported as repairs only when the source boundary
    and adjacent lanelets have no marking or lane-change metadata to preserve.
    """
    required = {(r['source'], r['target']) for r in report.get('joins', [])
                if r['kind'] == 'EXACT'}
    for record in report.get('joins', []):
        if record['kind'] == 'SHORT':
            required.update(((record['source'],record['connector_lanelet']),
                             (record['connector_lanelet'],record['target'])))
    old = {(a,b) for a,targets in original.edges.items() for b in targets}
    new = {(a,b) for a,targets in corrected.edges.items() for b in targets}
    added, deleted = new-old, old-new
    lane_changes = {(r['source'], r['target'])
                    for r in report.get('lane_changes', [])}
    invalid_lane_change_records = [
        [r['source'], r['target']] for r in report.get('lane_changes', [])
        if r.get('metadata_status') != 'MISSING'
    ]
    expected = required | lane_changes
    unexpected = added-expected
    missing = expected-added
    protected_edges = {
        (connection['source'], connection['target'])
        for skipped in report.get('lane_change_skipped', [])
        for connection in skipped.get('connections', [])
    }
    protected_added = protected_edges & added
    explicitly_forbidden = {
        (connection['source'], connection['target'])
        for skipped in report.get('lane_change_skipped', [])
        if skipped.get('reason') == 'EXPLICIT_LANE_CHANGE_RULE'
        for connection in skipped.get('connections', [])
        if any(
            key == 'lane_change' and value.strip().lower() in ('no', 'false', '0')
            or key == f"lane_change:{connection.get('direction')}"
            and value.strip().lower() in ('no', 'false', '0')
            for key, value in skipped.get('existing_metadata', [])
        )
    }
    forbidden_present = explicitly_forbidden & new
    report['graph_validation'] = {
        'source_sha256': report.get('source_sha256'),
        'output_sha256': report.get('output_sha256'),
        'expected_added': [list(edge) for edge in sorted(expected)],
        'actual_added': [list(edge) for edge in sorted(added)],
        'unexpected_added': [list(edge) for edge in sorted(unexpected)],
        'missing_expected': [list(edge) for edge in sorted(missing)],
        'deleted': [list(edge) for edge in sorted(deleted)],
        'invalid_lane_change_records': invalid_lane_change_records,
        'protected_candidate_edges_added': [list(edge) for edge in sorted(protected_added)],
        'explicitly_forbidden_edges_present': [list(edge) for edge in sorted(forbidden_present)],
        'result': 'PENDING',
    }
    if (unexpected or missing or deleted or invalid_lane_change_records or
            protected_added or forbidden_present):
        report['graph_validation']['result'] = 'FAIL'
        _persist_graph_validation(report)
        raise ValueError(
            'Unexpected repaired routing changes: '
            f'unexpected_added={sorted(unexpected)}, missing_expected={sorted(missing)}, '
            f'deleted={sorted(deleted)}, invalid_lane_change_records={invalid_lane_change_records}, '
            f'protected_candidate_edges_added={sorted(protected_added)}, '
            f'explicitly_forbidden_edges_present={sorted(forbidden_present)}')
    for lane in original.lanelets:
        if (original.lines[lane] != corrected.lines[lane] or
                abs(original.lengths[lane]-corrected.lengths[lane]) > 1e-9):
            report['graph_validation']['result'] = 'FAIL'
            report['graph_validation']['geometry_failure_lanelet'] = lane
            _persist_graph_validation(report)
            raise ValueError(f'Repair unexpectedly changed original lanelet geometry/cost: {lane}')
    report['graph_validation']['result'] = 'PASS'
    _persist_graph_validation(report)
    return sorted(added)


def verify_join(graph, carla_map, source, target):
    """Find a short, directed static CARLA traversal of this explicit join."""
    import carla
    def waypoint(point):
        return carla_map.get_waypoint(carla.Location(x=point[0], y=-point[1], z=point[2]),
            project_to_road=True, lane_type=carla.LaneType.Driving)
    def key(w):
        return w.road_id, w.section_id, w.lane_id
    winner = []
    # Curved exported centerlines can be >1 m from CARLA at one sample.
    # Try other points instead of relaxing the map-match tolerance.
    for source_fraction in (.7, .5, .3, .85):
        for target_fraction in (.5, min(.4, 2.0 / graph.lengths[target]), .25, .75):
            points = [sample_line(graph.lines[source], source_fraction),
                      sample_line(graph.lines[target], target_fraction)]
            seed, goal = map(waypoint, points)
            errors = [math.dist(p, (w.transform.location.x, -w.transform.location.y,
                                   w.transform.location.z)) for p, w in zip(points, (seed, goal))]
            if max(errors) > 1.0:
                continue
            queue, seen = deque([(seed, 0.0, [seed])]), set()
            limit = graph.lengths[source] * (1-source_fraction) + graph.lengths[target] * target_fraction + 5
            while queue:
                w, traveled, path = queue.popleft()
                identity = (*key(w), round(w.s, 1))
                if identity in seen:
                    continue
                seen.add(identity)
                if key(w) == key(goal) and abs(w.s - goal.s) < .6:
                    winner = path
                    break
                if traveled < limit:
                    queue.extend((n, traveled + .5, path + [n]) for n in w.next(.5))
            if winner:
                break
        if winner:
            break
    if not winner:
        raise ValueError(f'CARLA does not verify {source}->{target}; map left unchanged')
    sequence = []
    for w in winner:
        if not sequence or sequence[-1] != list(key(w)):
            sequence.append(list(key(w)))
    return {'source': source, 'target': target, 'carla_sequence': sequence,
            'carla_traversal_m': (len(winner) - 1) * .5,
            'sample_fractions': [source_fraction, target_fraction], 'match_errors_m': errors,
            'centerline_gap_m': math.dist(graph.lines[source][-1], graph.lines[target][0])}


def exact_join_candidates(graph):
    """Match BOTH boundary endpoints exactly; proximity never establishes a join."""
    def coordinates(lane, index):
        return tuple((float(p.x), float(p.y), float(p.z))
                     for p in (lane.leftBound[index], lane.rightBound[index]))
    starts = defaultdict(list)
    for lane_id, lane in graph.lanelets.items():
        starts[coordinates(lane, 0)].append(lane_id)
    return sorted((a, b) for a, lane in graph.lanelets.items()
                  for b in starts[coordinates(lane, -1)] if a != b and b not in graph.edges[a])


def verify_lane_change(graph, carla_map, source, target, direction):
    """Verify native geometric adjacency against CARLA at five points."""
    import carla
    observations = []
    key = lambda w: (w.road_id, w.section_id, w.lane_id) if w else None
    for fraction in (.15, .3, .5, .7, .85):
        points = [sample_line(graph.lines[lane], fraction) for lane in (source, target)]
        waypoints = [carla_map.get_waypoint(carla.Location(x=p[0], y=-p[1], z=p[2]),
                     lane_type=carla.LaneType.Driving) for p in points]
        first, second = waypoints
        neighbor = first.get_left_lane() if direction == 'left' else first.get_right_lane()
        errors = [math.dist(p, (w.transform.location.x, -w.transform.location.y,
                               w.transform.location.z)) for p, w in zip(points, waypoints)]
        permitted = bool(int(first.lane_change) & int(getattr(carla.LaneChange, direction.title())))
        same_heading = math.cos(math.radians(first.transform.rotation.yaw-second.transform.rotation.yaw)) > .9
        if not (permitted and same_heading and key(neighbor) == key(second) and max(errors) < 1):
            raise ValueError(f'CARLA does not verify {direction} lane change {source}->{target}')
        observations.append({'fraction': fraction, 'source_carla': key(first),
                             'target_carla': key(second), 'match_errors_m': errors})
    lane = graph.lanelets[source]
    return {'source': source, 'target': target, 'direction': direction,
            'boundary': int(lane.leftBound.id if direction == 'left' else lane.rightBound.id),
            'observations': observations}


def prepare_town03_map(source, log_dir, graph):
    """Return isolated corrected OSM and evidence, preserving all source geometry."""
    source, log_dir = Path(source), Path(log_dir)
    if source.parent.name != 'Town03':
        return str(source), {'applied': False, 'reason': 'Town03 only'}
    output = log_dir / 'Town03' / 'lanelet2_map.osm'
    if source.resolve() == output.resolve():
        raise ValueError('Repair output must differ from the input map')
    manifest = output.with_suffix('.repairs.json')
    fingerprint = sha256(source)
    try:
        report = json.loads(manifest.read_text())
        if (report['version'] == REPAIR_VERSION and report['source_sha256'] == fingerprint
                and report.get('source_map') == str(source)
                and report['output_sha256'] == sha256(output)):
            return str(output), report
    except (OSError, ValueError, KeyError):
        pass
    import carla
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(4.0)
    carla_map = client.get_world().get_map()
    if 'Town03' not in carla_map.name:
        raise ValueError(f'Town03 repair requires the matching CARLA map: {carla_map.name}')
    root = ET.parse(source).getroot()
    nodes = {int(node.get('id')): node for node in root.findall('node')}
    aliases, records, unverified = {}, [], []
    def canonical(point):
        while point in aliases:
            point = aliases[point]
        return point
    for a, b in exact_join_candidates(graph):
        if b in graph.edges[a]:
            continue
        try:
            record = verify_join(graph, carla_map, a, b)
        except ValueError as error:
            unverified.append({'source': a, 'target': b, 'reason': str(error)})
            continue
        first, second = graph.lanelets[a], graph.lanelets[b]
        for left, right in ((first.leftBound[-1], second.leftBound[0]),
                            (first.rightBound[-1], second.rightBound[0])):
            if math.dist((left.x, left.y, left.z), (right.x, right.y, right.z)) > 1e-8:
                raise ValueError(f'Expected exactly coincident boundary at {a}->{b}')
            old, new = int(left.id), int(right.id)
            if old != new:
                # Equal geographic coordinates are required as well; no point moves.
                if any(nodes[old].get(k) != nodes[new].get(k) for k in ('lat', 'lon')):
                    raise ValueError(f'Boundary geographic coordinates differ: {old}/{new}')
                old, new = canonical(old), canonical(new)
                if old != new:
                    aliases[max(old, new)] = min(old, new)
        records.append({**record, 'repair': 'COINCIDENT POINT ID', 'kind': 'EXACT'})
    for nd in root.iter('nd'):
        old = int(nd.get('ref'))
        nd.set('ref', str(canonical(old)))
    # Restore missing marking metadata ONLY for an existing shared boundary
    # with CARLA permission verified in both directions over its full extent.
    # Explicit rules and existing line markings are preserved byte-for-byte.
    candidates = defaultdict(list)
    for source_id, lane in sorted(graph.lanelets.items()):
        for direction, find in (('left', graph.routing.adjacentLeft),
                                ('right', graph.routing.adjacentRight)):
            adjacent = find(lane)
            # RoutingGraph adjacency may include road_shoulder lanelets, but
            # this Dijkstra graph deliberately contains only road lanelets.
            if adjacent is None or int(adjacent.id) not in graph.lanelets:
                continue
            try:
                record = verify_lane_change(graph, carla_map, source_id, int(adjacent.id), direction)
                candidates[record['boundary']].append(record)
            except ValueError:
                pass
    lane_changes, lane_change_skipped = [], []
    ways = {int(way.get('id')): way for way in root.findall('way')}
    relations = {int(relation.get('id')): relation for relation in root.findall('relation')
                 if relation.get('id') is not None}
    for boundary, changes in candidates.items():
        if len(changes) != 2 or {(r['source'], r['target']) for r in changes} != {
                (changes[0]['source'], changes[0]['target']),
                (changes[0]['target'], changes[0]['source'])}:
            lane_change_skipped.append({
                'boundary': boundary, 'reason': 'NON_RECIPROCAL_CARLA_CANDIDATES',
                'connections': [{'source': r['source'], 'target': r['target'],
                                 'direction': r['direction']} for r in changes],
            })
            continue
        way = ways[boundary]
        lanelet_relations = [relations[r['source']] for r in changes]
        reason, existing_metadata = lane_change_boundary_block_reason(way, lanelet_relations)
        if reason:
            lane_change_skipped.append({
                'boundary': boundary, 'reason': reason,
                'existing_metadata': [list(item) for item in existing_metadata],
                'existing_way_tags': [[tag.get('k'), tag.get('v')]
                                      for tag in way.findall('tag')],
                'connections': [{'source': r['source'], 'target': r['target'],
                                 'direction': r['direction']} for r in changes],
            })
            continue
        # This way is metadata-free by construction. Add only the missing
        # marking tags; never replace a solid line or an explicit lane rule.
        ET.SubElement(way, 'tag', k='type', v='line_thin')
        ET.SubElement(way, 'tag', k='subtype', v='dashed')
        lane_changes.extend({**record, 'metadata_status': 'MISSING',
                             'repair': 'MISSING BOUNDARY MARKING METADATA'}
                            for record in changes)
    connector = None
    connectors = []
    # Each gap has a CARLA road witness. Reuse both existing boundary endpoints;
    # do not move original geometry or connect road centers by proximity.
    missing_roads = [(11231, [3008], 81, (.45, .48)),
                     (10447, [9735, 9873], 35, (.57, .88)),
                     (10478, [9804, 9942], 35, (.57, .88))]
    for a, targets, carla_road, (minimum, maximum) in missing_roads:
        targets = [b for b in targets if b not in graph.edges[a] and not any(
            b in graph.edges[middle] and graph.lengths[middle] < maximum
            for middle in graph.edges[a])]
        if not targets:
            continue
        evidence = [verify_join(graph, carla_map, a, b) for b in targets]
        if not all(any(part[0] == carla_road for part in item['carla_sequence']) for item in evidence):
            raise ValueError(f'Missing CARLA road-{carla_road} witness')
        first, second = graph.lanelets[a], graph.lanelets[targets[0]]
        for b in targets[1:]:
            other = graph.lanelets[b]
            if (other.leftBound[0].id, other.rightBound[0].id) != (second.leftBound[0].id, second.rightBound[0].id):
                raise ValueError('A short connector may branch only at identical boundary endpoints')
        for left, right in ((first.leftBound[-1], second.leftBound[0]),
                            (first.rightBound[-1], second.rightBound[0])):
            if not minimum < math.dist((left.x,left.y,left.z), (right.x,right.y,right.z)) < maximum:
                raise ValueError(f'Measured missing road-{carla_road} boundary length changed')
        highest = max(int(element.get('id')) for element in root if element.get('id'))
        added_lane = highest + 3
        connectors.append(added_lane)
        if carla_road == 81:
            connector = added_lane  # Retain the original audit field/ID.
        for delta, pair in ((1, (first.leftBound[-1], second.leftBound[0])),
                            (2, (first.rightBound[-1], second.rightBound[0]))):
            way = ET.SubElement(root, 'way', id=str(highest+delta), visible='true', version='1')
            for point in pair:
                ET.SubElement(way, 'nd', ref=str(canonical(int(point.id))))
            ET.SubElement(way, 'tag', k='type', v='line_thin')
            ET.SubElement(way, 'tag', k='subtype', v='solid')
        lane = ET.SubElement(root, 'relation', id=str(added_lane), visible='true', version='1')
        for delta, role in ((1, 'left'), (2, 'right')):
            ET.SubElement(lane, 'member', type='way', ref=str(highest+delta), role=role)
        ET.SubElement(lane, 'tag', k='type', v='lanelet')
        ET.SubElement(lane, 'tag', k='subtype', v='road')
        records.extend({**item, 'repair': f'MISSING ROAD-{carla_road} PIECE', 'kind': 'SHORT',
                        'connector_lanelet': added_lane} for item in evidence)
    for skipped in lane_change_skipped:
        expected_tags = skipped.get('existing_way_tags')
        if expected_tags is None:
            continue
        actual_tags = [[tag.get('k'), tag.get('v')]
                       for tag in ways[skipped['boundary']].findall('tag')]
        if actual_tags != expected_tags:
            raise ValueError(
                f'Protected boundary tags changed during repair: {skipped["boundary"]}')
    output.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(root, space='  ')
    temporary = output.with_suffix('.tmp')
    ET.ElementTree(root).write(temporary, encoding='UTF-8', xml_declaration=True)
    temporary.replace(output)
    report = {'version': REPAIR_VERSION, 'applied': bool(records or lane_changes),
              'scope': 'EXPERIMENTAL DYNAMIC ROUTING MAP COPY ONLY',
              'source_map': str(source), 'source_sha256': fingerprint,
              'output_map': str(output), 'output_sha256': sha256(output),
              'carla_map': carla_map.name, 'point_aliases': aliases,
              'connector_lanelet': connector, 'connector_lanelets': connectors, 'joins': records,
              'lane_changes': lane_changes, 'lane_change_skipped': lane_change_skipped,
              'unverified_joins': unverified,
              'validation_scope': 'STATIC CARLA MAP; ACTUAL EGO TRAVEL REQUIRES SEPARATE TEST'}
    manifest.write_text(json.dumps(report, indent=2))
    return str(output), report
