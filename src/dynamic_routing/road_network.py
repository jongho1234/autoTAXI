"""Static road labels -> display nodes/edges. Routing stays in Lanelet2."""

from collections import Counter, defaultdict
import heapq
from time import perf_counter
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace

from dynamic_routing.lanelet_graph import dijkstra, dijkstra_via


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def sample_line(coords, fraction):
    lengths = [distance(a, b) for a, b in zip(coords, coords[1:])]
    remaining = sum(lengths) * fraction
    for a, b, length in zip(coords, coords[1:], lengths):
        if remaining <= length and length:
            t = remaining / length
            return tuple(a[i] + t * (b[i] - a[i]) for i in range(3))
        remaining -= length
    return coords[-1]


def load_road_metadata(graph, map_path, cache_path):
    """Read STATIC CARLA MAP metadata once, passively; never tick or read actors."""
    fingerprint = hashlib.sha256(Path(map_path).read_bytes()).hexdigest()
    metadata = {}
    try:
        cached = json.loads(Path(cache_path).read_text())
        if cached['lanelet_map_sha256'] == fingerprint:
            metadata = {int(key): value for key, value in cached['lanes'].items()}
            for info in metadata.values():
                if info['trusted']:
                    info.setdefault('display_junction', info['junction'])
            if all('display_junction' in info for info in metadata.values()):
                return metadata
    except (OSError, ValueError, KeyError):
        pass
    import carla
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(4.0)
    carla_map = client.get_world().get_map()
    expected = Path(map_path).parent.name
    if expected.lower() not in carla_map.name.lower():
        raise ValueError(f'Lanelet map {expected} differs from CARLA map {carla_map.name}')
    for lane_id, coords in graph.lines.items():
        if lane_id in metadata and 'display_junction' in metadata[lane_id]:
            continue
        observations = []
        for fraction in (0.2, 0.35, 0.5, 0.65, 0.8):
            point = sample_line(coords, fraction)
            waypoint = carla_map.get_waypoint(
                carla.Location(x=point[0], y=-point[1], z=point[2]),
                project_to_road=True, lane_type=carla.LaneType.Driving)
            location = waypoint.transform.location
            key = (waypoint.road_id, waypoint.section_id,
                   waypoint.junction_id if waypoint.is_junction else None)
            observations.append((key, distance(point, (location.x, -location.y))))
        key, votes = Counter(key for key, _ in observations).most_common(1)[0]
        error = min(error for label, error in observations if label == key)
        trusted = votes >= 3 and error < 2.0
        # Uncertain map matches retain their original geometry and connectivity.
        # A turn can span several CARLA road IDs within ONE junction. This
        # independent label is for display contraction only, never costing.
        junction_votes = Counter(label[2] for label, error in observations
                                 if label[2] is not None and error < 2.0)
        junction, count = junction_votes.most_common(1)[0] if junction_votes else (None, 0)
        display_junction = junction if len(junction_votes) == 1 and count >= 3 else None
        metadata.setdefault(lane_id, {
            'road': key[0] if trusted else -lane_id,
            'section': key[1], 'junction': key[2] if trusted else None,
            'trusted': trusted, 'match_error_m': round(error, 3),
        })
        metadata[lane_id]['display_junction'] = display_junction
    Path(cache_path).write_text(json.dumps({
        'source': 'STATIC CARLA MAP METADATA; NO ACTORS',
        'carla_map': carla_map.name, 'lanelet_map_sha256': fingerprint,
        'lanes': metadata,
    }, sort_keys=True) + '\n')
    return metadata


def roundabout_junctions(graph, metadata):
    """Protect circular arcs covering a ring from intersection contraction."""
    circles = []
    for lane_id, coords in graph.lines.items():
        if len(coords) < 5 or graph.lengths[lane_id] < 10:
            continue
        a, b, c = coords[0], coords[len(coords) // 2], coords[-1]
        d = 2 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]))
        if abs(d) < 1e-4:
            continue
        sa, sb, sc = a[0]**2 + a[1]**2, b[0]**2 + b[1]**2, c[0]**2 + c[1]**2
        center = ((sa * (b[1] - c[1]) + sb * (c[1] - a[1]) + sc * (a[1] - b[1])) / d,
                  (sa * (c[0] - b[0]) + sb * (a[0] - c[0]) + sc * (b[0] - a[0])) / d)
        radius = distance(a, center)
        if not 15 < radius < 60 or max(abs(distance(p, center) - radius) for p in coords) > 1.5:
            continue
        angles = {int((math.atan2(p[1] - center[1], p[0] - center[0]) + math.pi) /
                      (2 * math.pi) * 36) % 36 for p in coords}
        if len(angles) < 3:
            continue
        cluster = next((item for item in circles if distance(item['center'], center) < 6
                        and abs(item['radius'] - radius) < 12), None)
        if cluster is None:
            circles.append({'center': center, 'radius': radius,
                            'angles': set(angles), 'lanes': [lane_id]})
        else:
            cluster['angles'].update(angles)
            cluster['lanes'].append(lane_id)
    rings = [item for item in circles if len(item['angles']) >= 24 and
             len({metadata[lane]['road'] for lane in item['lanes']}) >= 3]
    protected = {metadata[lane]['junction'] for ring in rings for lane in ring['lanes']
                 if metadata[lane]['junction'] is not None}
    return protected, rings


def build_road_network(graph, metadata, original_network=None):
    """Contract intersection connectors and serial sections, preserving provenance."""
    protected, rings = roundabout_junctions(graph, metadata)
    endpoints = [(lane_id, end) for lane_id in graph.lines for end in (0, 1)]
    parent = {key: key for key in endpoints}

    def root(key):
        while parent[key] != key:
            parent[key] = parent[parent[key]]
            key = parent[key]
        return key

    def join(a, b):
        first, second = root(a), root(b)
        if first != second:
            parent[max(first, second)] = min(first, second)

    # Only the installed RoutingGraph may establish longitudinal connectivity.
    for lane_id, lane in graph.lanelets.items():
        for successor in graph.routing.following(lane):
            other = int(successor.id)
            if other in graph.lines:
                join((lane_id, 1), (other, 0))
    ring_roads = {metadata[lane]['road'] for ring in rings for lane in ring['lanes']}
    collapsed = {lane_id for lane_id, info in metadata.items()
                 if info['junction'] is not None and info['road'] not in ring_roads}
    for lane_id in collapsed:
        # A real intersection turn becomes a node; unrelated crossings do not.
        join((lane_id, 0), (lane_id, 1))

    sections = defaultdict(list)
    for lane_id, info in metadata.items():
        if lane_id not in collapsed and info['trusted']:
            sections[(info['road'], info['section'])].append(lane_id)
    for lane_ids in sections.values():
        for index, first in enumerate(sorted(lane_ids)):
            a = graph.lines[first]
            for second in sorted(lane_ids)[index + 1:]:
                b = graph.lines[second]
                same = distance(a[0], b[0]) + distance(a[-1], b[-1])
                reverse = distance(a[0], b[-1]) + distance(a[-1], b[0])
                pairs = [(0, 0), (1, 1)] if same <= reverse else [(0, 1), (1, 0)]
                if all(distance(a[0 if x == 0 else -1], b[0 if y == 0 else -1]) < 24
                       for x, y in pairs):
                    for x, y in pairs:
                        join((first, x), (second, y))

    clusters = defaultdict(list)
    for key in endpoints:
        clusters[root(key)].append(key)
    nodes, node_for, junction_lanes = {}, {}, {}
    for node_id, keys in enumerate(sorted(clusters.values(), key=min), 1):
        turn_lanes = sorted({lane_id for lane_id, _ in keys if lane_id in collapsed})
        ring_points = [graph.lines[lane_id][0 if end == 0 else -1] for lane_id, end in keys
                       if metadata[lane_id]['road'] in ring_roads]
        points = (ring_points if ring_points else
                  [sample_line(graph.lines[lane_id], 0.5) for lane_id in turn_lanes]
                  if turn_lanes else [graph.lines[lane_id][0 if end == 0 else -1]
                                      for lane_id, end in keys])
        nodes[node_id] = tuple(sum(p[axis] for p in points) / len(points) for axis in range(3))
        for key in keys:
            node_for[key] = node_id
        if turn_lanes:
            junction_lanes[node_id] = turn_lanes

    grouped = defaultdict(list)
    for lane_id, info in metadata.items():
        if lane_id in collapsed:
            continue
        a, b = node_for[(lane_id, 0)], node_for[(lane_id, 1)]
        grouped[(min(a, b), max(a, b), info['road'], info['section'])].append(lane_id)
    edges = {}
    for edge_id, ((a, b, road, section), lanes) in enumerate(sorted(grouped.items()), 1):
        samples = []
        for lane_id in lanes:
            coords = graph.lines[lane_id]
            forward = node_for[(lane_id, 0)] == a
            samples.append([sample_line(coords, step / 16 if forward else 1 - step / 16)
                            for step in range(17)])
        line = [tuple(sum(s[step][axis] for s in samples) / len(samples) for axis in range(3))
                for step in range(17)]
        line[0], line[-1] = nodes[a], nodes[b]
        edges[edge_id] = {'nodes': [a, b], 'lanelets': sorted(lanes),
                          'road_id': road, 'sections': [section], 'line': line}

    # Remove section boundaries on the same physical road, not real branches.
    while True:
        incident = defaultdict(list)
        for edge_id, edge in edges.items():
            for node in set(edge['nodes']):
                incident[node].append(edge_id)
        removable = next((node for node, ids in sorted(incident.items())
                          if len(ids) == 2 and node not in junction_lanes and
                          edges[ids[0]]['road_id'] == edges[ids[1]]['road_id'] and
                          edges[ids[0]]['nodes'][0] != edges[ids[0]]['nodes'][1] and
                          edges[ids[1]]['nodes'][0] != edges[ids[1]]['nodes'][1]), None)
        if removable is None:
            break
        first_id, second_id = incident[removable]
        first, second = edges[first_id], edges[second_id]
        a = next(node for node in first['nodes'] if node != removable)
        b = next(node for node in second['nodes'] if node != removable)
        if a == b:
            break  # Preserve a circulating road instead of flattening its cycle.
        left = first['line'] if first['nodes'][0] == a else list(reversed(first['line']))
        right = second['line'] if second['nodes'][0] == removable else list(reversed(second['line']))
        first.update(nodes=[a, b], line=left + right[1:],
                     lanelets=sorted(first['lanelets'] + second['lanelets']),
                     sections=sorted(set(first['sections'] + second['sections'])))
        del edges[second_id]
        del nodes[removable]

    used_nodes = {node for edge in edges.values() for node in edge['nodes']}
    nodes = {node: point for node, point in nodes.items() if node in used_nodes}
    if original_network:
        # Reuse existing road IDs after a verified map correction. Only the
        # newly recovered short road needs the next unused edge number.
        existing = {tuple(edge['lanelets']): key for key, edge in original_network['edges'].items()}
        next_id = max(existing.values()) + 1
        restored = {}
        for edge in edges.values():
            edge_id = existing.get(tuple(edge['lanelets']))
            if edge_id is None:
                edge_id, next_id = next_id, next_id + 1
            restored[edge_id] = edge
        edges = restored
    lane_to_edge = {lane_id: edge_id for edge_id, edge in edges.items()
                    for lane_id in edge['lanelets']}
    lane_to_node = {lane_id: node for node, lanes in junction_lanes.items() for lane_id in lanes}
    for edge in edges.values():
        edge['directions'] = []
        for source, target in (edge['nodes'], list(reversed(edge['nodes']))):
            entries = [lane for lane in edge['lanelets'] if node_for[(lane, 0)] == source]
            exits = [lane for lane in edge['lanelets'] if node_for[(lane, 1)] == target]
            if entries and exits:
                edge['directions'].append({'from': source, 'to': target,
                                           'entries': entries, 'exits': exits})
    return {'nodes': nodes, 'edges': edges, 'lane_to_edge': lane_to_edge,
            'lane_to_node': lane_to_node, 'lane_nodes': node_for,
            'protected_junctions': sorted(protected),
            'rings': [{'center': item['center'], 'radius': item['radius']} for item in rings],
            'uncertain_lanelets': [lane for lane, info in metadata.items() if not info['trusted']],
            'transition_lanes': [lane for lane, info in metadata.items() if info['junction'] is not None]}


def road_sequence(path, network):
    sequence = []
    for lane_id in path:
        edge = network['lane_to_edge'].get(lane_id)
        if edge is not None and (not sequence or sequence[-1] != edge):
            sequence.append(edge)
    return sequence


def cost_parts(graph, lane_ids, costs, transition_lanes=()):
    transitions = set(transition_lanes)
    base = sum(graph.lengths[lane] for lane in lane_ids if lane not in transitions)
    turn = sum(graph.lengths[lane] for lane in lane_ids if lane in transitions)
    congestion = sum(costs.components(lane)[0] for lane in lane_ids)
    obstacle = sum(costs.components(lane)[1] for lane in lane_ids)
    return {'base': base, 'transition': turn, 'congestion': congestion, 'obstacle': obstacle,
            'total': None if any(lane in costs.blocked for lane in lane_ids)
                     else base + turn + congestion + obstacle}


def road_edge_costs(graph, network, costs):
    result = {}
    for edge_id, edge in network['edges'].items():
        lanes = set(edge.get('region_lanes', edge['lanelets']))
        restricted = SimpleNamespace(
            lanelets={lane: graph.lanelets[lane] for lane in lanes}, lengths=graph.lengths,
            edges={lane: [other for other in graph.edges[lane] if other in lanes] for lane in lanes})
        directions = []
        for direction in edge['directions']:
            winner, amount = [], math.inf
            for source in direction['entries']:
                for target in direction['exits']:
                    path, candidate_cost, _ = dijkstra(restricted, source, target, costs)
                    if candidate_cost < amount:
                        winner, amount = path, candidate_cost
            if not winner:
                # Keep base/penalty information even when the entire direction is blocked.
                passive_costs = SimpleNamespace(blocked=set(), penalty=costs.penalty)
                for source in direction['entries']:
                    for target in direction['exits']:
                        path, candidate_cost, _ = dijkstra(restricted, source, target, passive_costs)
                        if candidate_cost < amount:
                            winner, amount = path, candidate_cost
            parts = cost_parts(graph, winner, costs, network.get('transition_lanes', ())) if winner else {
                'base': None, 'transition': None, 'congestion': None, 'obstacle': None, 'total': None}
            directions.append({'from': direction['from'], 'to': direction['to'],
                               'lanelets': winner, **parts})
        result[edge_id] = {'directions': directions,
                          'blocked': all(d['total'] is None for d in directions),
                          'affected_lanelets': sorted(set(edge.get('state_lanelets', edge['lanelets'])) & (costs.blocked |
                                      costs.congested() | costs.partial_obstacles))}
    return result


def route_contributions(graph, network, path, costs):
    """Charge junction turn lanelets to the next road, without losing any cost."""
    items, pending = [], []
    for lane_id in path:
        edge_id = network['lane_to_edge'].get(lane_id)
        if edge_id is None:
            pending.append(lane_id)
            continue
        if items and items[-1]['edge'] == edge_id and not pending:
            items[-1]['lanelets'].append(lane_id)
        else:
            items.append({'edge': edge_id, 'lanelets': pending + [lane_id]})
            pending = []
    if pending:
        if items:
            items[-1]['lanelets'].extend(pending)
        else:
            items.append({'edge': None, 'lanelets': pending})
    for item in items:
        item.update(cost_parts(graph, item['lanelets'], costs, network.get('transition_lanes', ())))
    return items


def second_shortest_path(graph, path, costs, via=(), excluded_edges=(), diagnostics=None):
    """K=2 Yen: distinct simple lanelet paths may share roads and lanelets.

    The input path must be the minimum under the same costs and restrictions.
    For the default (no waypoints), one set of spur searches proves rank two.
    Display-node merging never participates in candidate selection.
    """
    return best_road_alternative(graph, None, path, via, costs, excluded_edges,
                                 diagnostics=diagnostics, max_candidates=1,
                                 require_different_roads=False)


def road_path_signature(path, network, display_view=None):
    """Ordered outside-road segments; parallel lanes/turn variants are one path.

    Ring movement stays in the real lanelet path, not in road equivalence.
    Consecutive lanelets in one road are compressed; later revisits remain.
    """
    if display_view is None:
        return tuple(road_sequence(path, network))
    sequence = []
    for lane in path:
        edge = display_view['lane_to_edge'].get(lane)
        if edge is not None and (not sequence or sequence[-1] != edge):
            sequence.append(edge)
    return tuple(sequence)


def second_road_path(graph, network, path, costs, via=(), display_view=None,
                     diagnostics=None, max_candidates=256, quality_policy=None, max_seconds=None):
    """Cost-ordered lanelet search, grouping lanes by outside-road sequence.

    Keep real turn restrictions. Prune return trips before expanding them;
    filtering completed Yen paths alone wastes work on many lane variants.
    With quality_policy, return the cheapest qualifying distinct road path.
    Without it, retain the raw mathematical second-road result for audits.
    """
    if getattr(costs, 'query', None) is not None:
        report = diagnostics if diagnostics is not None else {}
        chosen = road_path_signature(path, network, display_view)
        primary = costs.summary(path)
        rejected = []
        def accept(candidate, amount):
            if road_path_signature(candidate, network, display_view) == chosen:
                return False
            metrics = costs.summary(candidate)
            policy = quality_policy or {}
            if (policy.get('enabled', False) and primary['distance_m'] and primary['total'] and
                    metrics['distance_m'] > primary['distance_m']*float(policy['max_distance_ratio']) and
                    amount > primary['total']*float(policy['max_cost_ratio'])):
                rejected.append(candidate)
                return False
            return True
        if not path:
            return [], math.inf
        candidate, amount, elapsed = costs.search(graph, path[0], path[-1], via, accept=accept,
                                                   goal_directed=True, max_seconds=max_seconds)
        report.update(costs.diagnostics, selection='SECOND_DISTINCT_ROAD_PATH',
                      quality_rejected_candidates=len(rejected), calculation_ms=elapsed)
        return candidate, amount
    report = diagnostics if diagnostics is not None else {}
    report['selection'] = 'SECOND_DISTINCT_ROAD_PATH'
    if not path:
        report.update(reason='NO VALID START/GOAL ROUTE', search_complete=True, examined_states=0)
        return [], math.inf
    started = perf_counter()
    chosen = road_path_signature(path, network, display_view)
    policy = quality_policy or {}
    limits = None
    if policy.get('enabled', False):
        distance_ratio = float(policy['max_distance_ratio'])
        cost_ratio = float(policy['max_cost_ratio'])
        if not all(math.isfinite(v) and v >= 1.0 for v in (distance_ratio, cost_ratio)):
            raise ValueError('alternative quality ratios must be finite and >= 1')
        primary_distance = sum(graph.lengths[lane] for lane in path)
        primary_cost = sum(graph.lengths[lane]+costs.penalty(lane) for lane in path)
        if primary_distance <= 0 or primary_cost <= 0:
            raise ValueError('alternative quality policy requires positive primary metrics')
        limits = (primary_distance*distance_ratio, primary_cost*cost_ratio)
        report['quality_policy'] = dict(max_distance_ratio=distance_ratio,
            max_cost_ratio=cost_ratio, reject_when='BOTH_EXCEEDED',
            primary_distance_m=primary_distance, primary_cost=primary_cost)
    quality_rejected, quality_pruned = 0, 0
    rejected_examples = []
    # Pruning is valid only when every extension has nonnegative distance/cost.
    monotone = limits is not None and all(graph.lengths[lane] >= 0 and
        graph.lengths[lane]+costs.penalty(lane) >= 0 for lane in graph.lanelets)
    mapping = (display_view or network)['lane_to_edge']
    start, goal = path[0], path[-1]
    roads = (mapping[start],) if start in mapping else ()
    progress = 1 if via and start == via[0] else 0
    queue = [(graph.lengths[start]+costs.penalty(start), (start,), roads, progress,
              graph.lengths[start])]
    examined, rejected = 0, 0
    limit = max_candidates * len(graph.lanelets)
    while queue and examined < limit:
        amount, lanes, roads, progress, physical_distance = heapq.heappop(queue)
        examined += 1
        current = lanes[-1]
        if current == goal:
            if progress == len(via) and roads != chosen:
                if limits and physical_distance > limits[0] and amount > limits[1]:
                    quality_rejected += 1
                    if len(rejected_examples) < 5:
                        rejected_examples.append(dict(road_signature=roads,
                            distance_m=physical_distance, cost=amount,
                            distance_ratio=physical_distance/primary_distance,
                            cost_ratio=amount/primary_cost,
                            shared_lanelet_distance_m=sum(graph.lengths[lane]
                                for lane in set(lanes)&set(path)),
                            reason='EXCESSIVE_COST_AND_DISTANCE_STRETCH'))
                    continue
                if limits:
                    report['selected_quality_metrics'] = dict(distance_m=physical_distance,
                        cost=amount, distance_ratio=physical_distance/primary_distance,
                        cost_ratio=amount/primary_cost,
                        shared_lanelet_distance_m=sum(graph.lengths[lane]
                            for lane in set(lanes)&set(path)))
                report.update(reason='SECOND DISTINCT ROAD PATH', search_complete=True,
                    examined_states=examined, rejected_road_revisits=rejected,
                    road_signature=chosen, alternative_signature=roads,
                    quality_rejected_candidates=quality_rejected,
                    quality_pruned_prefixes=quality_pruned,
                    quality_rejected_examples=rejected_examples,
                    calculation_ms=(perf_counter()-started)*1000)
                return list(lanes), amount
            continue
        # First observe the cheapest distinct candidate for an auditable
        # rejection. Afterwards, extensions already exceeding BOTH limits
        # cannot qualify. This does not assume that later higher-cost paths
        # have greater physical distance (traffic penalties may differ).
        if monotone and quality_rejected and physical_distance > limits[0] and amount > limits[1]:
            quality_pruned += 1
            continue
        # A continuation cannot use earlier lanelets or completed roads. A
        # reachability check prunes dead branches without inventing connections.
        forbidden = costs.blocked | set(lanes[:-1])
        earlier = set(roads[:-1])
        allowed = {lane for lane in graph.lanelets
                   if lane not in forbidden and mapping.get(lane) not in earlier}
        reached, pending = {current}, [current]
        while pending and goal not in reached:
            for target in graph.edges[pending.pop()]:
                if target in allowed and target not in reached:
                    reached.add(target); pending.append(target)
        if goal not in reached:
            continue
        for target in graph.edges[current]:
            if target in costs.blocked or target in lanes:
                continue
            road = mapping.get(target)
            following = roads
            if road is not None and (not roads or road != roads[-1]):
                if road in roads:
                    rejected += 1
                    continue
                following = roads+(road,)
            next_progress = progress + int(progress < len(via) and target == via[progress])
            heapq.heappush(queue, (amount+graph.lengths[target]+costs.penalty(target),
                                  lanes+(target,), following, next_progress,
                                  physical_distance+graph.lengths[target]))
    report.update(reason=('ROAD PATH SEARCH LIMIT' if queue else
                          'NO ALTERNATIVE WITHIN QUALITY POLICY' if quality_rejected else
                          'NO DISTINCT ROAD PATH WITHOUT REPEATED ROADS'),
                  search_complete=not queue, examined_states=examined,
                  rejected_road_revisits=rejected, road_signature=chosen,
                  quality_rejected_candidates=quality_rejected,
                  quality_pruned_prefixes=quality_pruned,
                  quality_rejected_examples=rejected_examples,
                  calculation_ms=(perf_counter()-started)*1000)
    return [], math.inf


def best_road_alternative(graph, network, path, via, costs, excluded_edges=(),
                          display_view=None, diagnostics=None, max_candidates=256,
                          require_different_roads=True):
    """Yen deviations: a detour may keep all original roads and add other roads.

    RViz ranks road sequences through second_road_path. The separate mathematical
    lanelet K=2 helper remains available for algorithm verification.
    """
    report = diagnostics if diagnostics is not None else {}
    report['selection'] = ('DIFFERENT_ROAD_DETOUR' if require_different_roads
                           else 'SECOND_SHORTEST_LOOPLESS_LANELET_PATH')
    if not path:
        report.update(reason="NO VALID START/GOAL ROUTE", examined_paths=0)
        return [], math.inf
    def signature(candidate):
        if not require_different_roads:
            return tuple(candidate)
        return road_path_signature(candidate, network, display_view)
    chosen = signature(path)
    accepted, queue, queued = [path], [], {tuple(path)}
    forbidden = set(excluded_edges)
    began = perf_counter()
    rejected_repeats = 0
    for _ in range(max_candidates):
        last = accepted[-1]
        for index in range(len(last)-1):
            prefix = last[:index+1]
            blocked = costs.blocked | set(prefix[:-1])
            removed = forbidden | {(old[index], old[index+1]) for old in accepted
                                   if len(old) > index+1 and old[:index+1] == prefix}
            restricted = SimpleNamespace(lanelets=graph.lanelets, lengths=graph.lengths,
                edges={lane: [t for t in targets if (lane, t) not in removed]
                       for lane, targets in graph.edges.items()})
            remaining = list(via)
            for lane in prefix:
                if remaining and lane == remaining[0]:
                    remaining.pop(0)
            proxy = SimpleNamespace(blocked=blocked, penalty=costs.penalty)
            spur, _, _ = dijkstra_via(restricted, prefix[-1], path[-1], remaining, proxy)
            candidate = prefix[:-1]+spur if spur else []
            key = tuple(candidate)
            if candidate and len(candidate) != len(set(candidate)):
                rejected_repeats += 1
            if (candidate and key not in queued and len(candidate) == len(set(candidate)) and
                    not any(pair in forbidden for pair in zip(candidate, candidate[1:]))):
                queued.add(key)
                amount = sum(graph.lengths[lane]+costs.penalty(lane) for lane in candidate)
                heapq.heappush(queue, (amount, key))
        if not queue:
            report.update(reason=("NO DISTINCT SIMPLE START/GOAL PATH" if not require_different_roads else
                                 "SIMPLE PATH SEARCH EXHAUSTED; REMAINING VARIANTS USE THE SAME ROADS"
                                 if not rejected_repeats else "NO SIMPLE ALTERNATIVE FOUND; REPEATED-LANE SPURS REJECTED"),
                          examined_paths=len(accepted), search_complete=not rejected_repeats,
                          rejected_repeated_lane_spurs=rejected_repeats,
                          calculation_ms=(perf_counter()-began)*1000,
                          start=path[0], goal=path[-1], waypoints=list(via),
                          **({'road_signature': chosen} if require_different_roads else {}))
            return [], math.inf
        amount, key = heapq.heappop(queue)
        candidate = list(key)
        accepted.append(candidate)
        if not require_different_roads or signature(candidate) != chosen:
            # With ordered waypoints, a shortest spur can revisit another leg.
            # Do not claim an exact rank when such spur searches were rejected.
            report.update(reason=("VALID DIFFERENT ROAD PATH" if require_different_roads else
                                  "SECOND SHORTEST SIMPLE LANELET PATH" if not rejected_repeats else
                                  "WAYPOINT SPUR SEARCH INCOMPLETE"), examined_paths=len(accepted),
                          search_complete=not rejected_repeats,
                          rejected_repeated_lane_spurs=rejected_repeats,
                          calculation_ms=(perf_counter()-began)*1000,
                          start=path[0], goal=path[-1], waypoints=list(via),
                          **({'road_signature': chosen, 'alternative_signature': signature(candidate)}
                             if require_different_roads else {}))
            if rejected_repeats and not require_different_roads:
                return [], math.inf
            return candidate, amount
    report.update(reason="SEARCH LIMIT; NO DIFFERENT ROAD FOUND WITHIN THE CANDIDATE LIMIT",
                  examined_paths=len(accepted), search_complete=False,
                  calculation_ms=(perf_counter()-began)*1000)
    return [], math.inf


def public_network(network):
    return {key: network[key] for key in ('nodes', 'edges', 'protected_junctions',
                                        'rings', 'uncertain_lanelets')}


def collapse_display_junctions(graph, network, metadata, nodes, edges, region, ports):
    """Hide verified internal turn edges; a shared display dot is NOT a turn rule."""
    known = defaultdict(set)
    for lane, node in network['lane_to_node'].items():
        if lane not in region:
            known[node].add(metadata[lane]['junction'])
    protected = {port['node'] for port in ports.values()}
    junctions = {}
    for edge_id, edge in list(edges.items()):
        if edge_id not in edges or edge.get('ring_sector') or set(edge['nodes']) & protected:
            continue
        labels = {metadata[lane].get('display_junction') for lane in edge['lanelets']}
        if len(labels) != 1 or None in labels or set(edge['lanelets']) & region:
            continue
        junction = next(iter(labels))
        a, b = edge['nodes']
        if a == b or any(known[node] - {junction} for node in (a, b)):
            continue
        anchors = [node for node in (a, b) if junction in known[node]]
        if not anchors:
            continue
        # Require installed longitudinal links at BOTH ends, not coordinate
        # proximity or a CARLA junction label alone.
        if not all(graph.routing.previous(graph.lanelets[lane]) and
                   graph.routing.following(graph.lanelets[lane]) and
                   {network['lane_nodes'][(lane, end)] for end in (0, 1)} == {a, b}
                   for lane in edge['lanelets']):
            continue
        keep = min(anchors)
        remove = b if keep == a else a
        data = junctions.setdefault(keep, {'junction_id': junction, 'lanelets': [],
                                         'source_edges': [], 'source_nodes': [keep]})
        # Include parallel turns already connecting these SAME original nodes.
        internal = [key for key, value in edges.items()
                    if not value.get('ring_sector') and set(value['nodes']) == {a, b} and
                    all(metadata[lane].get('display_junction') == junction and
                        graph.routing.previous(graph.lanelets[lane]) and
                        graph.routing.following(graph.lanelets[lane])
                        for lane in value['lanelets'])]
        for key in internal:
            data['lanelets'].extend(edges[key]['lanelets'])
            data['source_edges'].extend(edges[key]['source_edges'])
            del edges[key]
        data['source_nodes'].append(remove)
        known[keep].update(known[remove])
        for value in edges.values():
            if remove not in value['nodes']:
                continue
            value['nodes'] = [keep if node == remove else node for node in value['nodes']]
            value['directions'] = [{**direction,
                'from': keep if direction['from'] == remove else direction['from'],
                'to': keep if direction['to'] == remove else direction['to']}
                for direction in value['directions']]
            # Every incident edge reaches exactly the representative dot.
            value['line'] = list(value['line'])
            value['line'][0] = nodes[value['nodes'][0]]
            value['line'][-1] = nodes[value['nodes'][1]]
        # Endpoint rewiring above must leave the protected polygon untouched.
    return junctions


def merge_display_directions(edges, metadata):
    """Combine opposite carriageways for display, retaining directed witnesses."""
    groups = defaultdict(list)
    for key, edge in edges.items():
        if edge.get('ring_sector') or len(set(edge['nodes'])) != 2:
            continue
        labels = {(metadata[lane]['road'], metadata[lane]['section'])
                  for lane in edge['lanelets'] if metadata[lane]['trusted']}
        if len(labels) != 1 or not all(metadata[lane]['trusted'] and
                metadata[lane]['junction'] is None for lane in edge['lanelets']):
            continue
        groups[(tuple(sorted(edge['nodes'])), next(iter(labels)))].append(key)
    for ids in groups.values():
        if len(ids) != 2:
            continue
        keep, remove = sorted(ids)
        first, second = edges[keep], edges[remove]
        directions = [{(d['from'], d['to']) for d in edge['directions']}
                      for edge in (first, second)]
        if any(len(d) != 1 for d in directions):
            continue
        a, b = next(iter(directions[0]))
        if directions[1] != {(b, a)}:
            continue
        right = second['line'] if second['nodes'] == first['nodes'] else list(reversed(second['line']))
        lines = [[sample_line(line, i / 32) for i in range(33)]
                 for line in (first['line'], right)]
        edges[keep] = {**first,
            'line': [tuple((lines[0][i][axis] + lines[1][i][axis]) / 2
                           for axis in range(3)) for i in range(33)],
            'lanelets': sorted(set(first['lanelets'] + second['lanelets'])),
            'source_edges': sorted(set(first['source_edges'] + second['source_edges'])),
            'directions': first['directions'] + second['directions'],
            'merged_opposite_directions': True}
        del edges[remove]


def simplify_display(graph, network, metadata):
    """Display-only corridors and verified roundabout port-to-port movements.

    Original lanelets, legal transitions and road IDs remain in `network`.
    A polygon sector needs a real directed lanelet-path witness before drawing.
    """
    zero = SimpleNamespace(blocked=set(), penalty=lambda _: 0.0)
    nodes = dict(network['nodes'])
    edges = {key: {**edge, 'source_edges': [key]} for key, edge in network['edges'].items()}
    # Contracted intersection endpoints can leave an unclassified turn or a
    # short serial road fragment with both ends at the same diagram dot.
    # Drawing it back to that dot invents a loop/spike. Keep the Native graph
    # and source network intact; only fold its display representation.
    folded_self_loops = []
    for edge_id, edge in list(edges.items()):
        if edge['nodes'][0] != edge['nodes'][1]:
            continue
        members = edge['lanelets']
        labels = {metadata[lane].get('display_junction') for lane in members}
        if (len(labels) == 1 and None not in labels and
                not labels.intersection(network.get('protected_junctions', ())) and all(
                graph.routing.previous(graph.lanelets[lane]) and
                graph.routing.following(graph.lanelets[lane]) for lane in members)):
            # This is an internal turn already represented by the junction dot.
            del edges[edge_id]
            folded_self_loops.append({'edge': edge_id, 'into': None,
                                      'lanelets': list(members), 'reason': 'INTERNAL_JUNCTION'})
            continue
        candidates = [key for key, other in edges.items() if key != edge_id and
                      other['nodes'][0] != other['nodes'][1] and
                      edge['nodes'][0] in other['nodes'] and
                      other.get('road_id') == edge.get('road_id') and
                      all(metadata[lane]['trusted'] for lane in members + other['lanelets']) and
                      all(any(int(neighbor.id) in other['lanelets'] for neighbor in
                              list(graph.routing.previous(graph.lanelets[lane])) +
                              list(graph.routing.following(graph.lanelets[lane])))
                          for lane in members)]
        if len(candidates) == 1:
            target = candidates[0]
            edges[target]['lanelets'] = sorted(set(edges[target]['lanelets'] + members))
            edges[target]['source_edges'] += edge['source_edges']
            del edges[edge_id]
            folded_self_loops.append({'edge': edge_id, 'into': target,
                                      'lanelets': list(members), 'reason': 'SERIAL_FRAGMENT'})
    transition_lanes = {lane for lane, info in metadata.items() if info['junction'] is not None}
    region, sectors, ports = set(), [], {}
    if network['rings']:
        ring = network['rings'][0]
        center, radius = ring['center'], ring['radius']
        # Region classification does not establish any connection.
        region = {lane for lane, coords in graph.lines.items()
                  if max(distance(point, center) for point in coords) < radius + 35}
        inside_edges = {edge_id for edge_id, edge in edges.items()
                        if set(edge['lanelets']) <= region}
        outside = set(edges) - inside_edges
        for edge_id in sorted(outside):
            edge = edges[edge_id]
            entries, exits, boundary_points = set(), set(), []
            for lane in edge['lanelets']:
                successors = {int(other.id) for other in graph.routing.following(graph.lanelets[lane])}
                predecessors = {int(other.id) for other in graph.routing.previous(graph.lanelets[lane])}
                if successors & region:
                    entries.update(successors & region)
                    boundary_points.append(graph.lines[lane][-1])
                if predecessors & region:
                    exits.update(predecessors & region)
                    boundary_points.append(graph.lines[lane][0])
            if not boundary_points:
                continue
            mean = tuple(sum(p[i] for p in boundary_points) / len(boundary_points) for i in range(3))
            node = min(edge['nodes'], key=lambda n: distance(nodes[n], mean))
            angle = math.atan2(mean[1] - center[1], mean[0] - center[0])
            nodes[node] = (center[0] + radius * math.cos(angle),
                           center[1] + radius * math.sin(angle), mean[2])
            ports[edge_id] = {'node': node, 'angle': angle,
                              'entries': sorted(entries), 'exits': sorted(exits)}
            # An approach line ends at its verified circulation port.
            edge['line'] = list(edge['line'])
            edge['line'][0 if edge['nodes'][0] == node else -1] = nodes[node]
        ordered = sorted(ports, key=lambda e: ports[e]['angle'])
        # Infer circulation direction from the actual directed circular lanelets.
        _, rings = roundabout_junctions(graph, metadata)
        signed = sum((a[0]-center[0])*(b[1]-center[1]) -
                     (a[1]-center[1])*(b[0]-center[0])
                     for lane in rings[0]['lanes']
                     for a, b in zip(graph.lines[lane], graph.lines[lane][1:]))
        if signed < 0:
            ordered.reverse()
        restricted = SimpleNamespace(lanelets={lane: graph.lanelets[lane] for lane in region},
                                     lengths=graph.lengths,
                                     edges={lane: [t for t in graph.edges[lane] if t in region] for lane in region})
        zero = SimpleNamespace(blocked=set(), penalty=lambda _: 0.0)
        unused_ids = sorted(inside_edges)
        circular_lanes = set(rings[0]['lanes'])
        for source, target in zip(ordered, ordered[1:] + ordered[:1]):
            winner, amount = [], math.inf
            for entry in ports[source]['entries']:
                for exit_ in ports[target]['exits']:
                    path, cost, _ = dijkstra(restricted, entry, exit_, zero)
                    if cost < amount:
                        winner, amount = path, cost
            approach_witness = winner[:]
            entries, exits = ports[source]['entries'], ports[target]['exits']
            if not winner:
                # A circulation sector may exist although this particular approach
                # cannot take that exit. Keep its actual inner/outer lane binding.
                a0, b0 = ports[source]['angle'], ports[target]['angle']
                arc = (b0-a0) % (2*math.pi)
                def angle_at(lane, end):
                    point = graph.lines[lane][0 if end == 0 else -1]
                    return math.atan2(point[1]-center[1], point[0]-center[0])
                def angular_distance(a, b):
                    return abs((a-b+math.pi) % (2*math.pi)-math.pi)
                entries = [lane for lane in circular_lanes if angular_distance(angle_at(lane, 0), a0) < .18]
                exits = [lane for lane in circular_lanes if angular_distance(angle_at(lane, 1), b0) < .18]
                local = {lane for lane in region if
                         (math.atan2(sample_line(graph.lines[lane], .5)[1]-center[1],
                                     sample_line(graph.lines[lane], .5)[0]-center[0])-a0) % (2*math.pi) < arc}
                arc_graph = SimpleNamespace(lanelets={lane: graph.lanelets[lane] for lane in local},
                    lengths=graph.lengths, edges={lane: [t for t in graph.edges[lane] if t in local] for lane in local})
                for entry in entries:
                    for exit_ in exits:
                        path, cost, _ = dijkstra(arc_graph, entry, exit_, zero)
                        if cost < amount:
                            winner, amount = path, cost
            if not winner:
                continue  # Never invent a missing circulation connection.
            a, b = ports[source]['angle'], ports[target]['angle']
            span = (b-a) % (2*math.pi) if signed >= 0 else -((a-b) % (2*math.pi))
            candidates = []
            for candidate in unused_ids:
                members = set(network['edges'][candidate]['lanelets']) & circular_lanes
                for member in members:
                    point = sample_line(graph.lines[member], .5)
                    angle = math.atan2(point[1]-center[1], point[0]-center[0])
                    if (angle-a) % (2*math.pi) < span:
                        candidates.append(candidate)
            edge_id = min(candidates) if candidates else unused_ids[0]
            unused_ids.remove(edge_id)
            state_lanes = []
            for lane in region:
                point = sample_line(graph.lines[lane], .5)
                angle = math.atan2(point[1]-center[1], point[0]-center[0])
                if (angle-a) % (2*math.pi) < span:
                    state_lanes.append(lane)
            # Two polygon sides follow the ring; never cut through its center.
            coords = [(center[0]+radius*math.cos(a+span*f),
                       center[1]+radius*math.sin(a+span*f), 0.0) for f in (0, .5, 1)]
            edges[edge_id] = {'nodes': [ports[source]['node'], ports[target]['node']],
                'line': coords, 'lanelets': winner, 'source_edges': sorted({
                    network['lane_to_edge'][lane] for lane in winner if lane in network['lane_to_edge']}),
                'directions': [{'from': ports[source]['node'], 'to': ports[target]['node'],
                                'entries': entries, 'exits': exits}],
                'ring_sector': True, 'region_lanes': sorted(region), 'state_lanelets': sorted(state_lanes),
                'entry_road': source, 'exit_road': target, 'witness_lanelets': winner,
                'angle': a, 'span': span, 'approach_witness': approach_witness,
                'approach_exit_available': bool(approach_witness)}
            sectors.append(edge_id)
        edges = {edge: value for edge, value in edges.items()
                 if edge not in inside_edges or edge in sectors}
    junctions = collapse_display_junctions(graph, network, metadata, nodes, edges, region, ports)
    node_aliases = {source: node for node, data in junctions.items() for source in data['source_nodes']}
    # Contract only serial vertices whose actual lanelets can be traversed.
    # CARLA road ID changes are not necessarily physical junctions.
    node_lanes = defaultdict(list)
    for lane, node in network['lane_to_node'].items():
        if lane not in region:
            node_lanes[node].append(lane)
    while True:
        incident = defaultdict(list)
        for edge_id, edge in edges.items():
            for node in set(edge['nodes']):
                incident[node].append(edge_id)
        merged = False
        for node, ids in sorted(incident.items()):
            if len(ids) != 2 or node in junctions or any(edges[e].get('ring_sector') for e in ids):
                continue
            first, second = (edges[e] for e in ids)
            if first['nodes'][0] == first['nodes'][1] or second['nodes'][0] == second['nodes'][1]:
                continue
            a = next(n for n in first['nodes'] if n != node)
            b = next(n for n in second['nodes'] if n != node)
            # A normal road can have a verified turnaround loop. Keep its
            # curved geometry as a self-loop instead of a tiny separate edge.
            # Roundabout sectors are protected above and never enter here.
            members = set(first['lanelets'] + second['lanelets'] + node_lanes[node])
            crossing = any(t in set(second['lanelets']) for lane in first['lanelets'] for t in graph.edges[lane])
            crossing |= any(t in set(first['lanelets']) for lane in second['lanelets'] for t in graph.edges[lane])
            crossing |= bool(node_lanes[node])  # Real collapsed turn paths, verified by costing below.
            if not crossing:
                continue
            left = first['line'] if first['nodes'][0] == a else list(reversed(first['line']))
            right = second['line'] if second['nodes'][0] == node else list(reversed(second['line']))
            keep, remove = min(ids), max(ids)
            combined = {'nodes': [a, b], 'line': left + right[1:], 'lanelets': sorted(members),
                        'source_edges': sorted(first['source_edges'] + second['source_edges']),
                        'directions': []}
            for source, target in dict.fromkeys(((a, b), (b, a))):
                entries = [lane for lane in members if node_aliases.get(
                    network['lane_nodes'][(lane, 0)], network['lane_nodes'][(lane, 0)]) == source]
                exits = [lane for lane in members if node_aliases.get(
                    network['lane_nodes'][(lane, 1)], network['lane_nodes'][(lane, 1)]) == target]
                if entries and exits:
                    restricted = SimpleNamespace(lanelets={lane: graph.lanelets[lane] for lane in members},
                        lengths=graph.lengths, edges={lane: [t for t in graph.edges[lane] if t in members] for lane in members})
                    if any(dijkstra(restricted, s, t, zero)[0] for s in entries for t in exits):
                        combined['directions'].append({'from': source, 'to': target, 'entries': entries, 'exits': exits})
            if not combined['directions']:
                continue
            representatives = []
            for direction in combined['directions']:
                winner, amount = [], math.inf
                for entry in direction['entries']:
                    for exit_ in direction['exits']:
                        path, value, _ = dijkstra(restricted, entry, exit_, zero)
                        if value < amount:
                            winner, amount = path, value
                if winner:
                    coords = [p for lane in winner for p in graph.lines[lane]]
                    if direction['from'] != a:
                        coords.reverse()
                    representatives.append([sample_line(coords, step/32) for step in range(33)])
            if representatives:
                combined['line'] = [tuple(sum(line[step][axis] for line in representatives)/len(representatives)
                                          for axis in range(3)) for step in range(33)]
                combined['line'][0], combined['line'][-1] = nodes[a], nodes[b]
            edges[keep] = combined
            del edges[remove]
            merged = True
            break
        if not merged:
            break
    merge_display_directions(edges, metadata)
    used = {node for edge in edges.values() for node in edge['nodes']}
    lookup = {lane: edge_id for edge_id, edge in edges.items() if not edge.get('ring_sector')
              for lane in edge['lanelets']}
    return {'nodes': {node: point for node, point in nodes.items() if node in used}, 'edges': edges,
            'lane_to_edge': lookup, 'transition_lanes': sorted(transition_lanes),
            'region_lanes': sorted(region), 'sectors': sectors, 'ports': ports,
            'center': network['rings'][0]['center'] if network['rings'] else None,
            'junctions': junctions,
            'folded_self_loops': folded_self_loops,
            'source_network': network}


def display_route_sections(graph, view, path, costs):
    """Partition actual Dijkstra entry costs; projection never changes the path."""
    items, pending = [], []
    region = set(view['region_lanes'])
    index = 0
    while index < len(path):
        lane = path[index]
        if lane in region:
            end = index
            while end < len(path) and path[end] in region:
                end += 1
            run = path[index:end]
            previous = view['source_network']['lane_to_edge'].get(path[index-1]) if index else None
            following = view['source_network']['lane_to_edge'].get(path[end]) if end < len(path) else None
            chain, current, seen = [], previous, set()
            while current != following and current not in seen and current in view['ports']:
                seen.add(current)
                sector = next((e for e in view['sectors'] if view['edges'][e]['entry_road'] == current), None)
                if sector is None:
                    break
                chain.append(sector)
                current = view['edges'][sector]['exit_road']
            if not chain or current != following:
                # Start/Goal inside the region: use the actual lanelet's phase.
                chain = []
                for member in run:
                    point = sample_line(graph.lines[member], .5)
                    angle = math.atan2(point[1]-view['center'][1], point[0]-view['center'][0])
                    sector = next((e for e in view['sectors']
                        if (angle-view['edges'][e]['angle']) % (2*math.pi) < view['edges'][e]['span']), None)
                    if sector is not None and sector not in chain:
                        chain.append(sector)
            if not chain:
                items.append({'edge': None, 'lanelets': pending + run})
                pending = []
            else:
                buckets = {edge: [] for edge in chain}
                for member in pending + run:
                    point = sample_line(graph.lines[member], .5)
                    angle = math.atan2(point[1]-view['center'][1], point[0]-view['center'][0])
                    sector = next((e for e in chain if
                        (angle-view['edges'][e]['angle']) % (2*math.pi) < view['edges'][e]['span']), chain[0])
                    buckets[sector].append(member)
                pending = []
                items.extend({'edge': e, 'lanelets': buckets[e]} for e in chain)
            index = end
            continue
        edge_id = view['lane_to_edge'].get(lane)
        if edge_id is None:
            pending.append(lane)
        elif items and items[-1]['edge'] == edge_id:
            items[-1]['lanelets'].extend(pending + [lane])
            pending = []
        else:
            items.append({'edge': edge_id, 'lanelets': pending + [lane]})
            pending = []
        index += 1
    if pending:
        if items:
            items[-1]['lanelets'].extend(pending)
        else:
            items.append({'edge': None, 'lanelets': pending})
    for item in items:
        item.update(cost_parts(graph, item['lanelets'], costs, view['transition_lanes']))
    return items


def audit_connectivity(graph, network, view):
    """Diagnose close endpoints, never use proximity to add an edge."""
    gaps = []
    for lane_id, lane in graph.lanelets.items():
        if graph.routing.following(lane):
            continue
        endpoint = graph.lines[lane_id][-1]
        near = sorted((distance(endpoint, coords[0]), other) for other, coords in graph.lines.items()
                      if other != lane_id)
        if not near or near[0][0] > .25:
            continue
        error, other = near[0]
        target = graph.lanelets[other]
        end_ids = [int(lane.leftBound[-1].id), int(lane.rightBound[-1].id)]
        start_ids = [int(target.leftBound[0].id), int(target.rightBound[0].id)]
        gaps.append({'from_lanelet': lane_id, 'to_lanelet': other,
                     'centerline_gap_m': error, 'end_boundary_ids': end_ids,
                     'start_boundary_ids': start_ids,
                     'classification': 'A_MAP_TOPOLOGY_GAP' if end_ids != start_ids else 'B_ROUTING_RULE_OR_DIRECTION',
                     'action': 'PRESERVED; NO SYNTHETIC CONNECTION'})
    lost = []
    for lane_id, lane in graph.lanelets.items():
        for successor in graph.routing.following(lane):
            target = int(successor.id)
            if target in graph.lines and network['lane_nodes'][(lane_id, 1)] != network['lane_nodes'][(target, 0)]:
                lost.append([lane_id, target])
    short = []
    display_sources = {source: edge for edge, data in view['edges'].items()
                       for source in data['source_edges']}
    for edge_id, edge in network['edges'].items():
        minimum = min(graph.lengths[lane] for lane in edge['lanelets'])
        if minimum < 3:
            short.append({'source_edge': edge_id, 'minimum_lanelet_length_m': minimum,
                          'lanelets': edge['lanelets'], 'display_edge': display_sources.get(edge_id),
                          'action': ('CIRCULATION/TRANSITION COST RETAINED' if set(edge['lanelets']) <= set(view['region_lanes'])
                                     else 'SERIAL FRAGMENTS FOLDED' if display_sources.get(edge_id) != edge_id
                                     else 'REAL BRANCH/END RETAINED')})
    return {'directed_following_links_lost': lost, 'near_but_not_connected': gaps,
            'short_edges': short, 'source_nodes': len(network['nodes']), 'source_edges': len(network['edges']),
            'display_nodes': len(view['nodes']), 'display_edges': len(view['edges']),
            'ring_sector_witnesses': {edge: view['edges'][edge]['witness_lanelets'] for edge in view['sectors']},
            'ring_approach_exit_restrictions': {edge: view['edges'][edge]['approach_exit_available'] for edge in view['sectors']},
            'collapsed_display_junctions': view.get('junctions', {}),
            'display_is_projection_not_a_routing_graph': True}


def directed_road_signature(graph, path, network, display_view):
    """Display-road sequence plus travel direction; not a feasibility proof.

    Native lanelet witnesses still validate junction/ring connectivity. Parallel
    lanes share a token; opposite travel on a merged road does not.
    """
    from dynamic_routing.route_geometry import project
    result = []
    for lane in path:
        edge = display_view['lane_to_edge'].get(lane)
        if edge is None:
            continue
        reference = display_view['edges'][edge]['line']
        points = graph.lines.get(lane, [])
        if len(points) < 2 or len(reference) < 2:
            return ()
        a,b = project(reference,points[0]),project(reference,points[-1])
        delta = b[1]-a[1]
        if abs(delta) < 1e-6:
            return ()  # Direction unresolved: never assert route equality.
        token = (edge,1 if delta>0 else -1)
        if not result or result[-1] != token:
            result.append(token)
    return tuple(result)


def active_route_witness(graph, segments, start, goal):
    """Find a Native-connected witness through the accepted segment order.

    This describes an accepted corridor, NOT BPP dynamic safety or a new route
    proposal. In particular a distance guard rejecting a future lane change
    cannot erase the route already accepted by Mission Planner.
    """
    import heapq
    from itertools import count
    groups=[set(int(p.id) for p in section.primitives) for section in segments]
    if not groups or start not in graph.lanelets or goal not in groups[-1]:
        return [], 'ENDPOINT_NOT_IN_ACCEPTED_CORRIDOR'
    queue=[];serial=count();visited=set()
    for i,group in enumerate(groups):
        if start in group:heapq.heappush(queue,(0.,next(serial),i,start,(start,)))
    while queue:
        distance,_,index,lane,path=heapq.heappop(queue)
        if (index,lane) in visited:continue
        visited.add((index,lane))
        if lane==goal and index==len(groups)-1:return list(path),'NATIVE_SEGMENT_ORDER_CONFIRMED'
        # A lanelet may occur in consecutive alternative segments. Advancing
        # that occurrence is not a physical movement or a synthetic edge.
        if index+1<len(groups) and lane in groups[index+1]:
            heapq.heappush(queue,(distance,next(serial),index+1,lane,path))
        for target in graph.edges.get(lane,()):
            if target not in graph.lanelets:continue
            for j in (index,index+1):
                if j<len(groups) and target in groups[j] and (j,target) not in visited:
                    heapq.heappush(queue,(distance+graph.lengths[target],next(serial),j,target,path+(target,)))
    return [], 'NO_NATIVE_WITNESS_IN_ACCEPTED_SEGMENT_ORDER'
