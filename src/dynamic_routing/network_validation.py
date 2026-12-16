"""Read-only Town03 connectivity audit; static checks are not driving evidence.

Run inside the existing Autoware container. CARLA is a passive static-map
source. Native Autoware evidence comes from the existing RouteHandler helper.
"""
import argparse
from collections import Counter
import copy
import json
from pathlib import Path
from time import monotonic
from uuid import uuid4

from dynamic_routing.lanelet_graph import LaneletGraph, dijkstra, route_cost
from dynamic_routing.map_repairs import verify_join, verify_lane_change
from dynamic_routing.road_network import (build_road_network, simplify_display,
    load_road_metadata, road_path_signature, second_road_path)
from dynamic_routing.cost_model import CostModel


def native_request(payload, timeout=15):
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node('experimental_network_validation')
    token, replies = str(uuid4()), []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(String, '/experimental/dynamic_routing/segment_request', qos)
    def receive(msg):
        value = json.loads(msg.data)
        if value.get('token') == token:
            if value.get('error') != 'Autoware map not received':
                replies.append(value)
    subscription = node.create_subscription(String, '/experimental/dynamic_routing/segment_response', receive, qos)
    began, sent = monotonic(), 0.0
    try:
        while monotonic()-began < timeout and not replies:
            rclpy.spin_once(node, timeout_sec=.1)
            if monotonic()-sent > 1 and publisher.get_subscription_count():
                publisher.publish(String(data=json.dumps({'token': token, **payload})))
                sent = monotonic()
        if not replies:
            raise TimeoutError('No installed Autoware RouteHandler response')
        return replies[0]
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


def audit(graph, carla_map):
    relations = []
    for source, lane in sorted(graph.lanelets.items()):
        following = {int(v.id) for v in graph.routing.following(lane)}
        left = graph.routing.left(lane)
        for target in graph.edges[source]:
            direction = 'following' if target in following else 'left' if left and int(left.id)==target else 'right'
            try:
                evidence = (verify_join(graph, carla_map, source, target) if direction == 'following'
                            else verify_lane_change(graph, carla_map, source, target, direction))
                relations.append({**evidence, 'relation': direction, 'result': 'PASS_STATIC'})
            except ValueError as error:
                relations.append({'source': source, 'target': target, 'relation': direction,
                                  'result': 'NOT_PROVEN', 'reason': str(error)})
    # All directed reachability, not a test of physical control or trajectories.
    reachability = {}
    for source in graph.lanelets:
        seen, queue = {source}, [source]
        while queue:
            for target in graph.edges[queue.pop()]:
                if target not in seen:
                    seen.add(target); queue.append(target)
        reachability[source] = sorted(seen)
    return {'scope': 'STATIC CONNECTIVITY ONLY; NO EGO DRIVING',
            'counts': {'lanelets': len(graph.lanelets), 'connections': len(relations),
                       **dict(Counter(r['result'] for r in relations))},
            'relations': relations, 'reachable_lanelets': reachability,
            'terminal_lanelets': [a for a, targets in graph.edges.items() if not targets]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-path', required=True)
    parser.add_argument('--original-map', required=True)
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--native', action='store_true')
    parser.add_argument('--start', type=int, default=1048)
    parser.add_argument('--goal', type=int, default=3022)
    parser.add_argument('--config', default='/project/config/dynamic_routing.yaml')
    args = parser.parse_args()
    import carla
    import yaml
    out = Path(args.output_dir); out.mkdir(parents=True, exist_ok=True)
    graph = LaneletGraph(args.map_path)
    client = carla.Client('127.0.0.1', 2000); client.set_timeout(10)
    carla_map = client.get_world().get_map()
    if 'Town03' not in carla_map.name:
        raise ValueError('This audit requires CARLA Town03')
    report = audit(graph, carla_map)
    settings = yaml.safe_load(Path(args.config).read_text())['dynamic_routing']
    search = copy.copy(graph)
    excluded = {tuple(edge) for edge in settings.get('excluded_transitions', [])}
    search.edges = {a: [b for b in targets if (a, b) not in excluded] for a, targets in graph.edges.items()}
    metadata = load_road_metadata(graph, args.map_path, out/'metadata.json')
    original = LaneletGraph(args.original_map)
    original_network = build_road_network(original, {a: v for a, v in metadata.items() if a in original.lanelets})
    network = build_road_network(graph, metadata, original_network)
    view = simplify_display(graph, network, metadata)
    costs = CostModel(settings)
    path, amount, elapsed = dijkstra(search, args.start, args.goal, costs)
    diagnostics = {}
    alternate, alternative_cost = second_road_path(search, network, path, costs,
        display_view=view, diagnostics=diagnostics, max_candidates=settings['alternative_max_candidates'],
        quality_policy=settings.get('alternative_quality_filter'))
    report['routing'] = {'start': args.start, 'goal': args.goal, 'optimal': path,
        'optimal_roads': road_path_signature(path, network, view), 'optimal_cost': amount if path else None,
        'alternative': alternate, 'alternative_roads': road_path_signature(alternate, network, view),
        'alternative_cost': alternative_cost if alternate else None, 'dijkstra_ms': elapsed,
        'sum_matches': bool(path) and abs(route_cost(graph, path, costs)-amount)<1e-8,
        'diagnostics': diagnostics, 'excluded_transitions': sorted(excluded)}
    report['display_counts'] = {'nodes': len(view['nodes']), 'edges': len(view['edges'])}
    if args.native:
        native = native_request({'audit': True})
        native_edges = {(r['source'], r['target']) for r in native.get('connections', [])}
        disk_edges = {(a,b) for a, targets in graph.edges.items() for b in targets}
        report['native_autoware'] = {**native, 'same_lanelets': set(native.get('lanelets', []))==set(graph.lanelets),
            'missing_connections': sorted(disk_edges-native_edges),
            'extra_connections': sorted(native_edges-disk_edges)}
        report['native_candidates'] = {name: native_request({'lanelets': lanes, 'blocked': []})
                                      for name, lanes in [('optimal', path), ('alternative', alternate)] if lanes}
    (out/'connectivity-report.json').write_text(json.dumps(report, indent=2))
    print(json.dumps({k: report[k] for k in ('counts', 'routing', 'display_counts')}, indent=2))
    if args.native:
        print(json.dumps({'native_same': report['native_autoware']['same_lanelets'],
            'missing_native': len(report['native_autoware']['missing_connections']),
            'extra_native': len(report['native_autoware']['extra_connections']),
            'candidates': {name: value.get('error','PASS') for name,value in report['native_candidates'].items()}}))
        if (not report['native_autoware']['same_lanelets'] or
                report['native_autoware']['missing_connections'] or
                report['native_autoware']['extra_connections'] or
                any('error' in value for value in report['native_candidates'].values())):
            return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
