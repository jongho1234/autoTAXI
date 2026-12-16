"""Inventory directed Lanelet2 lateral relations; this is not a driving test."""
import argparse
import csv
import json
from pathlib import Path

import carla
from dynamic_routing.lanelet_graph import LaneletGraph
from dynamic_routing.map_repairs import verify_lane_change


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--original', required=True)
    parser.add_argument('--repaired', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    graphs = {name: LaneletGraph(path) for name, path in
              [('original', args.original), ('repaired', args.repaired)]}
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(5)
    world = client.get_world()
    carla_map = world.get_map()
    if 'Town03' not in carla_map.name:
        raise RuntimeError('Town03 CARLA map required')
    candidates = {}
    for variant, graph in graphs.items():
        for source, lane in graph.lanelets.items():
            for direction, allowed_fn, adjacent_fn, boundary in (
                ('LEFT', graph.routing.left, graph.routing.adjacentLeft, lane.leftBound),
                ('RIGHT', graph.routing.right, graph.routing.adjacentRight, lane.rightBound),
            ):
                allowed = allowed_fn(lane)
                adjacent = adjacent_fn(lane)
                target = allowed or adjacent
                if target is None or int(target.id) not in graph.lanelets:
                    continue
                target_id = int(target.id)
                key = (source, target_id, direction)
                record = candidates.setdefault(key, {'source': source, 'target': target_id,
                    'direction': direction, 'length_m': graph.lengths[source],
                    'line': graph.lines[source], 'variants': {}})
                item = {'allowed': allowed is not None, 'boundary_id': int(boundary.id),
                        'boundary_attributes': dict(boundary.attributes),
                        'carla_evidence': None, 'carla_error': None}
                try:
                    item['carla_evidence'] = verify_lane_change(graph, carla_map, source,
                                                              target_id, direction.lower())
                except (ValueError, AttributeError, TypeError) as error:
                    item['carla_error'] = str(error)
                record['variants'][variant] = item
    out = Path(args.output); out.mkdir(parents=True, exist_ok=True)
    rows = []
    for index, (_, c) in enumerate(sorted(candidates.items()), 1):
        c['candidate_id'] = f'LC{index:04d}'
        for variant in graphs:
            v = c['variants'].get(variant)
            if v is None:
                continue
            rows.append({'candidate_id': c['candidate_id'], 'map_variant': variant,
                'start_lanelet': c['source'], 'target_lanelet': c['target'],
                'direction': c['direction'], 'lane_length_m': round(c['length_m'], 3),
                'boundary_id': v['boundary_id'],
                'boundary_attributes': json.dumps(v['boundary_attributes'], sort_keys=True),
                'routing_graph_allowed': v['allowed'],
                'carla_sample_pass': v['carla_evidence'] is not None,
                'carla_sample_error': v['carla_error'],
                'carla_samples': json.dumps(v['carla_evidence']),
                'status': 'NOT_TESTED' if v['allowed'] else 'STATIC_ONLY'})
    (out/'lane_change_inventory.json').write_text(json.dumps(list(candidates.values()), indent=2))
    with (out/'lane_change_candidates.csv').open('w', newline='') as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
    print(json.dumps({'candidate_ids': len(candidates), 'rows': len(rows),
        'allowed': {name: sum(bool(c['variants'].get(name, {}).get('allowed'))
                               for c in candidates.values()) for name in graphs},
        'scope': 'Lanelet2 directional legal and adjacent relations; static only'}))


if __name__ == '__main__':
    main()
