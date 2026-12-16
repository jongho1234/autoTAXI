"""Export measured lane-change drive evidence without inferring unobserved outcomes."""
import argparse
import csv
import json
from pathlib import Path


def write_csv(path, rows):
    if not rows:
        return
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('trials', nargs='+', help='CANDIDATE:DIRECTION:actual-drive.json')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    candidates, trajectories, planners, results = [], [], [], []
    for entry in args.trials:
        candidate, direction, file = entry.split(':', 2)
        data = json.loads(Path(file).read_text())
        samples = data['samples']
        planned = any(s['source_points'] and s['target_points'] for s in data.get('planner_samples', []))
        switched = bool(samples and samples[0].get('inside_source') and
                        any(s.get('inside_target') for s in samples))
        tail = []
        for sample in reversed(samples):
            if not sample.get('inside_target'):
                break
            tail.append(sample)
        stable = len(tail) >= 2 and tail[0]['distance_m'] - tail[-1]['distance_m'] >= 3
        drive = bool(data['result'] == 'PASS' and planned and switched and stable and not data['collisions'])
        candidates.append({'candidate_id': candidate, 'direction': direction,
            'map_variant': 'original', 'source_lanelet': data['lane_change_source'],
            'target_lanelet': data['lane_change_target'],
            'start_pose': json.dumps(samples[0] if samples else {}),
            'goal_pose': json.dumps(data.get('actual_route', {}).get('goal_pose', {}))})
        trajectories.extend({'candidate_id': candidate, **sample} for sample in samples)
        planners.extend({'candidate_id': candidate, 'wall_time': item['wall_time'],
                         'source_points': item['source_points'], 'target_points': item['target_points'],
                         'trajectory_points': len(item['points'])}
                        for item in data.get('planner_samples', []))
        results.append({'candidate_id': candidate, 'direction': direction,
            'route_valid': bool(data.get('actual_route')), 'plan_valid': planned,
            'ego_moved': data.get('distance_m', 0) > 1, 'lane_transition': switched,
            'target_stable_3m': stable, 'collision': bool(data['collisions']),
            'drive_success': drive, 'distance_m': data.get('distance_m'),
            'drive_time_s': samples[-1]['wall_time']-samples[0]['wall_time'] if samples else None,
            'reason': data.get('reason', ''), 'raw_log': file})
    for name, rows in [('test_candidate.csv', candidates), ('ego_trajectory.csv', trajectories),
                       ('planner_result.csv', planners), ('trial_results.csv', results)]:
        write_csv(args.output/name, rows)
    print(json.dumps(results, indent=2))


if __name__ == '__main__':
    main()
