"""Validate native main output, never substitute a generated reference curve."""
import csv
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from pull_over.geometry import contained, footprint, valid_polygon
from pull_over.detailed_audit import tags


def validate(folder, map_path, road, shoulder):
    folder = Path(folder)
    if not (folder/'output-raw.csv').exists():
        return {'status': 'REJECTED', 'reason': 'NO_MAIN_OUTPUT'}
    tree = ET.parse(map_path).getroot()
    nodes = {n.get('id'): (float(tags(n)['local_x']), float(tags(n)['local_y']))
             for n in tree.findall('node') if 'local_x' in tags(n)}
    ways = {w.get('id'): [nodes[n.get('ref')] for n in w.findall('nd')] for w in tree.findall('way')}
    rels = {r.get('id'): r for r in tree.findall('relation')}
    def bounds(lid):
        return {m.get('role'): m.get('ref') for m in rels[str(lid)].findall('member')
                if m.get('type')=='way' and m.get('role') in ('left', 'right')}
    rb, sb = bounds(road), bounds(shoulder)
    shared = set(rb.values()) & set(sb.values())
    if len(shared)!=1:
        return {'status': 'REJECTED', 'reason': 'NO_UNIQUE_SHARED_BOUNDARY'}
    road_outer = ways[next(x for x in rb.values() if x not in shared)]
    shoulder_outer = ways[next(x for x in sb.values() if x not in shared)]
    if math.dist(road_outer[0], shoulder_outer[0]) > math.dist(road_outer[0], shoulder_outer[-1]):
        shoulder_outer = shoulder_outer[::-1]
    union = road_outer + shoulder_outer[::-1]
    sp = ways[sb['left']] + ways[sb['right']][::-1]
    rows = list(csv.DictReader((folder/'output-raw.csv').open()))
    poses = [tuple(float(r[k]) for k in ('x','y','yaw')) for r in rows]
    if len(poses)<2:
        return {'status': 'REJECTED', 'reason': 'INSUFFICIENT_MAIN_OUTPUT'}
    dense = []
    for a,b in zip(poses,poses[1:]):
        dyaw = (b[2]-a[2]+math.pi)%(2*math.pi)-math.pi
        steps = max(1, math.ceil(math.dist(a[:2],b[:2])/.1), math.ceil(abs(dyaw)/math.radians(.5)))
        dense.extend((a[0]+(b[0]-a[0])*i/steps, a[1]+(b[1]-a[1])*i/steps,
                      a[2]+dyaw*i/steps) for i in range(steps))
    dense.append(poses[-1])
    route = json.loads((folder/'input-goal.json').read_text())
    start = route['start_pose']['position']
    if (folder/'initial-odometry.json').exists():
        start=json.loads((folder/'initial-odometry.json').read_text())['position']
    index = min(range(len(dense)),key=lambda i:math.dist(dense[i][:2],(start['x'],start['y'])))
    start_error = math.dist(dense[index][:2],(start['x'],start['y']))
    forward = dense[max(0,index-1):]
    bounds_data = json.loads((folder/'bounds.json').read_text())['output']
    native = [tuple(x) for x in bounds_data['left_bound']]+[tuple(x) for x in bounds_data['right_bound'][::-1]]
    uv, nv = valid_polygon(union), valid_polygon(native)
    outside_map = sum(not contained(footprint(*p),union,uv) for p in forward)
    outside_native = sum(not contained(footprint(*p),native,nv) for p in forward) if nv else None
    final = contained(footprint(*poses[-1]),sp)
    evidence = json.loads((folder/'selection-evidence.json').read_text())
    texts = [m.get('text','') for m in evidence.get('info',{}).get('markers',[])]
    method = next((t for t in texts if any(k in t for k in ('SHIFT','ARC'))), 'UNKNOWN')
    goal = evidence.get('modified_goal',{}).get('pose',{}).get('position')
    goal_error = math.dist(poses[-1][:2],(goal['x'],goal['y'])) if goal else None
    success = final and outside_map==0 and outside_native==0 and start_error<.3 and goal_error is not None and goal_error<.1
    result = dict(status='PLANNER_VALIDATED' if success else ('PLANNER_PATH_GENERATED' if (folder/'goal_candidate-raw.csv').exists() else 'UNKNOWN'),
                  reason='NONE_STATIC_ONLY' if success else ('FINAL_FOOTPRINT_OR_FORWARD_AREA_OR_SELECTION' if goal else 'NO_SELECTED_PULL_OVER_OUTPUT'),
                  points=len(poses), method=method, final_pose=poses[-1],
                  final_footprint_margin015=final, native_area_valid=nv,
                  map_union_valid=uv, forward_samples=len(forward),
                  outside_map_margin015=outside_map, outside_native_margin015=outside_native,
                  start_error_m=start_error, selected_goal_error_m=goal_error,
                  reference_prefix_samples=index, step_m=.1, yaw_step_deg=.5,
                  scope='native main output from observed fixture pose; original route start retained separately; finite interpolation, not mathematical continuous proof',
                  real_obstacles='UNKNOWN', regulation='UNKNOWN', execution_authorized=False)
    (folder/'static-validation.json').write_text(json.dumps(result,indent=2))
    return result
