"""Read-only map location grouping and hash-bound isolated Planner evidence."""
import hashlib
import json
import math
import xml.etree.ElementTree as ET
from dataclasses import replace
from pathlib import Path
from pull_over.manager import PlannerEvidence


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def group_locations(candidates, map_path):
    """Merge split CARLA lanes and geometrically joined shoulder end sections.

    This defines a physical-space inventory, not legal access or a driving edge.
    Opposite sides of a road remain separate unless both end boundaries coincide.
    """
    tree=ET.parse(map_path).getroot()
    def tags(e):return {t.get('k'):t.get('v') for t in e.findall('tag')}
    nodes={n.get('id'):(float(tags(n)['local_x']),float(tags(n)['local_y']))
           for n in tree.findall('node') if 'local_x' in tags(n)}
    ways={w.get('id'):[nodes[n.get('ref')] for n in w.findall('nd')] for w in tree.findall('way')}
    rels={r.get('id'):r for r in tree.findall('relation')}
    parent={c.id:c.id for c in candidates}
    def find(a):
        while parent[a]!=a:a=parent[a]
        return a
    def join(a,b):parent[max(find(a),find(b))]=min(find(a),find(b))
    ends={}
    for c in candidates:
        r=rels.get(c.lanelet_id)
        if r is None:raise ValueError('unknown Lanelet '+c.lanelet_id)
        m={x.get('role'):x.get('ref') for x in r.findall('member') if x.get('role') in ('left','right')}
        l,r=ways[m['left']],ways[m['right']]
        ends[c.id]=((l[0],r[0]),(l[-1],r[-1]))
    for i,a in enumerate(candidates):
        for b in candidates[i+1:]:
            same_lane=(a.carla_road_id,a.carla_lane_id)==(b.carla_road_id,b.carla_lane_id)
            joined=any(math.dist(x[0],y[0])<.25 and math.dist(x[1],y[1])<.25
                       for x,y in ((ends[a.id][1],ends[b.id][0]),(ends[b.id][1],ends[a.id][0])))
            if same_lane or joined:join(a.id,b.id)
    return [replace(c,physical_location_id='SPACE-'+find(c.id)) for c in candidates]


def load_evidence(folder, map_path, vehicle_path):
    """Manifest is local experiment provenance, not live-scene authorization."""
    folder=Path(folder)
    manifest=json.loads((folder/'evidence-manifest.json').read_text())
    for name,digest in manifest['files'].items():
        if Path(name).name!=name or sha256(folder/name)!=digest:
            raise ValueError('changed or invalid evidence artifact')
    if manifest['map_sha256']!=sha256(map_path) or manifest['vehicle_sha256']!=sha256(vehicle_path):
        raise ValueError('map or vehicle differs from validated experiment')
    validation=json.loads((folder/'static-validation.json').read_text())
    if not (validation['status']=='PLANNER_VALIDATED' and validation['final_footprint_margin015'] and
            validation['native_area_valid'] and validation['outside_map_margin015']==0 and
            validation['outside_native_margin015']==0 and validation['start_error_m']<.3 and
            validation['selected_goal_error_m'] is not None and validation['selected_goal_error_m']<.1):
        raise ValueError('native static validation incomplete')
    run=json.loads((folder/'result.json').read_text())
    if run['map_sha256']!=manifest['map_sha256'] or run['vehicle_sha256']!=manifest['vehicle_sha256']:
        raise ValueError('runtime input hashes differ')
    start=json.loads((folder/'input-goal.json').read_text())['start_pose']['position']
    return PlannerEvidence(manifest['candidate_id'],manifest['map_sha256'],manifest['vehicle_sha256'],
                           manifest['files']['output-raw.csv'],str(folder),
                           (start['x'],start['y']),tuple(validation['final_pose']),True)


def load_baseline_evidence(phase4, phase5, map_path, vehicle_path):
    """Reuse the preserved baseline and phase5 fingerprint without rerunning it."""
    from pull_over.integration import prepare_execution
    phase4=Path(phase4)
    expected=json.loads((Path(phase5)/'execution-proposal.json').read_text())
    actual=prepare_execution('baseline-evidence',phase4,map_path,vehicle_path)
    for key in ('candidate_id','map_sha256','vehicle_config_sha256','path_sha256'):
        if actual[key]!=expected[key]:raise ValueError('baseline provenance changed: '+key)
    v=json.loads((phase4/'footprint_validation.json').read_text())['wide_selected_output']
    start=json.loads((phase4/'wide/input-goal.json').read_text())['start_pose']['position']
    return PlannerEvidence(actual['candidate_id'],actual['map_sha256'],actual['vehicle_config_sha256'],
                           actual['path_sha256'],str(phase4),(start['x'],start['y']),tuple(v['final_pose']),True)
