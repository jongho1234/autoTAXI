"""Prepare/apply conservative, evidence-bound marking attributes to a v4 copy.

No geometry or lane-change permission is added. Previously untyped boundaries
get paint attributes only when the whole OpenDRIVE lane section agrees with
every matched probe. The requested roundabout no-change policy is explicit.
"""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET


def digest(data):
    return hashlib.sha256(data).hexdigest()


def tags(element):
    return {t.get('k'): t.get('v') for t in element.findall('tag')}


def prepare(source, audit_dir):
    from select_town03_corrected_v2 import join_7473_to_1027
    data = source.read_bytes()
    summary = json.loads((audit_dir/'summary.json').read_text())
    xodr = (audit_dir/'runtime_Town03.xodr').read_bytes()
    if digest(data)!=summary['map_sha256'] or digest(xodr)!=summary['runtime_xodr_sha256']:
        raise ValueError('Audit map/OpenDRIVE identity mismatch')
    root = ET.fromstring(data)
    ways = {w.get('id'): w for w in root.findall('way')}
    lanes = {r.get('id'): r for r in root.findall('relation')}
    protected = {m.get('ref') for r in lanes.values()
        if tags(r).get('type')=='lanelet' and tags(r).get('subtype')!='road'
        for m in r.findall('member') if m.get('role') in ('left','right')}
    roads = {r.get('id'): r for r in ET.fromstring(xodr).findall('road')}
    groups = defaultdict(list)
    for row in csv.DictReader((audit_dir/'boundary_samples.csv').open()):
        groups[row['way_id']].append(row)
    updates, skipped = {}, {}
    styles = {'broken':'dashed', 'solid':'solid', 'solid solid':'solid_solid',
              'broken broken':'dashed_dashed'}
    for wid, rows in groups.items():
        before = tags(ways[wid])
        if before.get('type') or before.get('subtype'):
            continue
        if wid in protected:
            skipped[wid] = 'PRESERVE_SHOULDER_OR_OTHER_NONROAD_BOUNDARY'
            continue
        reason = None
        style = {r['carla_marking'] for r in rows}
        if any(r['matched']!='True' or r.get('waypoint_identity_source')=='NEAREST_UNRESOLVED' for r in rows):
            reason = 'UNCONFIRMED_PROJECTION'
        elif len(style)!=1 or next(iter(style)) not in ('Broken','Solid','SolidSolid','BrokenBroken'):
            reason = 'MIXED_OR_UNSPECIFIED_PAINT'
        elif any(r['native_allowed']=='True' for r in rows):
            reason = 'PRESERVE_EXISTING_CHANGE_BOUNDARY'
        candidate = {'Broken':'dashed','Solid':'solid','SolidSolid':'solid_solid',
                     'BrokenBroken':'dashed_dashed'}.get(next(iter(style)))
        if reason is None:
            # Require a uniform mark through each ENTIRE source lane section,
            # including intervals shorter than the 2m sampling spacing.
            for row in rows:
                road = roads[row['carla_road_id']]
                sections = road.findall('./lanes/laneSection')
                section = max((s for s in sections if float(s.get('s'))<=float(row['carla_s'])+1e-6),
                              key=lambda s:float(s.get('s')))
                lane = int(row['carla_lane_id'])
                boundary = lane if row['side']=='right' else lane-(1 if lane>0 else -1)
                lane_xml = next((l for l in section.findall('.//lane') if int(l.get('id'))==boundary),None)
                marks = lane_xml.findall('roadMark') if lane_xml is not None else []
                if (not marks or float(marks[0].get('sOffset'))>0 or
                        any(styles.get(m.get('type'))!=candidate for m in marks)):
                    reason = 'NONUNIFORM_OPENDRIVE_SECTION'
                    break
        if reason:
            skipped[wid] = reason
            continue
        updates[wid] = {'before':before, 'set':{'type':'line_thin','subtype':candidate,
            'lane_change':'no','lane_change:left':'no','lane_change:right':'no'},
            'reason':'UNIFORM_RUNTIME_AND_FULL_OPENDRIVE_SECTION'}
    ring = summary['roundabout']['lanelets']
    for lane in ring:
        for member in lanes[str(lane)].findall('member'):
            if member.get('type')!='way' or member.get('role') not in ('left','right'):
                continue
            wid = member.get('ref')
            if wid in protected:
                raise ValueError('Roundabout policy touches a nonroad boundary; review required')
            update = updates.setdefault(wid,{'before':tags(ways[wid]),'set':{},
                'reason':'EXPLICIT_ROUNDABOUT_NO_CHANGE_POLICY'})
            update['set'].update({'lane_change':'no','lane_change:left':'no','lane_change:right':'no'})
    return {'schema':1,'source_v4_sha256':digest(data),
        'runtime_input_sha256':digest(join_7473_to_1027(data)),
        'runtime_xodr_sha256':digest(xodr),'roundabout_lanelets':ring,
        'protected_nonroad_boundary_ways':sorted(protected,key=int),
        'way_updates':updates,'skipped_style_updates':skipped,
        'scope':'Attributes only; all native routing relations and geometry must be preserved'}


def apply_overrides(data, plan):
    if plan.get('schema')!=1 or digest(data)!=plan['runtime_input_sha256']:
        raise ValueError('Marking plan input map mismatch')
    root = ET.fromstring(data)
    ways = {w.get('id'):w for w in root.findall('way')}
    allowed = {'type','subtype','color','lane_change','lane_change:left','lane_change:right'}
    for wid in sorted(plan['way_updates'], key=int):
        if wid in plan.get('protected_nonroad_boundary_ways',[]):
            raise ValueError('Marking update would alter a protected nonroad boundary')
        update = plan['way_updates'][wid]
        way = ways[wid]
        if tags(way)!=update['before']:
            raise ValueError(f'Boundary {wid} differs from audited input')
        for key,value in sorted(update['set'].items()):
            if key not in allowed or (key.startswith('lane_change') and value!='no'):
                raise ValueError('Marking plan cannot add lane-change permission or geometry')
            elements = [t for t in way.findall('tag') if t.get('k')==key]
            if not elements:
                elements = [ET.SubElement(way,'tag',k=key)]
            for element in elements:
                element.set('v',value)
    ET.indent(root,space='  ')
    return ET.tostring(root,encoding='UTF-8',xml_declaration=True)+b'\n'


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',required=True,type=Path)
    p.add_argument('--audit-dir',required=True,type=Path)
    p.add_argument('--plan',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path)
    args = p.parse_args()
    if args.output.resolve()==args.source.resolve():
        raise ValueError('Original map must be preserved')
    plan = prepare(args.source,args.audit_dir)
    from select_town03_corrected_v2 import join_7473_to_1027
    result = apply_overrides(join_7473_to_1027(args.source.read_bytes()),plan)
    args.plan.parent.mkdir(parents=True,exist_ok=True)
    args.plan.write_text(json.dumps(plan,indent=2,sort_keys=True)+'\n')
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_bytes(result)
    print(json.dumps({'updated_ways':len(plan['way_updates']),
        'style_updates':sum('subtype' in r['set'] for r in plan['way_updates'].values()),
        'skipped':dict(Counter(plan['skipped_style_updates'].values())),
        'output_sha256':digest(result)}))


if __name__=='__main__':
    main()
