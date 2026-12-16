"""Evidence-bound V4 paint intervals and legal ordinary-lane permissions.

Only exact shared-boundary identities can be canonicalized. Short unpainted
end intervals split all incident lanelets/shoulders together; coordinates and
regulatory elements are preserved. No simulator/control interface is used.
"""
import copy
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[2]
PLAN=ROOT/'config/maps/town03_v4_road_markings.json'
LANE_CHANGE_PLAN=ROOT/'config/maps/town03_v4_lane_change_permissions.json'

def tags(e):return {t.get('k'):t.get('v')for t in e.findall('tag')}
def digest(data):return hashlib.sha256(data).hexdigest()
def set_tags(e,values):
    for k,v in sorted(values.items()):
        elements=[t for t in e.findall('tag')if t.get('k')==k]
        if not elements:elements=[ET.SubElement(e,'tag',k=k)]
        for t in elements:t.set('v',str(v))

def marking_subtype(mark,lane_id,s_direction):
    """OpenDRIVE inside/outside (center: left/right) -> way left/right.

    ASAM roadMark enumeration and Lanelet2 LinestringTagging conventions.
    Positive source lanes normally run against reference s; center/negative
    source ways here follow it. Never infer double-line order from names alone.
    """
    parts=mark.split()
    if len(parts)==2:
        first_on_left=(s_direction<0 if lane_id>0 else s_direction>0)
        if not first_on_left:parts.reverse()
    styles={'solid':'solid','broken':'dashed','none':'none'}
    if any(p not in styles for p in parts):raise ValueError('Unsupported verified marking style')
    return '_'.join(styles[p]for p in parts)

def apply_verified_markings(data,plan=None):
    plan=json.loads(PLAN.read_text())if plan is None else plan
    if plan.get('schema')!=1 or digest(data)!=plan['input_sha256']:
        raise ValueError('Verified marking input map mismatch')
    xd=(ROOT/plan['xodr_path']).read_bytes();ad=(ROOT/plan['audit_path']).read_bytes()
    if digest(xd)!=plan['xodr_sha256'] or digest(ad)!=plan['audit_sha256']:
        raise ValueError('OpenDRIVE/audit evidence identity mismatch')
    xroot=ET.fromstring(xd);audit={c['way']:c for c in json.loads(ad)['candidates']}
    root=ET.fromstring(data);ways={w.get('id'):w for w in root.findall('way')}
    lanes={r.get('id'):r for r in root.findall('relation')if tags(r).get('type')=='lanelet'}
    ring=set(map(str,plan['roundabout_lanelets']));permissions=[]
    def references(wid):
        return [(lid,m.get('role'),tags(r).get('subtype'))for lid,r in lanes.items()
                for m in r.findall('member')if m.get('type')=='way'and m.get('ref')==wid
                and m.get('role')in ('left','right')]
    for group in plan['permission_groups']:
        ids=group['ways'];canonical=min(ids,key=int);refs=[];samples=[]
        baseline=[n.get('ref')for n in ways[canonical].findall('nd')]
        for wid in ids:
            if [n.get('ref')for n in ways[wid].findall('nd')]!=baseline:
                raise ValueError('Boundary identity differs; no proximity-based join permitted')
            if tags(ways[wid]).get('subtype')!='dashed':raise ValueError('Permission requires confirmed dashed boundary')
            if wid not in audit or not audit[wid]['eligible_samples']:raise ValueError('Boundary samples not confirmed')
            refs.extend(references(wid));samples.extend(audit[wid]['samples'])
        if sorted(map(tuple,group['refs']))!=sorted(refs):raise ValueError('Boundary incidence changed')
        if len(refs)!=2 or {v[1]for v in refs}!={'left','right'} or any(v[2]!='road'or v[0]in ring for v in refs):
            raise ValueError('Permission must join two ordinary lanes outside protected ring')
        if len({s['road']for s in samples})!=1:raise ValueError('Mixed road identity is not sufficient evidence')
        road=next(r for r in xroot.findall('road')if int(r.get('id'))==group['road'])
        source_lane_ids={s['lane']for s in samples}
        if len(source_lane_ids)!=2 or any(s['neighbor_lane']not in source_lane_ids for s in samples):
            raise ValueError('OpenDRIVE neighbor does not match paired lane')
        for s in samples:
            sec=max((e for e in road.findall('lanes/laneSection')if float(e.get('s'))<=s['s']+1e-8),key=lambda e:float(e.get('s')))
            lid=s['lane']if s['side']=='right'else s['lane']-(1 if s['lane']>0 else -1)
            lane=next((e for e in sec.findall('.//lane')if int(e.get('id'))==lid),None)
            marks=lane.findall('roadMark')if lane is not None else []
            if not marks or float(marks[0].get('sOffset'))!=0 or any(m.get('type')!='broken'or m.get('laneChange')!='both'for m in marks):
                raise ValueError('Full source section is not uniformly broken/both')
        for wid in ids:
            set_tags(ways[wid],{'lane_change':'yes','lane_change:left':'yes','lane_change:right':'yes'})
            # Replace only lanelet boundary references, not unrelated ways/nodes.
            for lid,side,_ in references(wid):
                for m in lanes[lid].findall('member'):
                    if m.get('type')=='way'and m.get('role')==side and m.get('ref')==wid:m.set('ref',canonical)
        permissions.append(dict(ways=ids,canonical=canonical,lanes=[int(v[0])for v in refs],road=group['road']))
    # Determine exact paint transitions from the entire source OpenDRIVE section.
    spec=plan['road_markings'];road=next(r for r in xroot.findall('road')if int(r.get('id'))==spec['road'])
    sections=road.findall('lanes/laneSection');geoms=road.findall('planView/geometry')
    if len(sections)!=1 or len(geoms)!=1 or geoms[0].find('line')is None:
        raise ValueError('This evidence-bound split requires a single straight source section')
    marks={}
    for wid,lid in spec['boundary_lanes'].items():
        lane=next(e for e in sections[0].findall('.//lane')if int(e.get('id'))==lid)
        marks[wid]=lane.findall('roadMark')
    cuts={float(m.get('sOffset'))for mm in marks.values()for m in mm if float(m.get('sOffset'))>0}
    if len(cuts)!=1:raise ValueError('Unexpected marking transition count')
    cut=cuts.pop();length=float(road.get('length'))
    if not 0<cut<length:raise ValueError('Invalid paint transition station')
    # Close incidence over all shared boundaries, including adjacent shoulders.
    selected=set(map(str,spec['lanelets']))
    while True:
        bounds={m.get('ref')for lid in selected for m in lanes[lid].findall('member')if m.get('role')in ('left','right')}
        extra={lid for wid in bounds for lid,_,_ in references(wid)}
        if extra<=selected:break
        selected|=extra
    if selected&ring:raise ValueError('Paint split touches protected roundabout')
    nodes={n.get('id'):n for n in root.findall('node')};occupied={int(e.get('id'))for e in root if e.get('id')};serial=960000001
    def new_id():
        nonlocal serial
        if serial in occupied:raise ValueError('Generated ID collision')
        occupied.add(serial);serial+=1;return str(serial-1)
    g=geoms[0];x0,y0,heading=map(float,(g.get('x'),g.get('y'),g.get('hdg')))
    def station(node):
        t=tags(nodes[node]);return (float(t['local_x'])-x0)*math.cos(heading)+(float(t['local_y'])-y0)*math.sin(heading)
    tails={};new_nodes=[]
    for wid in sorted(bounds,key=int):
        w=ways[wid];refs=[n.get('ref')for n in w.findall('nd')];ss=[station(n)for n in refs]
        if not (min(ss)<cut<max(ss)) or any((b-a)*(ss[-1]-ss[0])<=0 for a,b in zip(ss,ss[1:])):
            raise ValueError('Nonmonotonic/unmatched source boundary at paint transition')
        index=next(i for i,(a,b)in enumerate(zip(ss,ss[1:]))if min(a,b)<cut<max(a,b));t=(cut-ss[index])/(ss[index+1]-ss[index])
        a,b=nodes[refs[index]],nodes[refs[index+1]];n=copy.deepcopy(a);nid=new_id();n.set('id',nid);n.set('version','1')
        for key in ('lat','lon'):
            if key in a.attrib and key in b.attrib:n.set(key,format(float(a.get(key))+(float(b.get(key))-float(a.get(key)))*t,'.17g'))
        at,bt=tags(a),tags(b)
        for key in ('local_x','local_y','local_z','ele'):
            if key in at and key in bt:set_tags(n,{key:format(float(at[key])+(float(bt[key])-float(at[key]))*t,'.17g')})
        root.append(n);nodes[nid]=n;new_nodes.append(nid)
        first,last=refs[:index+1]+[nid],[nid]+refs[index+1:]
        main,tail=(first,last)if ss[0]<ss[-1]else(last,first)
        other=copy.deepcopy(w);oid=new_id();other.set('id',oid);other.set('version','1')
        for element,seq in ((w,main),(other,tail)):
            for child in list(element.findall('nd')):element.remove(child)
            for i,ref in enumerate(seq):element.insert(i,ET.Element('nd',ref=ref))
        root.append(other);ways[oid]=other;tails[wid]=oid
    new_lanes={}
    for lid in sorted(selected,key=int):
        lane=lanes[lid];tail=copy.deepcopy(lane);tid=new_id();tail.set('id',tid);tail.set('version','1')
        for member in tail.findall('member'):
            if member.get('role')in ('left','right'):member.set('ref',tails[member.get('ref')])
        # Original regulatory references remain, pointing to unchanged elements.
        attrs=tags(tail)
        if attrs.get('adjacent_road_boundary')in tails:set_tags(tail,{'adjacent_road_boundary':tails[attrs['adjacent_road_boundary']]})
        root.append(tail);new_lanes[lid]=tid
    styles={'solid':'solid','broken':'dashed','solid broken':'solid_dashed','broken solid':'dashed_solid','none':'none'}
    for wid,mm in marks.items():
        before=max((m for m in mm if float(m.get('sOffset'))<cut),key=lambda m:float(m.get('sOffset')))
        after=max((m for m in mm if float(m.get('sOffset'))<=cut),key=lambda m:float(m.get('sOffset')))
        for target,m in ((wid,before),(tails[wid],after)):
            if m.get('type')not in styles:raise ValueError('Unsupported verified marking style')
            values={'type':'virtual'if m.get('type')=='none'else 'line_thin','subtype':marking_subtype(m.get('type'),spec['boundary_lanes'][wid],station(ways[target].findall('nd')[-1].get('ref'))-station(ways[target].findall('nd')[0].get('ref'))),'color':m.get('color','white'),'xodr:lane_change':m.get('laneChange','none')}
            if spec['boundary_lanes'][wid]in (2,-1):values.update({'lane_change':'yes','lane_change:left':'yes','lane_change:right':'yes'})
            elif spec['boundary_lanes'][wid]in (3,-2):values.update({'lane_change':'no','lane_change:left':'no','lane_change:right':'no'})
            set_tags(ways[target],values)
    ET.indent(root,space='  ');result=ET.tostring(root,encoding='UTF-8',xml_declaration=True)+b'\n'
    report=dict(input_sha256=digest(data),output_sha256=digest(result),xodr_sha256=plan['xodr_sha256'],permissions=permissions,split_road=spec['road'],split_s=cut,road_length_m=length,unpainted_tail_m=length-cut,split_lanelets=new_lanes,split_ways=tails,new_nodes=new_nodes,scope='OSM shape preserved; intervals split and only verified native permissions restored')
    return result,report


def _line_length(points):
    return sum(math.hypot(b[0]-a[0], b[1]-a[1])
               for a,b in zip(points,points[1:]))


def _point_segment_distance(point,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    den=dx*dx+dy*dy
    t=0.0 if den==0 else max(0.0,min(1.0,((point[0]-a[0])*dx+(point[1]-a[1])*dy)/den))
    return math.hypot(point[0]-a[0]-t*dx,point[1]-a[1]-t*dy)


def _directed_hausdorff(first,second):
    return max(min(_point_segment_distance(p,a,b) for a,b in zip(second,second[1:]))
               for p in first)


def _boundary_geometry(way,nodes):
    points=[]
    for nd in way.findall('nd'):
        node=nodes.get(nd.get('ref'))
        if node is None:
            raise ValueError('Lane-change evidence references a missing node')
        attrs=tags(node)
        if 'local_x' not in attrs or 'local_y' not in attrs:
            raise ValueError('Lane-change boundary lacks local coordinates')
        points.append((float(attrs['local_x']),float(attrs['local_y'])))
    if len(points)<2:
        raise ValueError('Lane-change boundary is too short')
    return points


def apply_verified_lane_change_permissions(data,plan=None,evidence=None):
    """Restore only CARLA-proven ordinary-lane changes missing from V4.

    This is deliberately bound to the audited V4 map and matching Town03
    OpenDRIVE. Near-coincident boundary pairs are merged only when the saved
    dense CARLA audit proves a broken/both marking and a same-direction
    driving neighbor in both directions. Short or ambiguous segments remain
    prohibited. No route, geometry outside the paired boundary, or regulatory
    element is synthesized.
    """
    plan=json.loads(LANE_CHANGE_PLAN.read_text()) if plan is None else plan
    if plan.get('schema')!=1 or digest(data)!=plan.get('input_map_sha256'):
        raise ValueError('Lane-change permission input map mismatch')
    evidence_path=ROOT/plan['evidence_path']
    evidence_bytes=evidence_path.read_bytes()
    if digest(evidence_bytes)!=plan.get('evidence_sha256'):
        raise ValueError('Lane-change evidence file hash mismatch')
    evidence=json.loads(evidence_bytes) if evidence is None else evidence
    if (evidence.get('schema')!=1 or
            evidence.get('map_sha256')!=plan['input_map_sha256'] or
            evidence.get('runtime_xodr_sha256')!=plan['runtime_xodr_sha256'] or
            len(evidence.get('candidate_pairs',[]))!=plan.get('expected_pair_count')):
        raise ValueError('Lane-change CARLA evidence does not match this map')
    xodr=(ROOT/plan['xodr_path']).read_bytes()
    if digest(xodr)!=plan['runtime_xodr_sha256']:
        raise ValueError('Lane-change OpenDRIVE evidence hash mismatch')

    root=ET.fromstring(data)
    ways={w.get('id'):w for w in root.findall('way')}
    nodes={n.get('id'):n for n in root.findall('node')}
    relations={r.get('id'):r for r in root.findall('relation')}
    roundabout=set(map(str,json.loads(PLAN.read_text())['roundabout_lanelets']))

    def boundary_member(lane_id,side):
        relation=relations.get(str(lane_id))
        if relation is None or tags(relation).get('subtype')!='road':
            raise ValueError('Lane-change permission cannot touch a nonroad Lanelet')
        found=[m for m in relation.findall('member')
               if m.get('type')=='way' and m.get('role')==side]
        if len(found)!=1:
            raise ValueError('Lane-change Lanelet boundary reference is ambiguous')
        return relation,found[0]

    def references(way_id):
        return [(r.get('id'),m.get('role')) for r in root.findall('relation')
                for m in r.findall('member')
                if m.get('type')=='way' and m.get('ref')==way_id]

    approved={tuple(sorted(map(int,pair)))
              for pair in plan.get('approved_lanelet_pairs',[])}
    if not approved:
        raise ValueError('No independently topology-checked lane-change pairs configured')
    applied=[]
    skipped=[]
    for pair in evidence['candidate_pairs']:
        a,b=pair['a'],pair['b']
        if (a['side'],b['side']) not in (('left','right'),('right','left')):
            raise ValueError('Lane-change pair does not describe opposing shared sides')
        if str(a['lanelet']) in roundabout or str(b['lanelet']) in roundabout:
            raise ValueError('Lane-change evidence intersects the protected roundabout')
        if a['carla_road_id']!=b['carla_road_id']:
            raise ValueError('Lane-change pair maps to different CARLA roads')
        if pair['hausdorff_m']>plan['max_boundary_separation_m']:
            raise ValueError('Lane-change boundary separation exceeds audited limit')
        if min(a['boundary_length_m'],b['boundary_length_m'])<plan['minimum_lanelet_boundary_m']:
            raise ValueError('Lane-change interval is too short for this correction')
        if pair['length_difference_m']>plan['max_boundary_length_difference_m']:
            raise ValueError('Lane-change boundary lengths disagree')
        for direction in pair['dense_carla']:
            if direction.get('failures') or direction.get('samples',0)<plan['minimum_dense_samples_per_direction']:
                raise ValueError('Dense CARLA lane-change evidence is incomplete')
            if direction.get('markings')!={'Broken|Both':direction['samples']}:
                raise ValueError('CARLA did not confirm a uniformly broken/both marking')
        lane_a,member_a=boundary_member(a['lanelet'],a['side'])
        lane_b,member_b=boundary_member(b['lanelet'],b['side'])
        if member_a.get('ref')!=a['way'] or member_b.get('ref')!=b['way']:
            raise ValueError('Lane-change boundary IDs differ from audited evidence')
        wa,wb=ways.get(a['way']),ways.get(b['way'])
        if wa is None or wb is None:
            raise ValueError('Lane-change evidence boundary is missing')
        for way in {wa.get('id'):wa,wb.get('id'):wb}.values():
            attrs=tags(way)
            if attrs.get('subtype')!='dashed' or any(
                    attrs.get(key)!='no' for key in
                    ('lane_change','lane_change:left','lane_change:right')):
                raise ValueError('Lane-change source boundary is not the audited prohibited dashed line')

        lanelet_pair=tuple(sorted((int(a['lanelet']),int(b['lanelet']))))
        if lanelet_pair not in approved:
            # CARLA paint evidence alone is not enough: unapproved pairs can
            # alter Lanelet2's longitudinal graph when near-coincident lines
            # are merged. Keep those restrictions until graph preservation is
            # independently established.
            skipped.append({'lanelets':list(lanelet_pair),
                            'reason':'no forward-topology-preserving map review'})
            continue

        if wa is wb:
            canonical=wa
            separation=0.0
        else:
            ga,gb=_boundary_geometry(wa,nodes),_boundary_geometry(wb,nodes)
            same_direction=(math.hypot(ga[0][0]-gb[0][0],ga[0][1]-gb[0][1])+
                            math.hypot(ga[-1][0]-gb[-1][0],ga[-1][1]-gb[-1][1]))
            reverse_direction=(math.hypot(ga[0][0]-gb[-1][0],ga[0][1]-gb[-1][1])+
                               math.hypot(ga[-1][0]-gb[0][0],ga[-1][1]-gb[0][1]))
            if same_direction>=reverse_direction:
                raise ValueError('Lane-change boundary directions do not match')
            separation=max(_directed_hausdorff(ga,gb),_directed_hausdorff(gb,ga))
            length_difference=abs(_line_length(ga)-_line_length(gb))
            if separation>plan['max_boundary_separation_m'] or length_difference>plan['max_boundary_length_difference_m']:
                raise ValueError('Current Lanelet boundaries differ from audited geometry')
            # The lower-ID line is a deterministic representative of the
            # same CARLA paint line. The maximum moved edge is bounded by the
            # independently measured Hausdorff separation above.
            canonical=min((wa,wb),key=lambda way:int(way.get('id')))
            duplicate=wb if canonical is wa else wa
            duplicate_refs=references(duplicate.get('id'))
            if (len(duplicate_refs)!=1 or duplicate_refs[0] not in {
                    (str(a['lanelet']),a['side']),(str(b['lanelet']),b['side'])}):
                raise ValueError('Duplicate boundary is used outside the audited pair')
            # A shared-way replacement is the Lanelet2 representation of
            # adjacent lanes; remove the now unreferenced duplicate way.
            if canonical is wa:
                member_b.set('ref',canonical.get('id'))
            else:
                member_a.set('ref',canonical.get('id'))
            if references(duplicate.get('id')):
                raise ValueError('Duplicate boundary remains referenced after merge')
            root.remove(duplicate)

        set_tags(canonical,{'lane_change':'yes','lane_change:left':'yes','lane_change:right':'yes'})
        applied.append({'lanelets':[int(a['lanelet']),int(b['lanelet'])],
                        'boundary_ways':[a['way'],b['way']],
                        'shared_way':canonical.get('id'),
                        'carla_road_id':a['carla_road_id'],
                        'carla_lane_ids':[a['carla_lane_id'],b['carla_lane_id']],
                        'max_boundary_separation_m':pair['hausdorff_m'],
                        'sampled_both_directions':sum(x['samples'] for x in pair['dense_carla'])})

    # A few audited shared-boundary merges disconnect exact longitudinal
    # joins because duplicate endpoint node IDs differ by a measured, bounded
    # amount. Apply only the per-pair endpoint references in the reviewed plan.
    applied_pairs={tuple(sorted(item['lanelets'])) for item in applied}
    snaps=plan.get('endpoint_snaps',[])
    seen_snap_keys=set()
    for snap in snaps:
        pair=tuple(sorted(map(int,snap['pair_lanelets'])))
        if pair not in applied_pairs:
            raise ValueError('Endpoint snap is not attached to an applied lane-change pair')
        key=(pair,str(snap['way']),snap['end'])
        if key in seen_snap_keys:
            raise ValueError('Duplicate endpoint snap in reviewed plan')
        seen_snap_keys.add(key)
        if snap['end'] not in ('first','last'):
            raise ValueError('Endpoint snap must target the first or last way node')
        way=ways.get(str(snap['way']))
        _,member=boundary_member(snap['lanelet'],snap['role'])
        if way is None or member.get('ref')!=way.get('id'):
            raise ValueError('Endpoint snap no longer matches its Lanelet boundary')
        refs=way.findall('nd')
        endpoint=refs[-1] if snap['end']=='last' else refs[0]
        if endpoint.get('ref')!=str(snap['from_node']):
            raise ValueError('Endpoint snap source node changed')
        old_node=nodes.get(str(snap['from_node']))
        new_node=nodes.get(str(snap['to_node']))
        if old_node is None or new_node is None:
            raise ValueError('Endpoint snap references a missing node')
        old_tags,new_tags=tags(old_node),tags(new_node)
        dx=float(old_tags['local_x'])-float(new_tags['local_x'])
        dy=float(old_tags['local_y'])-float(new_tags['local_y'])
        moved=math.hypot(dx,dy)
        if moved>float(snap['max_move_m']):
            raise ValueError('Endpoint snap exceeds audited geometry tolerance')
        endpoint.set('ref',str(snap['to_node']))

    ET.indent(root,space='  ')
    result=ET.tostring(root,encoding='UTF-8',xml_declaration=True)+b'\n'
    report={'input_sha256':digest(data),'output_sha256':digest(result),
            'evidence_sha256':digest(evidence_bytes),
            'runtime_xodr_sha256':plan['runtime_xodr_sha256'],
            'scope':f'{len(applied)} topology-reviewed CARLA-verified ordinary broken-line lateral connections; unreviewed pairs remain prohibited',
            'applied':applied,'skipped':skipped,
            'endpoint_snaps':plan.get('endpoint_snaps',[])}
    return result,report
