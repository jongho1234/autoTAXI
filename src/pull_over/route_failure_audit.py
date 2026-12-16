"""Explain recorded native path failures without granting driving permission.

All road polygons are a diagnostic comparison, never an authorized corridor.
Uses the same finite sampling as Phase9 so no failing sample is discarded.
"""
import argparse
import csv
import gzip
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from shapely.geometry import Point, Polygon, LineString
from shapely.ops import unary_union
from pull_over.geometry import footprint


def yaw(q):
    return math.atan2(2*(q['w']*q['z']+q['x']*q['y']),
                      1-2*(q['y']**2+q['z']**2))


def phase9_pose(p):
    return (p['position']['x'], p['position']['y'],
            2*math.atan2(p['orientation']['z'], p['orientation']['w']))


def interpolate(a, b, step=.1):
    dy=(b[2]-a[2]+math.pi)%(2*math.pi)-math.pi
    n=max(1,math.ceil(math.dist(a[:2],b[:2])/step),math.ceil(abs(dy)/math.radians(.5)))
    return [(a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n,a[2]+dy*i/n)
            for i in range(n+1)]


def classify(body, native, route_area, all_roads, start_cap):
    if native.covers(body) and route_area.covers(body):
        return 'PASS'
    if all_roads.covers(body):
        return 'START_CORRIDOR_CAP' if start_cap else 'ROUTE_CORRIDOR_SCOPE'
    return 'OUTSIDE_MAPPED_ROAD_POLYGON'


def audit(folder, map_file, out):
    folder,out=Path(folder),Path(out);out.mkdir(parents=True,exist_ok=True)
    rows=json.load(gzip.open(folder/'native-replay.json.gz','rt'))
    route=json.loads((folder/'input-goal.json').read_text())
    root=ET.parse(map_file).getroot()
    def tags(e):return {t.get('k'):t.get('v') for t in e.findall('tag')}
    nodes={n.get('id'):(float(tags(n)['local_x']),float(tags(n)['local_y'])) for n in root.findall('node')}
    ways={w.get('id'):[nodes[n.get('ref')] for n in w.findall('nd')] for w in root.findall('way')}
    ids={s['preferred_primitive']['id'] for s in route['segments']}
    primitives={p['id'] for s in route['segments'] for p in s['primitives']}
    polygons={};boundaries={};kinds={};invalid=[]
    for r in root.findall('relation'):
        t=tags(r)
        if t.get('type')!='lanelet':continue
        b={m.get('role'):m.get('ref') for m in r.findall('member') if m.get('role') in ('left','right')}
        if len(b)!=2:continue
        lid=int(r.get('id'));poly=Polygon(ways[b['left']]+ways[b['right']][::-1])
        if not poly.is_valid:
            if lid in primitives|{10208417}:raise ValueError(f'invalid Route polygon {lid}')
            invalid.append(lid)
            continue  # Unrelated invalid polygons never become authorized road.
        polygons[lid]=poly;kinds[lid]=t.get('subtype');boundaries[lid]=b
    area=unary_union([polygons[i] for i in ids|{10208417}])
    all_route=unary_union([polygons[i] for i in primitives|{10208417}])
    roads=unary_union([p for i,p in polygons.items() if kinds[i]=='road']+[polygons[10208417]])
    records=[];failures=[];distance=0.;last_query=None;max_yaw_difference=0.
    for qi,row in enumerate(rows):
        query=phase9_pose(row['query_pose'])
        if last_query is not None and math.dist(query[:2],last_query[:2])<1e-6:continue
        last_query=query
        path=row['path'];pp=[phase9_pose(x['point']['pose']) for x in path['points']]
        for x in path['points']:
            q=x['point']['pose']['orientation']
            delta=(yaw(q)-2*math.atan2(q['z'],q['w'])+math.pi)%(2*math.pi)-math.pi
            max_yaw_difference=max(max_yaw_difference,abs(delta))
        native=Polygon([(p['x'],p['y']) for p in path['left_bound']+path['right_bound'][::-1]])
        if not native.is_valid:raise ValueError('invalid native bounds')
        i,j=row['forward_index'],row['next_index'];t=row.get('forward_fraction',0.)
        a,b=pp[i],pp[min(i+1,len(pp)-1)];dy=(b[2]-a[2]+math.pi)%(2*math.pi)-math.pi
        start=(a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t,a[2]+dy*t)
        ps=[start]+pp[i+1:j+1]
        samples=[(query,distance,'query')];local_distance=0.
        for a,b in zip(ps,ps[1:]):
            dense=interpolate(a,b);length=math.dist(a[:2],b[:2])
            samples.extend((p,distance+local_distance+length*k/(len(dense)-1),'interpolated') for k,p in enumerate(dense))
            local_distance+=length
        for si,(p,s,kind) in enumerate(samples):
            corners=footprint(*p);body=Polygon(corners);plain=Polygon(footprint(*p,margin=0))
            good=area.covers(body) and native.covers(body)
            rec={'sample_id':len(records),'query':qi,'query_sample':si,'x':p[0],'y':p[1],
                 'yaw':p[2],'cumulative_m':s,'kind':kind,'pass':good}
            records.append(rec)
            if good:continue
            lanes=[lid for lid in ids if polygons[lid].covers(Point(p[:2]))]
            near=[lid for lid,poly in polygons.items() if kinds[lid]=='road' and poly.intersects(body)]
            failing=[name for name,c in zip(['front_left','rear_left','rear_right','front_right'],corners) if not native.covers(Point(c))]
            rec.update(lanelet_ids=lanes,overlapping_road_lanelets=near,footprint=corners,
                       native_outside_vertices=failing,native_outside_area_m2=body.difference(native).area,
                       native_without_margin_outside=not native.covers(plain),
                       all_road_covers=roads.covers(body),all_route_primitives_cover=all_route.covers(body),
                       max_vertex_outside_distance_m=max(Point(c).distance(native) for c in corners),
                       classification=classify(body,native,area,roads,qi==0),
                       route_map_outside=not area.covers(body),native_outside=not native.covers(body),
                       native_boundary_wkt=native.wkt)
            failures.append(rec)
        distance+=local_distance
    for r in failures:
        k=r['sample_id'];r['previous_pass']=records[k-1]['pass'] if k else None
        r['next_pass']=records[k+1]['pass'] if k+1<len(records) else None
    # Store every failing footprint; store each native boundary once, not 73 times.
    bounds={str(r['query']):r.pop('native_boundary_wkt') for r in failures}
    (out/'failure_boundaries.json').write_text(json.dumps(bounds))
    (out/'failed_samples.json').write_text(json.dumps(failures,indent=2))
    keys=[k for k in failures[0] if k!='native_boundary_wkt']
    with (out/'failed_samples.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=keys);w.writeheader()
        for r in failures:w.writerow({k:json.dumps(v) if isinstance(v,(list,dict)) else v for k,v in r.items()})
    summary={'samples':len(records),'failures':len(failures),'query_counts':{},'classifications':{},
             'max_quaternion_yaw_difference_rad':max_yaw_difference,'map':str(map_file),
             'unrelated_invalid_polygons_excluded_from_diagnostic_union':invalid,
             'scope':'diagnostic all-road union does not authorize leaving the actual Route/native bounds'}
    for r in failures:
        for field,key in [('query_counts',str(r['query'])),('classifications',r['classification'])]:
            summary[field][key]=summary[field].get(key,0)+1
    (out/'summary.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps(summary,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('folder');p.add_argument('map');p.add_argument('output')
    a=p.parse_args();audit(a.folder,a.map,a.output)
