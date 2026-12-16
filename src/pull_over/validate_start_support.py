"""Validate finite native bounds with strictly verified initial rear support.

This does not modify Planner messages. Only a direct preceding road, sharing
both endpoint IDs and matching the native cap, may support initial overhang.
Raw native containment failures remain reported alongside composed results.
"""
import argparse,gzip,json,math,hashlib,xml.etree.ElementTree as ET
from pathlib import Path
from shapely.geometry import Polygon
from shapely.ops import unary_union
from pull_over.geometry import footprint
from pull_over.route_failure_audit import phase9_pose,interpolate

def support_polygon(previous, current_left, current_right, native_left, native_right, depth=1.51):
    # The caller verifies the graph/CARLA longitudinal relation as well.
    if math.dist(current_left[0],native_left[0])>1e-6 or math.dist(current_right[0],native_right[0])>1e-6:
        raise ValueError('native cap is not the map start cap')
    l,r=current_left[0],current_right[0];dx,dy=r[0]-l[0],r[1]-l[1];width=math.hypot(dx,dy)
    forward=(-dy/width,dx/width)
    c=((l[0]+r[0])/2,(l[1]+r[1])/2)
    ahead=((current_left[1][0]+current_right[1][0])/2,(current_left[1][1]+current_right[1][1])/2)
    if sum((ahead[i]-c[i])*forward[i] for i in [0,1])<0:forward=(-forward[0],-forward[1])
    # Width comes from actual predecessor polygon; this rectangle only clips
    # longitudinal depth and cannot create additional lateral road space.
    tangent=(dx/width,dy/width)
    pts=[(c[0]+t*tangent[0]-s*forward[0],c[1]+t*tangent[1]-s*forward[1])
         for t,s in [(-100,0),(100,0),(100,depth),(-100,depth)]]
    return previous.intersection(Polygon(pts))

def validate(folder,map_path,out):
    import carla
    from dynamic_routing.lanelet_graph import LaneletGraph
    from dynamic_routing.road_network import sample_line
    out=Path(out);out.mkdir(exist_ok=True,parents=True);folder=Path(folder)
    rows=json.load(gzip.open(folder/'native-replay.json.gz','rt'));route=json.load(open(folder/'input-goal.json'))
    evidence=json.load(open(folder/'result.json'))
    vehicle=Path('/project/config/vehicles/ford_crown/vehicle_info.param.yaml')
    if evidence['map_sha256']!=hashlib.sha256(Path(map_path).read_bytes()).hexdigest() or evidence['vehicle_sha256']!=hashlib.sha256(vehicle.read_bytes()).hexdigest():
        raise ValueError('map/vehicle evidence stale')
    root=ET.parse(map_path).getroot()
    def tags(e):return {t.get('k'):t.get('v')for t in e.findall('tag')}
    nodes={e.get('id'):(float(tags(e)['local_x']),float(tags(e)['local_y']))for e in root.findall('node')}
    refs={w.get('id'):[n.get('ref')for n in w.findall('nd')]for w in root.findall('way')}
    ways={k:[nodes[i]for i in v]for k,v in refs.items()}
    rels={int(e.get('id')):e for e in root.findall('relation')}
    def boundaries(i):return {m.get('role'):m.get('ref')for m in rels[i].findall('member')if m.get('role')in ['left','right']}
    def poly(i):
        b=boundaries(i);return Polygon(ways[b['left']]+ways[b['right']][::-1])
    first=route['segments'][0]['preferred_primitive']['id'];g=LaneletGraph(map_path)
    previous=list(g.routing.previous(g.lanelets[first]))
    if len(previous)!=1:raise ValueError('ambiguous or missing predecessor')
    pid=int(previous[0].id);a,b=boundaries(pid),boundaries(first)
    if any(refs[a[s]][-1]!=refs[b[s]][0]for s in ['left','right']):raise ValueError('unshared end nodes')
    if tags(rels[pid]).get('subtype')!='road':raise ValueError('predecessor is not driving road')
    c=carla.Client('127.0.0.1',2000);c.set_timeout(3);m=c.get_world().get_map()
    if 'Town03' not in m.name:raise ValueError('wrong CARLA map')
    def wp(i,f):
        p=sample_line(g.lines[i],f);return m.get_waypoint(carla.Location(x=p[0],y=-p[1],z=p[2]),lane_type=carla.LaneType.Driving)
    start=wp(pid,.97);goal=wp(first,.02);sequence=[];current=start
    for _ in range(20):
        sequence.append([current.road_id,current.lane_id])
        if (current.road_id,current.lane_id)==(goal.road_id,goal.lane_id):break
        nxt=current.next(.25)
        if len(nxt)!=1:raise ValueError('ambiguous CARLA successor')
        current=nxt[0]
    else:raise ValueError('CARLA forward continuation not proven')
    p0=rows[0]['path'];nl=[(p['x'],p['y'])for p in p0['left_bound']];nr=[(p['x'],p['y'])for p in p0['right_bound']]
    support=support_polygon(poly(pid),ways[b['left']],ways[b['right']],nl,nr)
    if support.is_empty or not support.is_valid:raise ValueError('invalid initial support')
    ids={s['preferred_primitive']['id']for s in route['segments']}|{10208417}
    raw_map=unary_union([poly(i)for i in ids]);mapped=raw_map.union(support)
    if not mapped.covers(Polygon(footprint(*phase9_pose(rows[0]['query_pose'])))):raise ValueError('initial full footprint not supported')
    count=0;raw_fail=0;fixed_fail=0;map_fail=0;used=[];last=None
    for qi,row in enumerate(rows):
        query=phase9_pose(row['query_pose'])
        if last is not None and math.dist(query[:2],last[:2])<1e-6:continue
        last=query;path=row['path'];pp=[phase9_pose(p['point']['pose'])for p in path['points']]
        nl=[(p['x'],p['y'])for p in path['left_bound']];nr=[(p['x'],p['y'])for p in path['right_bound']];native=Polygon(nl+nr[::-1])
        # Support is permitted only when this output has the exact same start
        # cap. No extension at later horizons, corners, goals or side bounds.
        exact_cap=math.dist(nl[0],ways[b['left']][0])<1e-6 and math.dist(nr[0],ways[b['right']][0])<1e-6
        allowed=native.union(support)if exact_cap else native
        i,j=row['forward_index'],row['next_index'];t=row.get('forward_fraction',0);x,y=pp[i],pp[i+1];dy=(y[2]-x[2]+math.pi)%(2*math.pi)-math.pi
        start=(x[0]+t*(y[0]-x[0]),x[1]+t*(y[1]-x[1]),x[2]+t*dy);ps=[start]+pp[i+1:j+1]
        samples=[query]+[p for x,y in zip(ps,ps[1:])for p in interpolate(x,y)]
        for p in samples:
            body=Polygon(footprint(*p));count+=1
            if not native.covers(body):
                raw_fail+=1
                if allowed.covers(body):used.append({'query':qi,'pose':p})
            fixed_fail+=not allowed.covers(body);map_fail+=not mapped.covers(body)
    final=phase9_pose(rows[-1]['path']['points'][-1]['point']['pose']);final_ok=poly(10208417).covers(Polygon(footprint(*final)))
    result={'status':'ROUTE_VALIDATED'if fixed_fail==map_fail==0 and final_ok else 'PARTIAL',
            'map_sha256':evidence['map_sha256'],'vehicle_sha256':evidence['vehicle_sha256'],
            'samples':count,'raw_native_failures_preserved':raw_fail,'composed_native_failures':fixed_fail,'supported_map_failures':map_fail,
            'first_lanelet':first,'verified_predecessor':pid,'carla_sequence':sequence,'support_depth_m':1.51,'support_area_m2':support.area,
            'support_polygon':list(support.exterior.coords),'supported_samples':used,'final_footprint_with_margin015':final_ok,
            'scope':'static native bounds plus verified initial rear support ONLY; no Planner output modification, obstacle or physical-drive validation'}
    (out/'start-support-validation.json').write_text(json.dumps(result,indent=2));print(json.dumps({k:v for k,v in result.items()if k not in ['support_polygon','supported_samples']},indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('folder');p.add_argument('map');p.add_argument('output');a=p.parse_args();validate(a.folder,a.map,a.output)
