"""Finite static checks of native receding-horizon outputs, NOT driving success.

Run only as an analysis tool with Shapely in an isolated dependency directory.
Never repairs map polygons or substitutes curves for Planner outputs.
"""
import argparse,csv,gzip,hashlib,json,math,xml.etree.ElementTree as ET
from pathlib import Path
from shapely.geometry import Polygon
from shapely.ops import unary_union
from pull_over.geometry import footprint

def validate(folder,map_path,shoulder,out):
 folder=Path(folder);out=Path(out);out.mkdir(parents=True,exist_ok=True)
 rows=json.load(gzip.open(folder/'native-replay.json.gz','rt'));route=json.load(open(folder/'input-goal.json'));root=ET.parse(map_path).getroot()
 if not rows:
  result={'status':'PARTIAL','reason':'NO_SELECTED_NATIVE_REPLAY','interpolated_samples':0,
          'final_shoulder_with_margin015':False,'physical_drive':False,
          'outside_map':None,'outside_native':None}
  (out/'full-route-static-validation.json').write_text(json.dumps(result,indent=2))
  print(json.dumps(result));return
 def tags(e):return {t.get('k'):t.get('v')for t in e.findall('tag')}
 nodes={n.get('id'):(float(tags(n)['local_x']),float(tags(n)['local_y'])) for n in root.findall('node')}
 ways={w.get('id'):[nodes[n.get('ref')]for n in w.findall('nd')]for w in root.findall('way')}
 rels={r.get('id'):r for r in root.findall('relation')}
 def polygon(lid):
  b={m.get('role'):m.get('ref')for m in rels[str(lid)].findall('member')if m.get('role')in('left','right')};return Polygon(ways[b['left']]+ways[b['right']][::-1])
 ids={s['preferred_primitive']['id']for s in route['segments']};polys=[polygon(i)for i in ids|{int(shoulder)}]
 if any(not p.is_valid for p in polys):raise ValueError('invalid map polygon; not silently repaired')
 area=unary_union(polys);sp=polygon(shoulder)
 def pose(p):return (p['position']['x'],p['position']['y'],2*math.atan2(p['orientation']['z'],p['orientation']['w']))
 def body(p):return Polygon(footprint(*p))
 def dense(a,b):
  dy=(b[2]-a[2]+math.pi)%(2*math.pi)-math.pi;n=max(1,math.ceil(math.dist(a[:2],b[:2])/.1),math.ceil(abs(dy)/math.radians(.5)))
  return [(a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n,a[2]+dy*i/n)for i in range(n+1)]
 checks=[];selected=None;last=None;total_distance=0.;samples=0;outside_map=0;outside_native=0;invalid_native=0;without_margin=0;max_outside_area=0.
 for index,row in enumerate(rows):
  query=pose(row['query_pose'])
  if last is not None and math.dist(query[:2],last[:2])<1e-6:continue
  last=query;path=row['path'];pp=[pose(x['point']['pose'])for x in path['points']]
  bounds=path['left_bound']+path['right_bound'][::-1];native=Polygon([(p['x'],p['y'])for p in bounds]);ok=native.is_valid and not native.is_empty
  invalid_native+=not ok
  i,j=row['forward_index'],row['next_index'];t=row.get('forward_fraction',0.)
  a,b=pp[i],pp[min(i+1,len(pp)-1)];dy=(b[2]-a[2]+math.pi)%(2*math.pi)-math.pi;start=(a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t,a[2]+dy*t)
  ps=[start]+pp[i+1:j+1]
  denseposes=[query]+[p for a,b in zip(ps,ps[1:])for p in dense(a,b)]
  cm=sum(not area.covers(body(p))for p in denseposes);cn=sum(not native.covers(body(p))for p in denseposes)if ok else len(denseposes)
  plain=sum(not native.covers(Polygon(footprint(*p,margin=0.)))for p in denseposes)if ok else len(denseposes)
  without_margin+=plain
  max_area=max((body(p).difference(native).area for p in denseposes),default=0.) if ok else None
  if max_area is not None:max_outside_area=max(max_outside_area,max_area)
  samples+=len(denseposes);outside_map+=cm;outside_native+=cn
  total_distance+=sum(math.dist(a[:2],b[:2])for a,b in zip(ps,ps[1:]))
  goal=row.get('selected_goal');ge=None;method='UNKNOWN'
  if goal:
   ge=math.dist(pp[-1][:2],pose(goal['pose'])[:2]);texts=[m.get('text','')for m in row.get('info',{}).get('markers',[])];method=next((s for s in texts if 'SHIFT' in s or 'ARC' in s),'UNKNOWN')
   if ge<.1 and goal.get('uuid')==route.get('uuid') and method!='UNKNOWN' and selected is None:selected=(index,row)
  checks.append({'query':index,'path_points':len(pp),'samples':len(denseposes),'outside_map':cm,'outside_native':cn,'outside_native_without_margin':plain,'max_outside_native_area_m2':max_area,'native_valid':ok,'method':method,'goal_error':ge,'query_path_error':row.get('query_path_error_m')})
 final=pose(rows[-1]['path']['points'][-1]['point']['pose']);final_fit=sp.covers(body(final))
 # A final published endpoint is not evidence that the synthetic query chain
 # reached it. In particular ARC leg switches can leave the last query off
 # the new path. Preserve local-path certificates separately in that case.
 completion=json.loads((folder/'replay-summary.json').read_text())
 completed=completion.get('end') in ('SELECTED_GOAL_REACHED','FIXED_GOAL_REACHED')
 final_query_error=math.dist(pose(completion['last_query_pose'])[:2],final[:2])
 completed=completed and final_query_error<.2
 result={'status':'STATIC_ROUTE_REPLAY_VALIDATED' if completed and final_fit and outside_map==outside_native==invalid_native==0 and selected else 'PARTIAL',
 'replay_end':completion.get('end'),'final_query_error_m':final_query_error,'replay_completed':completed,
 'map_sha256':hashlib.sha256(Path(map_path).read_bytes()).hexdigest(),'route_uuid':route['uuid'],'route_start_pose':route['start_pose'],
 'selected_native_snapshot':selected[0]if selected else None,'unique_queries':len(checks),'interpolated_samples':samples,'sampled_path_distance_m':total_distance,
 'outside_map':outside_map,'outside_native':outside_native,'invalid_native_polygons':invalid_native,'final_pose':final,'final_shoulder_with_margin015':final_fit,
 'outside_native_without_margin':without_margin,'max_outside_native_area_m2':max_outside_area,
 'step_m':.1,'yaw_step_deg':.5,'real_obstacles':'NOT_PROVEN','regulations':'UNKNOWN','physical_drive':False,'scope':'finite native-output replay including query footprints; not vehicle dynamics, traffic/velocity planning, or mathematical continuous proof'}
 if selected:
  idx,row=selected
  pp=[pose(p['point']['pose'])for p in row['path']['points']];i=row['forward_index'];t=row.get('forward_fraction',0.);a,b=pp[i],pp[i+1];dy=(b[2]-a[2]+math.pi)%(2*math.pi)-math.pi
  start=(a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t,a[2]+dy*t);ps=[start]+pp[i+1:]
  denseposes=[pose(row['query_pose'])]+[p for a,b in zip(ps,ps[1:])for p in dense(a,b)]
  native=Polygon([(p['x'],p['y'])for p in row['path']['left_bound']+row['path']['right_bound'][::-1]])
  cm=sum(not area.covers(body(p))for p in denseposes);cn=sum(not native.covers(body(p))for p in denseposes)
  local={'status':'PLANNER_LOCAL_PATH_VALIDATED' if cm==cn==0 and sp.covers(body(pp[-1])) else 'PARTIAL','query':idx,'start_pose':row['query_pose'],'route_uuid':route['uuid'],'samples':len(denseposes),'outside_map':cm,'outside_native':cn,'final_shoulder_with_margin015':sp.covers(body(pp[-1])),'map_sha256':result['map_sha256'],'route_lanelets':sorted(ids),'target_shoulder':int(shoulder),'scope':'selected native local suffix from recorded query pose; full route result is reported separately'}
  (out/'selected-local-validation.json').write_text(json.dumps(local,indent=2));result['selected_local_path']=local['status']
  with (out/'selected-native-path.csv').open('w')as f:
   w=csv.writer(f);w.writerow(['x','y','yaw']);w.writerows(pose(p['point']['pose'])for p in row['path']['points'])
  (out/'selected-native-output.json').write_text(json.dumps(row,indent=2))
 (out/'full-route-static-validation.json').write_text(json.dumps(result,indent=2));(out/'query-checks.json').write_text(json.dumps(checks,indent=2))
 print(json.dumps(result,indent=2))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('folder');p.add_argument('map');p.add_argument('shoulder');p.add_argument('output');a=p.parse_args();validate(a.folder,a.map,a.shoulder,a.output)
