"""Current-pose proposals and native-route ordering. Never grants Drive authority."""
import csv,json,math,time
from pathlib import Path
from .geometry import contained,footprint
from .shoulder_segments import map_inventory
from .directional_shoulder_geometry import assess_shoulder_goal, direction_policy


def pose_tuple(p):
 q=p['orientation'];return p['position']['x'],p['position']['y'],math.atan2(2*(q['w']*q['z']+q['x']*q['y']),1-2*(q['y']**2+q['z']**2))


def project(line,p):
 best=None;s=0.
 for a,b in zip(line,line[1:]):
  dx,dy=b[0]-a[0],b[1]-a[1];length=math.hypot(dx,dy)
  if not length:continue
  t=max(0.,min(1.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/length**2))
  v=(math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy),s+t*length,math.atan2(dy,dx))
  if best is None or v[0]<best[0]:best=v
  s+=length
 if best is None:raise ValueError('EMPTY_CENTERLINE')
 return best,s


def native_route_distance(route,graph,current_pose):
 """Length of accepted Route's preferred road centrelines, clipped at ends.

 LaneletRoute contains lane IDs, not a driven trajectory. Lateral manoeuvre
 lengths cannot be inferred from overlapping parallel centreline endpoints;
 reject that measurement rather than substituting Euclidean or Dijkstra cost.
 """
 ids=[s['preferred_primitive']['id']for s in route['segments']]
 if not ids or any(i not in graph.lines for i in ids):raise ValueError('NATIVE_ROUTE_ROADS_MISSING')
 if math.dist(pose_tuple(route['start_pose'])[:2],pose_tuple(current_pose)[:2])>.1:raise ValueError('ROUTE_START_MISMATCH')
 for a,b in zip(ids,ids[1:]):
  if b not in {l.id for l in graph.routing.following(graph.lanelets[a])}:raise ValueError('LANE_CHANGE_DISTANCE_REQUIRES_NATIVE_TRAJECTORY')
  if math.dist(graph.lines[a][-1][:2],graph.lines[b][0][:2])>.1:raise ValueError('CENTERLINE_DISCONTINUITY')
 start,length0=project(graph.lines[ids[0]],pose_tuple(current_pose));goal,lengthn=project(graph.lines[ids[-1]],pose_tuple(route['goal_pose']))
 if start[0]>2 or abs((pose_tuple(current_pose)[2]-start[2]+math.pi)%(2*math.pi)-math.pi)>.5:raise ValueError('ROUTE_START_DIRECTION_OR_POSITION')
 d=goal[1]-start[1] if len(ids)==1 else length0-start[1]+sum(sum(math.dist(a[:2],b[:2]) for a,b in zip(graph.lines[i],graph.lines[i][1:])) for i in ids[1:-1])+goal[1]
 if not math.isfinite(d)or d<=0:raise ValueError('NON_FORWARD_ROUTE_DISTANCE')
 return {'route_distance_m':d,'distance_method':'accepted_native_route_preferred_centerline_clipped_2d','route_lanelets':ids}


def polygon_bounds_distance(point, polygon):
 """Euclidean lower bound from a point to a polygon's axis-aligned bounds.

 A value above the maximum goal distance proves that no point in this
 polygon can pass the later Euclidean prefilter. It is only a cheap
 preselection bound; native Route distance remains authoritative.
 """
 if not polygon:
  raise ValueError('EMPTY_SHOULDER_POLYGON')
 x,y=map(float,point[:2])
 if not math.isfinite(x) or not math.isfinite(y):
  raise ValueError('NONFINITE_EGO_POSITION')
 xs=[float(p[0]) for p in polygon];ys=[float(p[1]) for p in polygon]
 dx=max(min(xs)-x,0.,x-max(xs));dy=max(min(ys)-y,0.,y-max(ys))
 return math.hypot(dx,dy)


class AutomaticShoulderSelector:
 def __init__(self,map_path,coverage_csv,max_shoulder_route_distance_m=None,*,lanelet_coverage_csv=None):
  if max_shoulder_route_distance_m is not None and (not math.isfinite(max_shoulder_route_distance_m)or max_shoulder_route_distance_m<=0):raise ValueError('INVALID_MAX_ROUTE_DISTANCE')
  started=time.perf_counter();self.map=map_inventory(map_path)
  map_load=time.perf_counter()-started
  started=time.perf_counter();self.coverage=list(csv.DictReader(Path(coverage_csv).open()))
  coverage_load=time.perf_counter()-started
  self.timings={'map_inventory_s':round(map_load,6),'coverage_load_s':round(coverage_load,6),
                'map_cache':getattr(self.map,'_cache_status','memory_hit')}
  self.limit=max_shoulder_route_distance_m
  self.lanelet_history={}
  if lanelet_coverage_csv:
   for row in csv.DictReader(Path(lanelet_coverage_csv).open()):
    if row['map_sha256']!=self.map.sha256 or row['vehicle_sha256']!=self.map.vehicle_sha256:
     raise ValueError('LANELET_EVIDENCE_CONTEXT_MISMATCH')
    self.lanelet_history[row['lanelet_id']]=row

 def historical_state(self,segment,lid):
  """Evidence belongs to a tested lanelet, never its entire connected segment."""
  cid='SH-'+lid;new=self.lanelet_history.get(lid,{})
  if new.get('support_state')=='LIVE_VALIDATED' or cid in json.loads(segment['live_success_candidates']):return 'LIVE_VALIDATED'
  if new.get('support_state')=='PLANNER_VALIDATED' or cid in json.loads(segment['validated_candidates']):return 'PLANNER_VALIDATED'
  return 'GEOMETRY_VALID' if self.map.rows[lid]['geometry_valid'] else 'UNKNOWN'

 def proposals(self,current_pose,purpose='WEATHER',passenger_pose=None,passenger_radius_m=30.,*,weather_direction_policy=None,max_goal_distance_m=None):
  if purpose not in ('WEATHER','PICKUP','DROPOFF'):raise ValueError('INVALID_PURPOSE')
  if purpose!='WEATHER' and passenger_pose is None:raise ValueError('PASSENGER_LOCATION_REQUIRED')
  if max_goal_distance_m is not None and (not math.isfinite(max_goal_distance_m) or max_goal_distance_m<=0):raise ValueError('INVALID_MAX_GOAL_DISTANCE')
  if not hasattr(self,'timings'):self.timings={}
  current=pose_tuple(current_pose);fixtures={};status=[]
  started=time.perf_counter();bounds_time=goal_time=0.;goal_calls=0
  # Optional GUI-only preselection: do not alter historical Phase 21/22 tools.
  direction=direction_policy(weather_direction_policy) if (purpose=='WEATHER' and weather_direction_policy is not None) else None
  for row in self.coverage:
   historical='LIVE_VALIDATED' if row['live_success']=='True' else 'PLANNER_VALIDATED' if row['planner_validated']=='True' else 'GEOMETRY_VALID' if row['parking_geometry_found']=='True' else 'UNKNOWN'
   choices=[];errors=[];direction_rejections={};spatial_exclusions=0
   for lid in json.loads(row['lanelet_ids']):
    c='SH-'+lid
    try:
     # Exact lower bound: every generated goal is inside this lanelet polygon.
     # Skip expensive per-anchor footprint construction when even the polygon
     # bounds cannot pass the existing Euclidean goal prefilter.
     t=time.perf_counter()
     if max_goal_distance_m is not None and polygon_bounds_distance(current,self.map.rows[lid]['polygon'])>max_goal_distance_m:
      bounds_time+=time.perf_counter()-t
      spatial_exclusions+=1
      continue
     bounds_time+=time.perf_counter()-t
     # Goal geometry is reusable; historical start Pose is never used.
     t=time.perf_counter();goal_calls+=1
     try:alternatives=self.map.goal_options(c,current,approach_m=10.)
     except ValueError:
      alternatives=[]
     if not alternatives:alternatives=self.map.goal_options(c,approach_m=4.)
     if not alternatives:alternatives=self.map.placement_options(c)
     goal_time+=time.perf_counter()-t
     if not alternatives:raise ValueError('NO_PADDED_GEOMETRY_PLACEMENT')
     valid=[];r=self.map.rows[lid]
     for f in alternatives:
      p=pose_tuple(f['goal_pose'])
      if purpose!='WEATHER' and (r['legal_permission']!='ALLOWED' or math.dist(p[:2],passenger_pose[:2])>passenger_radius_m):continue
      if not contained(footprint(*p),r['polygon']):continue
      directional=None
      if direction is not None:
       directional=assess_shoulder_goal(current,p,direction)
       if not directional['eligible']:
        reason=directional['reason'];direction_rejections[reason]=direction_rejections.get(reason,0)+1
        continue
      f=dict(f,start_pose=current_pose,execution_authorized=False,planner_status='NOT_TESTED',route_status='NOT_TESTED',historical_status=self.historical_state(row,lid),evidence_scope='map-derived goal alternative; fresh current route/planner/scene required')
      if directional is not None:f['gui_direction_evidence']=directional
      valid.append((math.dist(p[:2],current[:2]),f))
     if not valid:raise ValueError('NO_PADDED_GOAL_WITH_PURPOSE_PERMISSION')
     # Retain a second longitudinal anchor instead of treating one failed
     # Route/Planner goal as failure of the entire shoulder. The real Ego
     # start above is identical for every alternative, never a test start.
     choices.append((min(v[0]for v in valid),sorted(valid,key=lambda item:item[0])[:3 if direction is not None else 2]))
    except (ValueError,KeyError)as e:errors.append(str(e))
   # Bounded spatial preselection only; final ranking uses native Route length.
   count=0
   # In GUI weather mode, keep forward alternatives *before* limiting lanes.
   # The previous two-nearest-lanes/two-anchors rule favored goals alongside
   # or behind the Ego, even when a later anchor was safer to consider.
   lane_limit=4 if direction is not None else 2
   anchor_limit=3 if direction is not None else 2
   for _,alternatives in sorted(choices,key=lambda x:x[0])[:lane_limit]:
    for i,(_,f) in enumerate(alternatives[:anchor_limit]):
     key=f['candidate_id']+('' if i==0 else '__goal'+str(i));fixtures[key]=f;count+=1
   status.append({'segment_id':row['segment_id'],'historical_status':historical,'proposal_count':count,'reason':';'.join(sorted(set(errors))) if not choices and not spatial_exclusions else '', 'legal_permission':'UNKNOWN','direction_rejections':direction_rejections,'spatial_prefilter_exclusions':spatial_exclusions})
  self.timings.update({'polygon_bounds_s':round(bounds_time,6),'goal_geometry_s':round(goal_time,6),
                       'goal_geometry_calls':goal_calls,'proposal_total_s':round(time.perf_counter()-started,6),
                       'proposals':len(fixtures)})
  return fixtures,status

 def rank(self,fixtures,native_results,graph,current_pose):
  rows=[];ranked=[]
  for item in native_results:
   cid=item['candidate_id'];row={'candidate_id':fixtures[cid].get('candidate_id',cid),'request_key':cid,'segment_id':fixtures[cid]['segment_id'],'route_accepted':bool(item.get('response',{}).get('status',{}).get('success')),'route_distance_m':None,'planner_status':'NOT_TESTED','reason':''}
   try:
    if not row['route_accepted'] or 'route' not in item:raise ValueError('NATIVE_ROUTE_REJECTED')
    row.update(native_route_distance(item['route'],graph,current_pose))
    if self.limit is not None and row['route_distance_m']>self.limit:raise ValueError('MAX_SHOULDER_ROUTE_DISTANCE')
    ranked.append((row['route_distance_m'],cid,item['route'],row))
   except ValueError as e:row['reason']=str(e)
   rows.append(row)
  return sorted(ranked,key=lambda x:(x[0],x[1])),rows

 def select(self,ranked,planner_check,purpose='WEATHER'):
  for _,cid,route,row in ranked:
   try:verdict=planner_check(cid,route)
   except Exception as error:verdict={'status':'UNKNOWN','reason':str(error)}
   row['planner_status']=verdict.get('status','UNKNOWN');row['planner_evidence']=verdict
   if verdict.get('status')=='STATIC_ROUTE_REPLAY_VALIDATED' and verdict.get('final_shoulder_with_margin015') and verdict.get('outside_map')==0 and verdict.get('outside_native')==0:
    return {'result':'SHOULDER_PLAN_SELECTED','candidate_id':row.get('candidate_id',cid),'request_key':cid,'route_distance_m':row['route_distance_m'],'route':route,'execution_authorized':False,'requires_current_scene_admission':True,'replanning_on_pose_or_context_change':True}
  return {'result':'NO_AVAILABLE_SHOULDER','execution_authorized':False,'fallback':'REQUEST_MINIMUM_RISK_STOP' if purpose=='WEATHER' else 'DEFER_PASSENGER_REQUEST','rightmost_lane_stop':'REQUIRES_CURRENT_RIGHTMOST_CONTEXT' if purpose=='WEATHER' else 'NOT_APPLICABLE'}


def route_distance_prefilter(fixtures,current_pose,max_route_distance_m):
 """Conservative moving-pose prefilter for a precomputed geometry catalog.

 Euclidean distance is only a proven lower bound, NEVER a route score. Any
 retained candidate still requires the existing native Route/Planner pipeline.
 Returning an empty set proves that no goal in this catalog can meet the cap.
 Candidate geometry may be cached; historical start poses/routes are not used.
 """
 if not math.isfinite(max_route_distance_m) or max_route_distance_m<=0:raise ValueError('INVALID_MAX_ROUTE_DISTANCE')
 current=pose_tuple(current_pose);retained={};rows=[]
 for key,fixture in fixtures.items():
  goal=pose_tuple(fixture['goal_pose']);lower=math.dist(current[:2],goal[:2])
  keep=lower<=max_route_distance_m
  rows.append({'request_key':key,'candidate_id':fixture['candidate_id'],'route_distance_lower_bound_m':lower,'requires_native_route':keep,'reason':'NATIVE_ROUTE_REQUIRED' if keep else 'ROUTE_DISTANCE_LOWER_BOUND_EXCEEDS_CAP'})
  if keep:retained[key]=dict(fixture,start_pose=current_pose)
 return retained,rows
