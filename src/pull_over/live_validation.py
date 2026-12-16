"""Read-only geometry checks for bounded, previously verified CARLA shoulders.

No saved path is executed and no driving authority is created here. Native
current BPP output, including its own bounds, is required by the admission tool.
"""
import hashlib,json,math,time,xml.etree.ElementTree as ET
from pathlib import Path
from .geometry import footprint,contained,valid_polygon
from .shoulder_segments import location_for

TRIAL_LOCATIONS = {
 'SH-10208417': (2707,10208417,43,-2,3.49999659,46.848999),
 'SH-10204921': (1647,10204921,6,-3,3.500000025,49.237489),
 'SH-10205097': (1675,10205097,7,-3,3.499999472,35.824198),
}

def yaw(p):
 q=p.orientation
 return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

def polygons(map_path,road=2707,shoulder=10208417):
 root=ET.parse(map_path).getroot()
 def tags(e):return {t.get('k'):t.get('v')for t in e.findall('tag')}
 nodes={e.get('id'):(float(tags(e)['local_x']),float(tags(e)['local_y']))for e in root.findall('node')}
 ways={e.get('id'):[nodes[n.get('ref')]for n in e.findall('nd')]for e in root.findall('way')}
 def bounds(lid):
  r=next(e for e in root.findall('relation')if e.get('id')==str(lid))
  return {m.get('role'):ways[m.get('ref')]for m in r.findall('member')if m.get('role')in('left','right')}
 a,b=bounds(road),bounds(shoulder)
 if a['right']!=b['left']:raise ValueError('road/shoulder boundary not identical')
 area=a['left']+b['right'][::-1];parking=b['left']+b['right'][::-1]
 if not valid_polygon(area)or not valid_polygon(parking):raise ValueError('invalid polygons')
 return area,parking

def validate_native_path(path,current_pose,map_path,candidate_id="SH-10208417"):
 road,shoulder,*_=location_for(candidate_id,map_path)
 area,parking=polygons(map_path,road,shoulder)
 if path.header.frame_id!='map' or len(path.points)<3:raise ValueError('native map-frame path required')
 pp=[(p.point.pose.position.x,p.point.pose.position.y,yaw(p.point.pose))for p in path.points]
 native=[(p.x,p.y)for p in path.left_bound]+[(p.x,p.y)for p in reversed(path.right_bound)]
 if not valid_polygon(native):raise ValueError('native bounds missing/invalid')
 current=(current_pose.position.x,current_pose.position.y,yaw(current_pose));best=None
 for i,(a,b)in enumerate(zip(pp,pp[1:])):
  dx,dy=b[0]-a[0],b[1]-a[1];den=dx*dx+dy*dy
  f=max(0.,min(1.,((current[0]-a[0])*dx+(current[1]-a[1])*dy)/den))if den else 0.
  d=math.hypot(current[0]-a[0]-f*dx,current[1]-a[1]-f*dy)
  if best is None or d<best[0]:best=(d,i,f)
 error,i,f=best
 if error>.3:raise ValueError('current rear axle does not match native path')
 a,b=pp[i:i+2];dy=(b[2]-a[2]+math.pi)%(2*math.pi)-math.pi
 first=(a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1]),a[2]+f*dy)
 forward=[first]+pp[i+1:];samples=[current];distance=0.
 for a,b in zip(forward,forward[1:]):
  d=math.dist(a[:2],b[:2]);distance+=d;dy=(b[2]-a[2]+math.pi)%(2*math.pi)-math.pi
  count=max(1,math.ceil(d/.1),math.ceil(abs(dy)/math.radians(.5)))
  samples.extend((a[0]+(b[0]-a[0])*j/count,a[1]+(b[1]-a[1])*j/count,a[2]+dy*j/count)for j in range(count+1))
 if not 10<distance<45:raise ValueError('not a bounded short shoulder approach')
 for p in samples:
  body=footprint(*p)
  if not contained(body,area,True):raise ValueError('continuous footprint outside road+shoulder')
  if not contained(body,native,True):raise ValueError('continuous footprint outside native Drivable Area')
 if not contained(footprint(*pp[-1]),parking,True):raise ValueError('main output is not fully inside target shoulder')
 return {'candidate_id':candidate_id,'road_lanelet':road,'shoulder_lanelet':shoulder,'samples':len(samples),'path_distance_m':distance,
         'start_error_m':error,'final_pose':pp[-1],'margin_m':.15,'native_and_map_pass':True},samples

def selected_goal_clearances(world,final_pose,z):
 """Read the same road-scene distances for selection and final admission."""
 import carla
 from .geometry import distance
 mp=world.get_map();x,y,_=final_pose;wp=mp.get_waypoint(carla.Location(x=x,y=-y,z=z))
 ds=[]
 for direction in ('next','previous'):
  w=wp;d=0.
  while not w.is_junction and d<100:
   nxt=getattr(w,direction)(.5)
   if len(nxt)!=1:break
   w=nxt[0];d+=.5
  ds.append(d)
 junction=min(ds);crosswalks=mp.get_crosswalks()
 crosswalk=min(distance((x,y),(a.x,-a.y),(b.x,-b.y))for a,b in zip(crosswalks,crosswalks[1:])if a.distance(b)<20)
 return {'junction_distance_m':junction,'crosswalk_distance_m':crosswalk}

def prepare_controlled_trial(world,route,path,current_pose,validation,map_path,vehicle_path):
 """Reuse Manager selection under MRM spatial policy, without an ODD event.

This controlled CARLA trial is not passenger legality approval, a weather
execution, or permission to reuse a saved path. The separate admission tool
also requires fresh objects, sensors, mode and scene checks.
 """
 import carla
 from rosidl_runtime_py.convert import message_to_ordereddict
 from .geometry import distance
 from .manager import Candidate,PlannerEvidence,RouteEvidence,Request,RequestType,PullOverManager,ValidationStatus
 clearance=selected_goal_clearances(world,validation['final_pose'],path.points[-1].point.pose.position.z)
 junction=clearance['junction_distance_m'];crosswalk=clearance['crosswalk_distance_m']
 if junction<15 or crosswalk<15:raise ValueError('selected goal too close to junction/crosswalk')
 mh=hashlib.sha256(Path(map_path).read_bytes()).hexdigest();vh=hashlib.sha256(Path(vehicle_path).read_bytes()).hexdigest()
 if mh!='deb678435d74ba6a83031f9ee9833ed45499ee7186a25505fb83a5a7b734c4dd' or vh!='127157d232d3aef87d75a404eeb406e1d9f6ae6ebbe1d40fa6e1b3397b89c78f':raise ValueError('trial map/vehicle differs from verified context')
 ph=hashlib.sha256(json.dumps(message_to_ordereddict(path),sort_keys=True).encode()).hexdigest()
 current=(current_pose.position.x,current_pose.position.y);goal=(route.goal_pose.position.x,route.goal_pose.position.y,yaw(route.goal_pose));token=ph+str(list(route.uuid.uuid));now=time.monotonic()
 cid=validation['candidate_id'];road,shoulder,carla_road,carla_lane,width,length=location_for(cid,map_path)
 candidate=Candidate(cid,str(shoulder),(str(road),),*goal,width,length,carla_road,carla_lane,
  junction_distance=junction,legal_permission=None,footprint_clear=True,approach_valid=True,
  obstacle_clear=True,validation_status=ValidationStatus.PLANNER_VALIDATED,crosswalk_distance=crosswalk,
  obstacle_context=token,obstacle_checked_at=now)
 evidence=PlannerEvidence(candidate.id,mh,vh,ph,'current_native_behavior_path_planner',current,tuple(validation['final_pose']),True,
  goal_boundary_margin_m=validation.get('goal_boundary_margin_m',.75))
 reach=RouteEvidence(candidate.id,mh,vh,current,token,goal,True,(str(road),),str(list(route.uuid.uuid)),now,approach_valid=True,route_distance_m=validation['path_distance_m'])
 manager=PullOverManager([candidate],map_sha256=mh,vehicle_sha256=vh,planner_evidence=[evidence])
 req=Request('controlled-trial-'+cid,RequestType.WEATHER_MRM,goal[:2],45.,current_pose=current,route_lanelets=(str(road),),route_token=token,require_planner=True,require_obstacles=True,obstacle_context=token,travel_safe=True)
 result=manager.prepare_reachable(req,[reach],now=now)
 if result['result']!='CANDIDATE_PREPARED':raise ValueError('Manager rejected trial: '+str(result))
 result.update(experiment='controlled dry CARLA trial; MRM selection criteria only; NO weather event',map_sha256=mh,vehicle_sha256=vh,path_sha256=ph,junction_distance_m=junction,crosswalk_distance_m=crosswalk,selected_native_goal=validation['final_pose'])
 return result
