"""Continuous padded-body scene check retaining the existing 1m object gap."""
import math
from shapely.geometry import Polygon,LineString,Point
from shapely.ops import unary_union
from .geometry import footprint,distance

def swept_scene_clear(objects,poses,current,radii):
 if len(poses)<2 or len(radii)!=len(objects['objects']):raise ValueError('scene geometry context missing')
 _,i=min((distance(current[:2],a[:2],b[:2]),i)for i,(a,b)in enumerate(zip(poses,poses[1:])))
 forward=[current]+poses[i+1:];bodies=[]
 for a,b in zip(forward,forward[1:]):
  d=math.dist(a[:2],b[:2]);dy=(b[2]-a[2]+math.pi)%(2*math.pi)-math.pi
  if d>3:raise ValueError('scene sweep discontinuity')
  count=max(1,math.ceil(d/.1),math.ceil(abs(dy)/math.radians(.5)))
  previous=None
  for j in range(count+1):
   t=j/count;body=Polygon(footprint(a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1]),a[2]+t*dy))
   if previous is not None:bodies.append(unary_union([previous,body]).convex_hull)
   previous=body
 # Bound the tiny arc bulge between <=0.5 degree rotation samples outward.
 sweep=unary_union(bodies).buffer(.001)
 details=[]
 for obj,radius in zip(objects['objects'],radii):
  k=obj['kinematics'];p=k['initial_pose_with_covariance']['pose']['position'];tracks=[[(p['x'],p['y'])]]
  tracks += [[(p['position']['x'],p['position']['y'])for p in prediction['path']] for prediction in k['predicted_paths']]
  if not k['predicted_paths'] or not all(tracks) or not math.isfinite(radius) or radius<=0:raise ValueError('unknown object prediction/shape')
  separation=min(sweep.distance(Point(t[0]) if len(t)==1 else LineString(t))-radius for t in tracks)
  details.append(dict(clear=separation>1.,minimum_padded_body_clearance_m=separation,required_clearance_m=1.))
 return all(d['clear']for d in details),details
