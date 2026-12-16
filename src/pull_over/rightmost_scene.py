"""Existing scene margins plus explicit Lanelet stop-line/body exclusion."""
import xml.etree.ElementTree as ET
from functools import lru_cache
from .geometry import footprint,edges,intersects,distance,inside
from .live_validation import selected_goal_clearances
@lru_cache(maxsize=2)
def stop_lines(map_path):
 root=ET.parse(map_path).getroot()
 def tags(e):return {x.get('k'):x.get('v')for x in e.findall('tag')}
 nodes={e.get('id'):(float(tags(e)['local_x']),float(tags(e)['local_y']))for e in root.findall('node')}
 refs={m.get('ref')for r in root.findall('relation')for m in r.findall('member')if m.get('role')=='ref_line'}
 return [[nodes[n.get('ref')]for n in w.findall('nd')]for w in root.findall('way')if w.get('id')in refs or 'stop_line'in tags(w).values()]
def validate_stop_scene(world,pose,z,map_path,*,minimum_clearance_m=15):
 result=selected_goal_clearances(world,pose,z)
 if minimum_clearance_m and min(result.values())<minimum_clearance_m:raise ValueError('JUNCTION_OR_CROSSWALK_TOO_CLOSE')
 body=footprint(*pose);lines=stop_lines(map_path);minimum=None
 for line in lines:
  for a,b in zip(line,line[1:]):
   if any(intersects(a,b,c,d)for c,d in edges(body)) or inside(a,body) or inside(b,body):raise ValueError('PADDED_BODY_CROSSES_STOP_LINE')
   dist=min(distance(p,a,b)for p in body)
   minimum=dist if minimum is None else min(minimum,dist)
 result.update(stop_lines_checked=len(lines),padded_body_stop_line_distance_m=minimum)
 return result
