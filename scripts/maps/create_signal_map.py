"""Add one evidence-matched signal to a NEW Local-projector Town01 map.
Run in the Autoware container (numpy already installed). Source map is never written.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from match_signal_lanelets import match

p=argparse.ArgumentParser()
p.add_argument('source')
p.add_argument('inventory')
p.add_argument('output')
p.add_argument('--opendrive-id',required=True)
a=p.parse_args()
source=Path(a.source)
out=Path(a.output)
assert out.resolve()!=source.resolve() and not out.exists(), 'Output must be a new file'
inventory=json.loads(Path(a.inventory).read_text())
assert inventory['map'].endswith('/Town01')
signal=next(x for x in inventory['signals'] if x['opendrive_id']==a.opendrive_id)
rows=[x for x in match(source,inventory) if x['opendrive_id']==a.opendrive_id]
assert len(rows)==1 and rows[0]['result']=='UNIQUE_GEOMETRIC_MATCH'
assert len(signal['stop_waypoints'])==1 and len(signal['light_boxes'])==1
root=ET.parse(source).getroot()
# Local x/y are authoritative. Fit nominal lat/lon from the existing map's own
# convention, and reject a non-affine geographic mapping rather than inventing it.
xy=[]
geo=[]
for n in root.findall('node'):
    tags={t.get('k'):t.get('v') for t in n.findall('tag')}
    xy.append([float(tags['local_x']),float(tags['local_y']),1.0])
    geo.append([float(n.get('lat')),float(n.get('lon'))])
xy=np.array(xy)
geo=np.array(geo)
coeff=np.linalg.lstsq(xy,geo,rcond=None)[0]
residual=float(np.max(np.abs(xy@coeff-geo)))
assert residual < 1e-7, 'Source geographic convention needs manual review'
base=9000000+int(a.opendrive_id)*20
ids={int(e.get('id')) for e in root if e.get('id')}
assert not any(base<=i<base+20 for i in ids)
next_id=base

def tag(element,**values):
    for k,v in values.items(): ET.SubElement(element,'tag',k=k,v=str(v))
def node(x,y,z):
    global next_id
    nid=next_id
    next_id+=1
    lat,lon=np.array([x,y,1.0])@coeff
    n=ET.SubElement(root,'node',id=str(nid),version='1',lat=f'{lat:.12f}',lon=f'{lon:.12f}')
    tag(n,local_x=f'{x:.6f}',local_y=f'{y:.6f}',ele=f'{z:.6f}')
    return nid
def way(points,**tags):
    global next_id
    refs=[node(*point) for point in points]
    wid=next_id
    next_id+=1
    w=ET.SubElement(root,'way',id=str(wid),version='1')
    for ref in refs: ET.SubElement(w,'nd',ref=str(ref))
    tag(w,**tags)
    return wid

stop=signal['stop_waypoints'][0]
loc=stop['location']
yaw=-math.radians(stop['yaw'])
nx,ny=-math.sin(yaw),math.cos(yaw)
half=stop['width']/2
stop_id=way([(loc['x']+s*nx*half,-loc['y']+s*ny*half,loc['z']) for s in (1,-1)],type='stop_line',subtype='solid')
box=signal['light_boxes'][0]
c,e=box['location'],box['extent']
angle=math.radians(box['rotation']['yaw'])
light_id=way([(c['x']+s*math.cos(angle)*e['x'],-c['y']-s*math.sin(angle)*e['x'],c['z']-e['z']) for s in (-1,1)],
             type='traffic_light',subtype='red_yellow_green',height=f"{2*e['z']:.6f}")
reg_id=base+19
reg=ET.SubElement(root,'relation',id=str(reg_id),version='1')
ET.SubElement(reg,'member',type='way',ref=str(stop_id),role='ref_line')
ET.SubElement(reg,'member',type='way',ref=str(light_id),role='refers')
tag(reg,type='regulatory_element',subtype='traffic_light')
lanelet_id=rows[0]['lanelet_candidates'][0]
lanelet=next(r for r in root.findall('relation') if r.get('id')==str(lanelet_id))
ET.SubElement(lanelet,'member',type='relation',ref=str(reg_id),role='regulatory_element')
# Keep standard node/way/relation ordering for other map readers.
root[:]=sorted(root,key=lambda e: {'node':0,'way':1,'relation':2}.get(e.tag,3))
ET.indent(root,space='  ')
out.parent.mkdir(parents=True,exist_ok=True)
ET.ElementTree(root).write(out,encoding='UTF-8',xml_declaration=True)
manifest=dict(status='DRAFT_NOT_DRIVING_VALIDATED',source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
              output_sha256=hashlib.sha256(out.read_bytes()).hexdigest(),opendrive_id=a.opendrive_id,
              lanelet_id=lanelet_id,regulatory_element_id=reg_id,stop_line_id=stop_id,traffic_light_id=light_id,
              stop_ros=rows[0]['stop_ros'],geographic_fit_max_residual_degrees=residual,
              limitations=['Only one signal annotated','No bulb-center annotations','CARLA geometry; Local projector only'])
out.with_suffix('.manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
print(json.dumps(manifest),flush=True)
