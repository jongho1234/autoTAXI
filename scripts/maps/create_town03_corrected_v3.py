"""Add ONLY the CARLA Road81/-2 longitudinal gap; original nodes stay intact."""
import argparse,hashlib,json,math,xml.etree.ElementTree as ET
from pathlib import Path
V2_SHA='deb678435d74ba6a83031f9ee9833ed45499ee7186a25505fb83a5a7b734c4dd'
BRIDGE=941000003

def build(source,audit_path,output):
    source,audit_path,output=map(Path,(source,audit_path,output))
    if output.resolve()==source.resolve() or output.exists():raise ValueError('new experiment output required')
    if hashlib.sha256(source.read_bytes()).hexdigest()!=V2_SHA:raise ValueError('unaudited input')
    audit=json.loads(audit_path.read_text())
    if audit.get('map_sha256')!=V2_SHA or 'Town03' not in audit.get('map',''):
        raise ValueError('audit map identity mismatch')
    roads=audit['opendrive_roads']
    if not (.46<float(roads['81']['attrs']['length'])<.47):raise ValueError('CARLA gap differs')
    for road,target in [('1431','81'),('81','60')]:
        if ET.fromstring(roads[road]['link']).find('successor').get('elementId')!=target:raise ValueError('road successor mismatch')
    if ET.fromstring(next(l['link'] for l in roads['1431']['lanes'] if l['id']=='-1')).find('successor').get('id')!='-2':raise ValueError('lane successor mismatch')
    lane=next(l for l in roads['81']['lanes'] if l['id']=='-2')
    if lane['type']!='driving' or ET.fromstring(lane['link']).find('successor').get('id')!='-2':raise ValueError('not a driving continuation')
    actual={(s['waypoint']['road'],s['waypoint']['lane']) for s in audit['continuity_samples']}
    if actual!={(81,-2),(60,-2)}:raise ValueError('waypoint continuation changed')
    root=ET.parse(source).getroot();els={x.get('id'):x for x in root};ways={x.get('id'):x for x in root.findall('way')}
    def refs(w):return [n.get('ref')for n in ways[w].findall('nd')]
    pairs=[(refs('11196')[-1],refs('2865')[0]),(refs('11195')[-1],refs('2864')[0])]
    if pairs!=[('11230','2867'),('11229','2866')]:raise ValueError('endpoints changed')
    for wid,pair in zip([941000001,941000002],pairs):
        if str(wid)in els:raise ValueError('ID collision')
        way=ET.SubElement(root,'way',id=str(wid),visible='true',version='1')
        for nid in pair:ET.SubElement(way,'nd',ref=nid)
        # No lane-change permission added. Existing neighbor markings unchanged.
    if str(BRIDGE)in els:raise ValueError('ID collision')
    rel=ET.SubElement(root,'relation',id=str(BRIDGE),visible='true',version='1')
    for wid,role in [(941000001,'left'),(941000002,'right')]:ET.SubElement(rel,'member',type='way',ref=str(wid),role=role)
    for k,v in [('type','lanelet'),('subtype','road'),('speed_limit','60 km/h'),('carla_road_id','81'),('carla_lane_id','-2'),('audit_source','phase9_opendrive_waypoint')]:ET.SubElement(rel,'tag',k=k,v=v)
    ET.indent(root,space='  ');output.parent.mkdir(parents=True,exist_ok=True);ET.ElementTree(root).write(output,encoding='UTF-8',xml_declaration=True)
    return {'source_sha256':V2_SHA,'output_sha256':hashlib.sha256(output.read_bytes()).hexdigest(),'added_ways':[941000001,941000002],'added_lanelet':BRIDGE,'nodes_added':0,'nodes_moved':0,'reused_boundary_nodes':pairs,'physical_road':'CARLA81/-2','direct_following':False,'chain':[11231,BRIDGE,3008]}
if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('source');a.add_argument('audit');a.add_argument('output');args=a.parse_args();print(json.dumps(build(args.source,args.audit,args.output),indent=2))
