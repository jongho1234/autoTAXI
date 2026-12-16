"""Read-only geometric audit of CARLA stop waypoints against local Lanelet2 polygons."""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

def inside(p, polygon):
    x,y=p
    hit=False
    for a,b in zip(polygon,polygon[1:]+polygon[:1]):
        if (a[1]>y)!=(b[1]>y) and x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:
            hit=not hit
    return hit

def match(map_path, inventory):
    root=ET.parse(map_path).getroot()
    nodes={}
    for node in root.findall('node'):
        tags={t.get('k'):t.get('v') for t in node.findall('tag')}
        nodes[node.get('id')]=(float(tags['local_x']),float(tags['local_y']))
    ways={w.get('id'):[nodes[n.get('ref')] for n in w.findall('nd')] for w in root.findall('way')}
    lanes=[]
    for relation in root.findall('relation'):
        tags={t.get('k'):t.get('v') for t in relation.findall('tag')}
        if tags.get('type')!='lanelet': continue
        bounds={m.get('role'):ways[m.get('ref')] for m in relation.findall('member') if m.get('role') in ('left','right')}
        left,right=bounds['left'],bounds['right']
        start=((left[0][0]+right[0][0])/2,(left[0][1]+right[0][1])/2)
        end=((left[-1][0]+right[-1][0])/2,(left[-1][1]+right[-1][1])/2)
        lanes.append(dict(id=int(relation.get('id')),polygon=left+right[::-1],start=start,end=end))
    matches=[]
    for signal in inventory['signals']:
        for stop in signal['stop_waypoints']:
            p=stop['location']
            yaw=-math.radians(stop['yaw'])
            forward=(math.cos(yaw),math.sin(yaw))
            anchor=(p['x']-forward[0],-p['y']-forward[1])
            candidates=[]
            for lane in lanes:
                delta=(lane['end'][0]-lane['start'][0],lane['end'][1]-lane['start'][1])
                heading=(delta[0]*forward[0]+delta[1]*forward[1])/math.hypot(*delta)
                if inside(anchor,lane['polygon']) and heading>0.95:
                    candidates.append(lane['id'])
            matches.append(dict(opendrive_id=signal['opendrive_id'],actor_id_at_capture=signal['actor_id'],
                                road_id=stop['road_id'],lane_id=stop['lane_id'],
                                stop_ros=dict(x=p['x'],y=-p['y'],z=p['z']),
                                lanelet_candidates=candidates,
                                result='UNIQUE_GEOMETRIC_MATCH' if len(candidates)==1 else 'REVIEW_REQUIRED'))
    return matches

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('map')
    parser.add_argument('inventory')
    args=parser.parse_args()
    print(json.dumps(match(args.map,json.loads(Path(args.inventory).read_text())),indent=2))
