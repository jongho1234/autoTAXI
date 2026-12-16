"""Static map audit. No ROS clients, service requests, or simulated motion."""
import csv,json,math,xml.etree.ElementTree as ET
from pathlib import Path
from pull_over.geometry import footprint,contained,clearance,distance,valid_polygon,inside,intersects,edges
ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'results/town03_pull_over_manager'
MAP=ROOT/'results/town03_map_lane_change_fix/corrected_map_v2/lanelet2_map.osm'
def tags(e):return {t.get('k'):t.get('v') for t in e.findall('tag')}
def resample(points,n):
    lengths=[0.]
    for a,b in zip(points,points[1:]):lengths.append(lengths[-1]+math.dist(a,b))
    result=[]
    for i in range(n+1):
        s=lengths[-1]*i/n;j=next((j for j in range(1,len(lengths)) if lengths[j]>=s),len(lengths)-1)
        t=(s-lengths[j-1])/(lengths[j]-lengths[j-1]) if lengths[j]>lengths[j-1] else 0
        result.append(tuple(a+t*(b-a) for a,b in zip(points[j-1],points[j])))
    return result,lengths[-1]
def run():
    root=ET.parse(MAP).getroot();nodes={}
    for e in root.findall('node'):
        t=tags(e)
        if 'local_x' in t:nodes[e.get('id')]=(float(t['local_x']),float(t['local_y']))
    ways={e.get('id'):[nodes[n.get('ref')] for n in e.findall('nd')] for e in root.findall('way')}
    wt={e.get('id'):tags(e) for e in root.findall('way')};rels={e.get('id'):e for e in root.findall('relation')}
    def bounds(e):
        m={x.get('role'):x.get('ref') for x in e.findall('member') if x.get('type')=='way'}
        return m,ways[m['left']],ways[m['right']]
    crosses=[]
    for e in rels.values():
        if tags(e).get('subtype')=='crosswalk':
            _,l,r=bounds(e);crosses.append(l+r[::-1])
    carla_data=json.loads((OUT/'phase2-carla-map.json').read_text())
    if carla_data['map'] != 'Carla/Maps/Town03_Opt':raise ValueError('CARLA map mismatch')
    current=[]
    for p in carla_data['crosswalks']:
        point=tuple(p[:2])
        if current and math.dist(point,current[0])<1e-5:
            if len(current)>=3:crosses.append(current)
            current=[]
        else:current.append(point)
    rows=[]
    for old in csv.DictReader((OUT/'shoulder_candidates.csv').open()):
        if old['static_screen']!='GEOMETRY_SCREEN_ONLY':continue
        e=rels[old['shoulder_lanelet']];m,left,right=bounds(e);poly=left+right[::-1]; valid=valid_polygon(poly)
        l,ll=resample(left,max(2,int(sum(math.dist(a,b) for a,b in zip(left,left[1:]))*2)))
        r,rl=resample(right,len(l)-1);centres=[((a[0]+b[0])/2,(a[1]+b[1])/2) for a,b in zip(l,r)]
        widths=[math.dist(a,b) for a,b in zip(l,r)];i=len(centres)//2;x,y=centres[i];yaw=math.atan2(centres[i+1][1]-centres[i-1][1],centres[i+1][0]-centres[i-1][0])
        body=footprint(x,y,yaw,margin=0);padded=footprint(x,y,yaw)
        good=[]
        for j in range(1,len(centres)-1):
            ang=math.atan2(centres[j+1][1]-centres[j-1][1],centres[j+1][0]-centres[j-1][0]);good.append(contained(footprint(*centres[j],ang),poly,valid))
        best=cur=0
        for ok in good:cur=cur+1 if ok else 0;best=max(best,cur)
        crossdist=min((min(distance(p,a,b) for p in body for a,b in zip(c,c[1:]+c[:1])) for c in crosses),default=None)
        if any(any(inside(p,c) for p in body) or any(inside(p,body) for p in c) or any(intersects(a,b,u,v) for a,b in edges(body) for u,v in edges(c)) for c in crosses):crossdist=0.0
        regs=[tags(rels[v.get('ref')]) for v in e.findall('member') if v.get('role')=='regulatory_element' and v.get('ref') in rels]
        fit=contained(body,poly,valid);marginfit=contained(padded,poly,valid)
        rows.append(dict(candidate_id=old['candidate_id'],lanelet_id=e.get('id'),road_lanelets=old['road_lanelets'],ros_x=x,ros_y=y,carla_x=x,carla_y=-y,yaw=yaw,min_width_sampled_m=min(widths),max_width_sampled_m=max(widths),lanelet_length_m=(ll+rl)/2,valid_goal_run_sampled_m=max(0,best-1)*(ll+rl)/2/(len(l)-1),footprint_fit=fit,margin_015_fit=marginfit,left_clearance_m=clearance(body,left),right_clearance_m=clearance(body,right),crosswalk_distance_m=crossdist,phase1_junction_estimate_m=old['junction_distance_estimate_capped_30m'],approach_distance_m='UNKNOWN',boundary_left=json.dumps(wt[m['left']]),boundary_right=json.dumps(wt[m['right']]),regulations=json.dumps(regs),legal='UNKNOWN',planner='NOT_PROVEN',swept_path='NOT_PROVEN',status='GEOMETRY_VALIDATED' if marginfit and (crossdist is not None and crossdist>=15) else ('UNAVAILABLE' if not marginfit or (crossdist is not None and crossdist<15) else 'UNKNOWN'),reason='NONE_STATIC_ONLY' if marginfit and crossdist is not None and crossdist>=15 else 'FOOTPRINT_OR_CROSSWALK_CONSTRAINT'))
    audit_path=OUT/'phase2-approach.json'
    if audit_path.exists():
        audit=json.loads(audit_path.read_text())
        for row in rows:
            a=audit.get(row['candidate_id'],{})
            row['approach_distance_m']=a.get('straight_approach_lower_bound_capped100_m','UNKNOWN')
            row['heading_error_deg']=a.get('heading_error_deg','UNKNOWN')
            row['junction_estimate_m']=a.get('junction_estimate_m')
            if row['status']=='GEOMETRY_VALIDATED':
                if not a or a.get('junction_estimate_m') is None:
                    row['status']='UNKNOWN';row['reason']='JUNCTION_UNKNOWN'
                elif a['heading_error_deg']>15 or a['junction_estimate_m']<15 or a['straight_approach_lower_bound_capped100_m']<16:
                    row['status']='UNAVAILABLE';row['reason']='APPROACH_DIRECTION_OR_JUNCTION'
    with (OUT/'shoulder_candidates_detailed.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    print(json.dumps({'total':len(rows),'footprint':sum(r['footprint_fit'] for r in rows),'margin':sum(r['margin_015_fit'] for r in rows),'static_geometry':sum(r['status']=='GEOMETRY_VALIDATED' for r in rows)}))
if __name__=='__main__':run()
