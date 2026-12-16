"""Correlate a Native ADAPI Goal projection to its original request.

No Goal/Route modifications. For a selected shoulder, unchanged XY/rotation,
existing full-body containment, request surface identity, adjacent terminal
road and its exact Native fine-centerline Z projection are all required.
Legacy callers retain their existing surface/association checks. No Drive is
issued or authorized by this module.
"""
import hashlib,math
from pathlib import Path
from functools import lru_cache
from types import SimpleNamespace as NS


def pose_object(value):return NS(**{k:NS(**v)for k,v in value.items()})


@lru_cache(maxsize=2)
def map_for_identity(map_path,digest):
    from passenger.native_geometry import passenger_road_graph
    graph=passenger_road_graph(map_path)
    if graph.map_sha256!=digest:raise ValueError('CURRENT_LOCAL_MAP_REQUIRED')
    return graph.lanelet_map


@lru_cache(maxsize=2)
def shoulder_sites_for_identity(map_path,digest):
    from passenger.sites import ShoulderBoardingSites
    sites=ShoulderBoardingSites(map_path)
    if sites.shoulders.sha256!=digest:raise ValueError('CURRENT_LOCAL_MAP_REQUIRED')
    return sites


def native_height_identity(request,actual,terminal_ids,map_path,digest,*,map_provider=map_for_identity,allow_goal_modification=False,selected_goal_lanelet=None):
    from preemptive_lane_change import select_goal_lanelet_by_pose
    from lanelet2 import traffic_rules
    p=pose_object(request);q=actual
    values=[getattr(a,k)for a in(p.position,q.position,p.orientation,q.orientation)for k in(vars(a) if hasattr(a,'__dict__') else('x','y','z','w')if hasattr(a,'w')else('x','y','z'))]
    if not all(math.isfinite(float(v))for v in values):return False
    def yaw(o):return math.atan2(2*(o.w*o.z+o.x*o.y),1-2*(o.y*o.y+o.z*o.z))
    qa=[getattr(p.orientation,k)for k in ('x','y','z','w')];qb=[getattr(q.orientation,k)for k in ('x','y','z','w')]
    na=math.sqrt(sum(v*v for v in qa));nb=math.sqrt(sum(v*v for v in qb))
    if na==0 or nb==0:return False
    # Native height projection also runs when XY/yaw modification is disabled.
    model = None
    selected = None
    if selected_goal_lanelet is not None:
        model = map_provider(str(map_path), digest)
        try:
            selected = model.laneletLayer[int(selected_goal_lanelet)]
        except (KeyError, RuntimeError):
            return False
    selected_shoulder = (selected is not None and 'subtype' in selected.attributes
                         and selected.attributes['subtype'] == 'road_shoulder')
    if selected_shoulder or (allow_goal_modification and selected is not None):
        # A shoulder Route terminates on its adjacent road. Native refines Z
        # using THAT terminal road's fine centerline, not the shoulder surface.
        # Bind this exception to the selected shoulder captured before send.
        if math.hypot(p.position.x-q.position.x,p.position.y-q.position.y)>1e-9:return False
        if abs((yaw(p.orientation)-yaw(q.orientation)+math.pi)%(2*math.pi)-math.pi)>1e-9:return False
        if abs(sum(a*b for a,b in zip(qa,qb))/(na*nb))<1-1e-12:return False
        if hashlib.sha256(Path(map_path).read_bytes()).hexdigest()!=digest:return False
        sites=shoulder_sites_for_identity(str(map_path),digest)
        lid=str(int(selected_goal_lanelet))
        row=sites.shoulders.rows.get(lid)
        if row is None:return False
        a=(p.position.x,p.position.y,yaw(p.orientation))
        b=(q.position.x,q.position.y,yaw(q.orientation))
        # Existing OSM + Native full padded-body checks, on the selected lane.
        if lid not in set(sites._containing(a)) & set(sites._containing(b)):return False
        if len(terminal_ids)!=1:return False
        terminal=next(iter(terminal_ids))
        if terminal not in {int(v)for v in row['adjacent_roads']}:return False
        from autoware_lanelet2_extension_python.utility import utilities
        from lanelet2 import core,geometry
        shoulder=selected
        if ('subtype' not in shoulder.attributes or shoulder.attributes['subtype']!='road_shoulder'):return False
        point=core.BasicPoint3d(p.position.x,p.position.y,p.position.z)
        shoulder_line=utilities.generateFineCenterline(shoulder)
        # Keep the existing request-to-surface criterion: a different floor
        # cannot be legitimized by projecting its height onto the same XY.
        # On a 15-22 % grade the 2D and 3D projections of one point already differ
        # by 0.13 m, which rejected every shoulder goal there. Floors are metres apart.
        if abs(p.position.z-geometry.project(shoulder_line,point).z)>.30:return False
        road=model.laneletLayer[terminal]
        if ('subtype' not in road.attributes or road.attributes['subtype']!='road'):return False
        from pull_over.native_path_consistency import shoulder_route_goal_evidence
        try:shoulder_route_goal_evidence(a,b,selected_shoulder=row['polygon'])
        except ValueError:return False
        fine=utilities.generateFineCenterline(road)
        expected=geometry.project(fine,point)
        return abs(q.position.z-expected.z)<=1e-9
    if allow_goal_modification:
        # Reuse the existing Pull Over association and complete padded-body
        # checks, only for explicitly modifiable shoulder requests.
        if abs(p.position.z-q.position.z)>.10:return False
        if abs((yaw(p.orientation)-yaw(q.orientation)+math.pi)%(2*math.pi)-math.pi)>.001:return False
        if hashlib.sha256(Path(map_path).read_bytes()).hexdigest()!=digest:return False
        sites=shoulder_sites_for_identity(str(map_path),digest)
        a=(p.position.x,p.position.y,yaw(p.orientation));b=(q.position.x,q.position.y,yaw(q.orientation))
        common=set(sites._containing(a)) & set(sites._containing(b))
        from pull_over.native_path_consistency import shoulder_route_goal_evidence
        for lid in common:
            row=sites.shoulders.rows[lid]
            if not terminal_ids & ({int(lid)}|{int(v)for v in row['adjacent_roads']}):continue
            try:shoulder_route_goal_evidence(a,b,selected_shoulder=row['polygon'])
            except ValueError:continue
            return True
        return False
    if math.hypot(p.position.x-q.position.x,p.position.y-q.position.y)>1e-9:return False
    if abs((yaw(p.orientation)-yaw(q.orientation)+math.pi)%(2*math.pi)-math.pi)>1e-9:return False
    if abs(sum(a*b for a,b in zip(qa,qb))/(na*nb))<1-1e-12:return False
    if abs(p.position.z-q.position.z)>.10:return False
    path=Path(map_path)
    if hashlib.sha256(path.read_bytes()).hexdigest()!=digest:return False
    model=map_provider(str(path),digest);rules=traffic_rules.create(traffic_rules.Locations.Germany,traffic_rules.Participants.Vehicle)
    a=select_goal_lanelet_by_pose(model,rules,p,same_surface_tolerance_m=.10)
    b=select_goal_lanelet_by_pose(model,rules,q,same_surface_tolerance_m=.10)
    if a.get('status')!='SELECTED'or b.get('status')!='SELECTED'or a['selected_lanelet_id']!=b['selected_lanelet_id']or b['selected_lanelet_id']not in terminal_ids:return False
    # DefaultPlanner::refine_goal_height uses a fine centerline and a 3D
    # projection of the REQUESTED point. A 2D centerline-distance heuristic
    # can worsen slightly even for this exact Native result on sloped roads.
    from autoware_lanelet2_extension_python.utility import utilities
    from lanelet2 import core,geometry
    fine=utilities.generateFineCenterline(model.laneletLayer[b['selected_lanelet_id']])
    expected=geometry.project(fine,core.BasicPoint3d(p.position.x,p.position.y,p.position.z))
    return abs(q.position.z-expected.z)<=1e-9
