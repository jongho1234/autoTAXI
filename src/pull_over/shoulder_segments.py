"""Map-derived shoulder inventory and rear-axle goals; no ROS/Drive authority.

Geometry evidence is not route, planner, obstacle, or legal approval. Connected
same-direction boundaries define physical segments, not historical candidate IDs.
"""
import hashlib
import json
import math
import os
import pickle
import tempfile
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

from .detailed_audit import tags, resample
from .geometry import contained, footprint, valid_polygon, clearance, inside


def message_pose(p):
    x,y,yaw,z=p
    return {'position':{'x':x,'y':y,'z':z},
            'orientation':{'x':0.,'y':0.,'z':math.sin(yaw/2),'w':math.cos(yaw/2)}}


def joined_following_polygon(boundary_pairs):
    """Exact outer boundary of an already legally checked FOLLOWING chain.

    No buffering, gap filling, lateral neighbours or extrapolation. Callers
    must establish traffic-rule connectivity separately before using this.
    """
    left, right = [], []
    for l, r in boundary_pairs:
        if not l or not r:
            raise ValueError('EMPTY_APPROACH_BOUNDARY')
        if left and (tuple(left[-1]) != tuple(l[0]) or tuple(right[-1]) != tuple(r[0])):
            raise ValueError('APPROACH_BOUNDARY_NOT_IDENTICAL')
        left.extend(l[1:] if left else l)
        right.extend(r[1:] if right else r)
    polygon = [p[:2] for p in left] + [p[:2] for p in reversed(right)]
    if not valid_polygon(polygon):
        raise ValueError('APPROACH_UNION_NOT_SIMPLE')
    return polygon


class ShoulderMap:
    CACHE_SCHEMA = 2

    def __init__(self, path):
        self.path=Path(path);self.sha256=hashlib.sha256(self.path.read_bytes()).hexdigest()
        vehicle=Path(__file__).resolve().parents[2]/'config/vehicles/ford_crown/vehicle_info.param.yaml'
        self.vehicle_sha256=hashlib.sha256(vehicle.read_bytes()).hexdigest()
        if self.vehicle_sha256!='127157d232d3aef87d75a404eeb406e1d9f6ae6ebbe1d40fa6e1b3397b89c78f':
            raise ValueError('VEHICLE_CHANGED_REVALIDATE_FOOTPRINT_MODEL')
        root=ET.parse(path).getroot()
        self.nodes={n.get('id'):(float(tags(n)['local_x']),float(tags(n)['local_y']),float(tags(n).get('ele',0))) for n in root.findall('node')}
        self.ways={w.get('id'):[self.nodes[n.get('ref')]for n in w.findall('nd')]for w in root.findall('way')}
        self.rels={r.get('id'):r for r in root.findall('relation')}
        self.bounds={k:{m.get('role'):m.get('ref')for m in r.findall('member')if m.get('role')in('left','right')}for k,r in self.rels.items()if tags(r).get('type')=='lanelet'}
        self.road_lanelets = frozenset(
            lanelet_id for lanelet_id in self.bounds
            if tags(self.rels[lanelet_id]).get('subtype') == 'road'
        )
        self.rows={}
        for lid,b in self.bounds.items():
            t=tags(self.rels[lid])
            if t.get('subtype')!='road_shoulder':continue
            left,right=self.ways[b['left']],self.ways[b['right']]
            ll=sum(math.dist(a[:2],c[:2])for a,c in zip(left,left[1:]));rr=sum(math.dist(a[:2],c[:2])for a,c in zip(right,right[1:]))
            ls,_=resample(left,max(2,math.ceil(max(ll,rr))));rs,_=resample(right,len(ls)-1)
            centre=[tuple((a[i]+c[i])/2 for i in range(3))for a,c in zip(ls,rs)]
            poly=[p[:2]for p in left]+[p[:2]for p in reversed(right)]
            adjacent=[k for k,v in self.bounds.items()if k!=lid and tags(self.rels[k]).get('subtype')=='road' and v.get('right')==b['left']]
            valid=valid_polygon(poly);good=[]
            for j in range(1,len(centre)-1):
                p=centre[j];yaw=math.atan2(centre[j+1][1]-centre[j-1][1],centre[j+1][0]-centre[j-1][0])
                if valid and contained(footprint(*p[:2],yaw),poly,True):good.append(j)
            self.rows[lid]={'candidate_id':'SH-'+lid,'lanelet_id':lid,'carla_road':int(t['carla_road_id']),'carla_lane':int(t['carla_lane_id']),
                'length_m':(ll+rr)/2,'min_width_m':min(math.dist(a[:2],c[:2])for a,c in zip(ls,rs)),
                'adjacent_roads':adjacent,'start':centre[0],'end':centre[-1],'centre':centre,'polygon':poly,
                'geometry_valid':bool(good),'valid_indices':good,'polygon_valid':valid,'legal_permission':'UNKNOWN',
                'regulatory_elements':[m.get('ref')for m in self.rels[lid].findall('member')if m.get('role')=='regulatory_element']}
        # Join only aligned full boundary endpoints, never nearest centrelines.
        parent={k:k for k in self.rows}
        def find(k):
            while parent[k]!=k:k=parent[k]
            return k
        self.connections=[]
        for a,ra in self.rows.items():
            for b,rb in self.rows.items():
                if a==b:continue
                ba,bb=self.bounds[a],self.bounds[b]
                if all(math.dist(self.ways[ba[s]][-1],self.ways[bb[s]][0])<.05 for s in ('left','right')):
                    av=(ra['end'][0]-ra['centre'][-2][0],ra['end'][1]-ra['centre'][-2][1]);bv=(rb['centre'][1][0]-rb['start'][0],rb['centre'][1][1]-rb['start'][1])
                    if av[0]*bv[0]+av[1]*bv[1]>0:
                        parent[find(b)]=find(a);self.connections.append((a,b))
        groups={}
        for k in self.rows:groups.setdefault(find(k),[]).append(k)
        self.segments={ 'SEG-'+min(v,key=int):sorted(v,key=int)for v in groups.values()}
        for sid,lids in self.segments.items():
            for lid in lids:self.rows[lid]['segment_id']=sid

    def location(self,candidate):
        r=self.rows[candidate.removeprefix('SH-')]
        if len(r['adjacent_roads'])!=1:raise ValueError('NO_UNIQUE_SAME_DIRECTION_ADJACENT_ROAD')
        return (int(r['adjacent_roads'][0]),int(r['lanelet_id']),r['carla_road'],r['carla_lane'],r['min_width_m'],r['length_m'])

    @staticmethod
    def centerline_stop_pose(a, b, left_a, left_b, fraction, toward_road_deg):
        """Place a rear-axle goal on the map centreline and face the adjacent road."""
        x, y, z = (a[k] + (b[k] - a[k]) * fraction for k in range(3))
        edge_x, edge_y = (left_a[k] + fraction * (left_b[k] - left_a[k]) for k in range(2))
        dx, dy = b[0] - a[0], b[1] - a[1]
        side = dx * (edge_y - y) - dy * (edge_x - x)
        heading = math.atan2(dy, dx) + math.copysign(math.radians(toward_road_deg), side)
        return x, y, heading, z

    def passenger_centerline_options(self, lanelet_id, target, limit, spacing):
        """Search bounded existing shoulder geometry near C/D, without Ego offsets."""
        row = self.rows[lanelet_id]
        self.location(row['candidate_id'])
        if not row['polygon_valid']:
            return []
        centre = row['centre']
        left, _ = resample(self.ways[self.bounds[lanelet_id]['left']], len(centre) - 1)
        options = []
        for i in range(len(centre) - 1):
            a, b = centre[i:i + 2]
            dx, dy = b[0] - a[0], b[1] - a[1]
            length_sq = dx*dx + dy*dy
            if length_sq <= 1e-12:
                continue
            fraction = max(0., min(1., ((target[0]-a[0])*dx + (target[1]-a[1])*dy) / length_sq))
            pose = self.centerline_stop_pose(a, b, left[i], left[i+1], fraction, 0)
            if inside(pose[:2], row['polygon']):
                options.append((math.dist(pose[:2], target[:2]), pose))
        goals = []
        for _, pose in sorted(options):
            if any(math.dist(pose[:2], previous[:2]) < spacing for previous in goals):
                continue
            goals.append(pose)
            if len(goals) == limit:
                break
        return [{'goal_pose': message_pose(pose)} for pose in goals]

    def weather_centerline_goals(self, current_pose, direction, max_distance_m):
        """Sample fixed arc-length offsets from the stopped Ego's projection."""
        from .automatic_selection import project
        from .directional_shoulder_geometry import assess_shoulder_goal

        nearest = None
        selected = []
        for row in self.rows.values():
            if not row['polygon_valid'] or not row['adjacent_roads']:
                continue
            centres = row['centre']
            # Identify the shoulder using the existing local direction filter.
            # Farther stations follow that same shoulder even around a bend.
            first_distance = None
            for a, b in zip(centres, centres[1:]):
                if math.dist(a[:2], b[:2]) <= 1e-9:
                    continue
                goal = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2,
                        math.atan2(b[1] - a[1], b[0] - a[0]))
                distance = math.dist(goal[:2], current_pose[:2])
                if distance > max_distance_m:
                    continue
                directional = assess_shoulder_goal(current_pose, goal, direction)
                if directional['eligible'] and directional['right_lateral_m'] >= 0:
                    first_distance = distance
                    break
            if first_distance is None:
                continue

            projection, _ = project(centres, current_pose)
            # The adjacent road shares this shoulder's left boundary.
            # Interpolate the matching boundary point at each goal station.
            shared = self.ways[self.bounds[row['lanelet_id']]['left']]
            road_edge, _ = resample(shared, len(centres) - 1)
            goals = []
            targets = iter(projection[1] + offset for offset in range(20, 41, 5))
            target = next(targets)
            station = 0.
            for i, (a, b) in enumerate(zip(centres, centres[1:])):
                length = math.dist(a[:2], b[:2])
                if length <= 1e-9:
                    continue
                while target is not None and target <= station + length:
                    ratio = (target - station) / length
                    x, y, z = (a[i] + (b[i] - a[i]) * ratio for i in range(3))
                    distance = math.dist((x, y), current_pose[:2])
                    if distance <= max_distance_m:
                        pose = self.centerline_stop_pose(a, b, road_edge[i], road_edge[i+1], ratio, 5)
                        goals.append((pose, distance))
                    target = next(targets, None)
                if target is None:
                    break
                station += length
            if not goals:
                continue
            rank = (first_distance, row['candidate_id'])
            if nearest is None or rank < nearest:
                nearest = rank
                selected = [(f"{row['candidate_id']}__goal{i}",
                             dict(candidate_id=row['candidate_id'], goal_pose=message_pose(goal)),
                             distance) for i, (goal, distance) in enumerate(goals)]
        return selected

    def shoulder_before(self, lanelet_id):
        """Continuous shoulder length joined before this lanelet, in metres."""
        total, lid, seen = 0., lanelet_id, {lanelet_id}
        while total <= 50.:
            lid = next((a for a, b in self.connections if b == lid and a not in seen), None)
            if lid is None:
                break
            seen.add(lid)
            total += self.rows[lid]['length_m']
        return total

    def at_station(self, lanelet_id, station):
        """Centreline point this many metres into a shoulder, None beyond its end."""
        line = self.rows[str(lanelet_id)]['centre']
        for a, b in zip(line, line[1:]):
            length = math.dist(a[:2], b[:2])
            if length > 1e-9 and station <= length:
                return tuple(a[i]+(b[i]-a[i])*max(0., station)/length for i in range(3))
            station -= length
        return None

    def along(self, lanelet_id, point):
        """(offset from the shoulder centreline, distance along it) of a point, in metres."""
        best, station = (math.inf, 0.), 0.
        line = self.rows[str(lanelet_id)]['centre']
        for a, b in zip(line, line[1:]):
            dx, dy = b[0]-a[0], b[1]-a[1]
            length = math.hypot(dx, dy)
            if length <= 1e-9:
                continue
            t = max(0., min(1., ((point[0]-a[0])*dx+(point[1]-a[1])*dy)/length**2))
            best = min(best, (math.dist((a[0]+t*dx, a[1]+t*dy), point[:2]), station+t*length))
            station += length
        return best

    def room_ahead(self, lanelet_id, point):
        """Length of this shoulder left in front of a stop, in metres."""
        line = self.rows[str(lanelet_id)]['centre']
        near = min(range(len(line)), key=lambda i: math.dist(line[i][:2], point[:2]))
        return sum(math.dist(a[:2], b[:2]) for a, b in zip(line[near:], line[near+1:]))

    def curve_radius(self, lanelet_id, point, reach_m=10.):
        """Radius of the shoulder centreline around a stop, infinity when straight."""
        line = self.rows[str(lanelet_id)]['centre']
        near = min(range(len(line)), key=lambda i: math.dist(line[i][:2], point[:2]))
        first, last, length = near, near, 0.
        while first > 0 and math.dist(line[first][:2], line[near][:2]) < reach_m:
            first -= 1
        while last < len(line)-1 and math.dist(line[last][:2], line[near][:2]) < reach_m:
            last += 1
        if last-first < 2:
            return math.inf
        heading = [math.atan2(b[1]-a[1], b[0]-a[0]) for a, b in zip(line[first:last], line[first+1:last+1])]
        turn = abs((heading[-1]-heading[0]+math.pi) % (2*math.pi)-math.pi)
        length = sum(math.dist(a[:2], b[:2]) for a, b in zip(line[first:last], line[first+1:last+1]))
        return length/turn if turn > 1e-3 else math.inf

    def weather_route_goals(self, current_pose, route_sections, *, min_ahead_m=20., max_ahead_m=100., limit=5):
        """Shoulder goals beside the lanes of the active Route, nearest first.

        weather_centerline_goals() only follows the one shoulder next to the Ego.
        Where that shoulder ends (or has a gap) this continues along the Route to
        the next one. Stations are measured along the Route, so bends are fine.
        route_sections: [[lanelet ids side by side], ...] in driving order.
        """
        def centre_of(lid):
            left, right = (self.ways[self.bounds[lid][side]] for side in ('left', 'right'))
            count = max(2, math.ceil(sum(math.dist(a[:2], b[:2]) for a, b in zip(left, left[1:]))))
            return [tuple((a[i]+b[i])/2 for i in range(3))
                    for a, b in zip(resample(left, count)[0], resample(right, count)[0])]
        def station_of(line, point):
            best = (math.inf, 0., 0.)
            station = 0.
            for a, b in zip(line, line[1:]):
                dx, dy = b[0]-a[0], b[1]-a[1]
                length = math.hypot(dx, dy)
                if length <= 1e-9:
                    continue
                t = max(0., min(1., ((point[0]-a[0])*dx+(point[1]-a[1])*dy)/length**2))
                gap = math.dist((a[0]+t*dx, a[1]+t*dy), point[:2])
                if gap < best[0]:
                    best = (gap, station+t*length, math.atan2(dy, dx))
                station += length
            return best, station
        sections = [[str(lid) for lid in ids if str(lid) in self.bounds] for ids in route_sections]
        lines = [{lid: centre_of(lid) for lid in ids} for ids in sections]
        here = None
        for index, row in enumerate(lines):
            for lid, line in row.items():
                (gap, station, yaw), _ = station_of(line, current_pose)
                turn = abs((yaw-current_pose[2]+math.pi) % (2*math.pi)-math.pi)
                if gap <= 3. and turn <= math.pi/3 and (here is None or gap < here[0]):
                    here = (gap, index, station)
        if here is None:
            return []
        goals = []
        offset = -here[2]
        for ids, row in zip(sections[here[1]:], lines[here[1]:]):
            if not ids or offset > max_ahead_m:
                break
            for lid in ids:
                for shoulder in self.rows.values():
                    if (lid not in shoulder['adjacent_roads'] or not shoulder['polygon_valid']
                            # Short links between roads bend; the car cannot pull out of them again.
                            or shoulder['length_m'] < 20.):
                        continue
                    centres = shoulder['centre']
                    road_edge, _ = resample(self.ways[self.bounds[shoulder['lanelet_id']]['left']], len(centres)-1)
                    before = self.shoulder_before(shoulder['lanelet_id'])
                    spans = [math.dist(a[:2], b[:2]) for a, b in zip(centres, centres[1:])]
                    last = -math.inf
                    for i, (a, b) in enumerate(zip(centres, centres[1:])):
                        if spans[i] <= 1e-9:
                            continue
                        # Room to slide in behind the goal and for the front overhang ahead.
                        # The caller ranks stops by the room left to pull out again.
                        # The body must not straddle two shoulder lanelets.
                        if before+sum(spans[:i]) < 15. or sum(spans[:i]) < 2. or sum(spans[i:]) < 6.:
                            continue
                        ahead = offset+station_of(row[lid], a)[0][1]
                        if not min_ahead_m <= ahead <= max_ahead_m or ahead-last < 5.:
                            continue
                        pose = self.centerline_stop_pose(a, b, road_edge[i], road_edge[i+1], 0., 5)
                        if not contained(footprint(*pose[:3]), shoulder['polygon'], True):
                            continue
                        last = ahead
                        goals.append((ahead, shoulder['candidate_id'], pose))
            offset += sum(math.dist(a[:2], b[:2]) for a, b in zip(row[ids[0]], row[ids[0]][1:]))
        goals.sort(key=lambda item: item[0])
        return [(f'{candidate}__route{i}', dict(candidate_id=candidate, goal_pose=message_pose(pose)), ahead)
                for i, (ahead, candidate, pose) in enumerate(goals[:limit])]

    def goal(self,candidate,current_pose=None,approach_m=20.,*,goal_fraction=.5):
        """Choose full padded body inside polygon, leaving forward SHIFT distance.

        Current pose is projected onto the adjacent road. A goal behind it is
        rejected. This is a request preparation API, never a saved path replay.
        """
        if not 0<goal_fraction<1 or approach_m<=0:
            raise ValueError('INVALID_GOAL_SEARCH_REQUEST')
        # Geometry/approach tests do not depend on the ranking fraction. Reuse
        # their results while sampling another station on this immutable map.
        # The key still includes the actual current pose and approach distance.
        cache=getattr(self, '_goal_choices_cache', {})
        key=(candidate, tuple(current_pose) if current_pose is not None else None, approach_m)
        if key not in cache:
            r=self.rows[candidate.removeprefix('SH-')];road,*_=self.location(candidate)
            rb=self.bounds[str(road)];left,right=self.ways[rb['left']],self.ways[rb['right']]
            ls,_=resample(left,len(r['centre'])-1);rs,_=resample(right,len(r['centre'])-1)
            rc=[tuple((a[i]+b[i])/2 for i in range(3))for a,b in zip(ls,rs)]
            roadpoly=[p[:2]for p in left]+[p[:2]for p in reversed(right)]
            stations=[0.]
            for a,b in zip(rc,rc[1:]):stations.append(stations[-1]+math.dist(a[:2],b[:2]))
            choices=[]
            if current_pose is not None:
                start_index=min(range(len(rc)),key=lambda i:math.dist(rc[i][:2],current_pose[:2]))
                if math.dist(rc[start_index][:2],current_pose[:2])>2.:raise ValueError('CURRENT_POSE_NOT_ON_ADJACENT_ROAD')
            start=None
            if current_pose is not None:
                syaw=math.atan2(rc[min(start_index+1,len(rc)-1)][1]-rc[max(start_index-1,0)][1],rc[min(start_index+1,len(rc)-1)][0]-rc[max(start_index-1,0)][0])
                start=tuple(current_pose[:3])+(rc[start_index][2],)
                if (abs((start[2]-syaw+math.pi)%(2*math.pi)-math.pi)>.2 or
                        not contained(footprint(*start[:3]),roadpoly)):
                    start=None
            for j in r['valid_indices']:
                if current_pose is None:
                    eligible=[i for i in range(1,j)if stations[j]-stations[i]>=approach_m]
                    if not eligible:continue
                    i=max(eligible)
                else:i=start_index
                if stations[j]-stations[i]<approach_m:continue
                if current_pose is not None:
                    if start is None:continue
                else:
                    syaw=math.atan2(rc[min(i+1,len(rc)-1)][1]-rc[max(i-1,0)][1],rc[min(i+1,len(rc)-1)][0]-rc[max(i-1,0)][0])
                    start=(*rc[i][:2],syaw,rc[i][2])
                    if not contained(footprint(*start[:3]),roadpoly):continue
                c=r['centre'];gyaw=math.atan2(c[j+1][1]-c[j-1][1],c[j+1][0]-c[j-1][0]);goal=(*c[j][:2],gyaw,c[j][2])
                choices.append((stations[j],start,goal,stations[j]-stations[i]))
            if not choices:raise ValueError('NO_PADDED_GOAL_WITH_FORWARD_APPROACH')
            cache[key]=(choices,stations[-1])
            if len(cache)>16:cache.pop(next(iter(cache)))
            self._goal_choices_cache=cache
        choices,total=cache[key]
        _,start,goal,d=min((abs(station-total*goal_fraction),start,goal,d)
                         for station,start,goal,d in choices)
        r=self.rows[candidate.removeprefix('SH-')];road,*_=self.location(candidate)
        return {'candidate_id':candidate,'segment_id':r['segment_id'],'road_lanelet':road,'map_sha256':self.sha256,'vehicle_sha256':self.vehicle_sha256,
                'start_pose':message_pose(start),'goal_pose':message_pose(goal),'allow_modification':True,
                'approach_m':d,'geometry_margin_m':.15,'status':'SHOULDER_GEOMETRY_VALID',
                'route_status':'NOT_TESTED','planner_status':'NOT_TESTED','legal_permission':'UNKNOWN'}

    def goal_options(self,candidate,current_pose=None,approach_m=20.,*,longitudinal_spacing_m=None):
        """Alternate longitudinal anchors when native planning rejects a goal.

        No lateral safety setting changes. Every alternative still requires a
        fresh Route, selected Planner output and scene check. The old midpoint
        choice stays first; duplicate poses in a short segment are suppressed.
        """
        options=[]
        fractions=[.5,.7,.85,.3,.15]
        if longitudinal_spacing_m is not None:
            if not math.isfinite(longitudinal_spacing_m) or longitudinal_spacing_m<2.:
                raise ValueError('INVALID_LONGITUDINAL_SEARCH_SPACING')
            # Optional refinement after coarse anchors fail. Derive stations
            # from this Lanelet, not special IDs or hand-written parking poses.
            # Every station still passes goal()'s padded-body and approach tests.
            length=self.rows[candidate.removeprefix('SH-')]['length_m']
            count=min(64,max(2,math.ceil(length/longitudinal_spacing_m)))
            fractions.extend(sorted((i/count for i in range(1,count)),key=lambda f:abs(f-.5)))
        for fraction in fractions:
            try:
                proposal=self.goal(candidate,current_pose,approach_m,goal_fraction=fraction)
            except ValueError:
                continue
            p=proposal['goal_pose']['position']
            if any(math.hypot(p['x']-q['goal_pose']['position']['x'],
                              p['y']-q['goal_pose']['position']['y'])<2 for q in options):
                continue
            proposal['goal_fraction']=fraction
            proposal['execution_authorized']=False
            options.append(proposal)
        return options

    def placement_options(self, candidate, limit=8, *, minimum_spacing_m=2., goal_fraction=None):
        """Fallback geometry requests for curved/short shoulders.

        A centreline-tangent placement can fail even when a slightly different
        body orientation fits. These requests certify neither approach nor
        path. The caller must supply the current Ego pose and validate native
        Route/Planner output, including its modified endpoint, before use.
        """
        if not 1 <= limit <= 16:
            raise ValueError('INVALID_PLACEMENT_LIMIT')
        if not math.isfinite(minimum_spacing_m) or not .25 <= minimum_spacing_m <= 10:
            raise ValueError('INVALID_PLACEMENT_SPACING')
        if goal_fraction is not None and not 0 < goal_fraction < 1:
            raise ValueError('INVALID_PLACEMENT_FRACTION')
        row=self.rows[candidate.removeprefix('SH-')]
        road,*_=self.location(candidate)
        polygon=row['polygon']
        if not valid_polygon(polygon):
            return []
        options=[]
        segments=list(zip(row['centre'],row['centre'][1:]))
        if goal_fraction is not None:
            lengths=[math.dist(a[:2],b[:2]) for a,b in segments]
            station=0.;ordered=[];target=sum(lengths)*goal_fraction
            for pair,length in zip(segments,lengths):
                ordered.append((abs(station+length/2-target),pair));station+=length
            segments=[pair for _,pair in sorted(ordered)]
        for a,b in segments:
            dx,dy=b[0]-a[0],b[1]-a[1];length=math.hypot(dx,dy)
            if length<1e-8:continue
            yaw=math.atan2(dy,dx);count=max(2,math.ceil(length/.25))
            for i in range(count):
                t=(i+.5)/count;x=a[0]+t*dx;y=a[1]+t*dy;z=a[2]+t*(b[2]-a[2])
                if any(math.hypot(x-p['goal_pose']['position']['x'],y-p['goal_pose']['position']['y'])<minimum_spacing_m for p in options):continue
                found=None
                for lateral in (0.,-.2,.2,-.4,.4):
                    px=x-math.sin(yaw)*lateral;py=y+math.cos(yaw)*lateral
                    for angle in (0.,-5.,5.,-10.,10.):
                        pose=(px,py,yaw+math.radians(angle),z)
                        if contained(footprint(*pose[:3]),polygon,True):found=pose;break
                    if found:break
                if found:
                    options.append(dict(candidate_id=candidate,segment_id=row['segment_id'],road_lanelet=road,
                        map_sha256=self.sha256,vehicle_sha256=self.vehicle_sha256,goal_pose=message_pose(found),
                        allow_modification=True,geometry_margin_m=.15,status='SHOULDER_GEOMETRY_VALID',
                        route_status='NOT_TESTED',planner_status='NOT_TESTED',legal_permission='UNKNOWN',
                        execution_authorized=False,approach_status='NOT_TESTED',goal_source='geometry_placement_search'))
                    if len(options)>=limit:return options
        return options

    def with_predecessor_approach(self,fixture,distance_m=30.,max_lanes=8,predecessor_choices=()):
        """Prepare a longer approach using installed legal FOLLOWING relations.

        Ambiguous predecessors require an explicit branch, checked against the
        native graph; no connection is added. This is a stationary test-start
        proposal, not permission to move/reposition an operating vehicle.
        Native Mission Planner must independently accept the resulting Route.
        """
        from dynamic_routing.lanelet_graph import LaneletGraph
        if fixture.get('map_sha256')!=self.sha256 or fixture.get('vehicle_sha256')!=self.vehicle_sha256:
            raise ValueError('APPROACH_CONTEXT_MISMATCH')
        if distance_m<=0 or not 1<=max_lanes<=8:
            raise ValueError('INVALID_APPROACH_LENGTH')
        if not hasattr(self, '_approach_graph'):
            self._approach_graph=LaneletGraph(str(self.path))
        graph=self._approach_graph
        road=fixture['road_lanelet'];line=graph.lines[road]
        goal=fixture['goal_pose']['position'];nearest=None;station=0.
        for a,b in zip(line,line[1:]):
            length=math.dist(a[:2],b[:2])
            if length<=1e-9:continue
            t=max(0.,min(1.,((goal['x']-a[0])*(b[0]-a[0])+(goal['y']-a[1])*(b[1]-a[1]))/length**2))
            error=math.hypot(goal['x']-a[0]-t*(b[0]-a[0]),goal['y']-a[1]-t*(b[1]-a[1]))
            if nearest is None or error<nearest[0]:nearest=(error,station+t*length)
            station+=length
        if nearest is None:raise ValueError('EMPTY_ROAD_GEOMETRY')
        target_station=nearest[1]-distance_m;chain=[road]
        while target_station<0:
            previous=[p for p in graph.routing.previous(graph.lanelets[road]) if p.id in graph.lanelets]
            if len(chain)-1<len(predecessor_choices):
                pred=int(predecessor_choices[len(chain)-1])
                if pred not in {p.id for p in previous}:raise ValueError('PREDECESSOR_NOT_LEGAL_FOLLOWING')
            elif len(previous)==1:pred=previous[0].id
            else:raise ValueError('NO_UNIQUE_LEGAL_PREDECESSOR')
            if pred in chain or len(chain)>=max_lanes:raise ValueError('APPROACH_CHAIN_LIMIT')
            # IDs and 3D endpoints must agree, in addition to traffic rules.
            old,new=self.bounds[str(road)],self.bounds[str(pred)]
            if any(math.dist(self.ways[new[s]][-1],self.ways[old[s]][0])>.05 for s in ('left','right')):
                raise ValueError('PREDECESSOR_BOUNDARY_DISCONTINUITY')
            chain.insert(0,pred);road=pred;line=graph.lines[road]
            target_station+=sum(math.dist(a[:2],b[:2])for a,b in zip(line,line[1:]))
        station=0.;start=None
        for a,b in zip(line,line[1:]):
            length=math.dist(a[:2],b[:2])
            if length>1e-9 and station+length>=target_station:
                t=(target_station-station)/length
                start=(a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1]),math.atan2(b[1]-a[1],b[0]-a[0]),a[2]+t*(b[2]-a[2]))
                break
            station+=length
        b=self.bounds[str(road)]
        polygon=[p[:2]for p in self.ways[b['left']]]+[p[:2]for p in reversed(self.ways[b['right']])]
        if start is not None and not contained(footprint(*start[:3]),polygon) and len(chain)>1:
            # The body may straddle a real longitudinal seam. Only the
            # previously checked legal route chain can support that body.
            polygon=joined_following_polygon([
                (self.ways[self.bounds[str(i)]['left']],self.ways[self.bounds[str(i)]['right']])
                for i in chain])
        if start is None or not contained(footprint(*start[:3]),polygon):raise ValueError('PREDECESSOR_START_FOOTPRINT_INVALID')
        result={k:fixture[k]for k in ('candidate_id','segment_id','road_lanelet','map_sha256','vehicle_sha256','goal_pose','geometry_margin_m','legal_permission')}
        result.update(start_pose=message_pose(start),approach_m=distance_m,approach_lanelets=chain,
                      allow_modification=True,status='SHOULDER_GEOMETRY_VALID',route_status='NOT_TESTED',
                      planner_status='NOT_TESTED',execution_authorized=False)
        return result

    def stationary_approach_options(self, fixture, distance_m=35., limit=4):
        """Bounded legal predecessor branches for stationary test setup.

        A merge can have multiple legal incoming lanes. Ambiguity is not proof
        of inaccessibility. Explore native FOLLOWING branches and retain the
        existing exact-boundary and padded-start checks on every alternative.
        These are setup proposals, never replacements for a live Ego Pose.
        """
        if not 1 <= limit <= 8:
            raise ValueError('INVALID_APPROACH_OPTION_LIMIT')
        queue=[()];options=[];seen=set();attempts=0
        while queue and len(options)<limit and attempts<32:
            branch=queue.pop(0);attempts+=1
            try:
                proposal=self.with_predecessor_approach(fixture,distance_m,predecessor_choices=branch)
                p=proposal['start_pose'];q=p['orientation']
                key=(round(p['position']['x'],3),round(p['position']['y'],3),round(q['z'],5),round(q['w'],5))
                if key not in seen:
                    seen.add(key);proposal['setup_scope']='stationary initialization only; native Route still required';options.append(proposal)
                continue
            except ValueError as error:
                if str(error) not in ('NO_UNIQUE_LEGAL_PREDECESSOR','PREDECESSOR_START_FOOTPRINT_INVALID'):
                    if not branch and str(error)=='APPROACH_CONTEXT_MISMATCH':raise
                    continue
            graph=self._approach_graph;road=int(branch[-1]if branch else fixture['road_lanelet'])
            if road not in graph.lanelets or len(branch)>=7:continue
            for pred in graph.routing.previous(graph.lanelets[road]):
                if pred.id in graph.lanelets and pred.id not in branch and pred.id!=fixture['road_lanelet']:
                    queue.append(branch+(int(pred.id),))
        return options

    def nearby(self,current_pose):
        by_segment={};excluded={}
        for lid in self.rows:
            try:
                proposal=self.goal('SH-'+lid,current_pose);sid=proposal['segment_id']
                if sid not in by_segment or proposal['approach_m']<by_segment[sid]['approach_m']:
                    by_segment[sid]=proposal
            except ValueError as e:excluded['SH-'+lid]=str(e)
        proposals=sorted(by_segment.values(),key=lambda p:p['approach_m'])
        return {'result':'GOALS_PREPARED'if proposals else 'NO_AVAILABLE_SHOULDER',
                'proposals':proposals,'excluded':excluded,'execution_authorized':False,'reason':None if proposals else 'NO_GEOMETRY_AND_FORWARD_ACCESS_ON_CURRENT_ROAD'}

    def centred_goal_profile(self,candidate,fixture):
        """Explicit isolated-test target-placement alternative, NOT deployment.

        Keep the existing .75m outer offset where both sides fit. In a narrow
        polygon, derive the offset from its already validated centred body.
        This changes the desired parking position, not the .15m footprint test
        or any object/trajectory collision parameter. Requires native recheck.
        """
        r=self.rows[candidate.removeprefix('SH-')];p=fixture['goal_pose'];q=p['orientation']
        if fixture['candidate_id']!=candidate or fixture['map_sha256']!=self.sha256:
            raise ValueError('GOAL_CONTEXT_MISMATCH')
        yaw=2*math.atan2(q['z'],q['w']);body=footprint(p['position']['x'],p['position']['y'],yaw,margin=0)
        if not contained(footprint(p['position']['x'],p['position']['y'],yaw),r['polygon'],r['polygon_valid']):
            raise ValueError('CENTRED_GOAL_NOT_PADDED_CONTAINED')
        outer=[v[:2]for v in self.ways[self.bounds[r['lanelet_id']]['right']]]
        offset=.75 if r['min_width_m']>=1.896+.75+.15 else clearance(body,outer)
        if offset<.15:raise ValueError('CENTRED_BODY_HAS_INSUFFICIENT_MARGIN')
        return {'goal_planner.goal_search.margin_from_boundary':offset,
                # A centred narrow goal leaves insufficient room for the
                # normal .5m inward alternatives. Restrict candidates instead
                # of accepting native road+shoulder containment as parking.
                'goal_planner.goal_search.max_lateral_offset':0. if offset<.75 else 1.,
                'scope':'isolated target-placement experiment; not operational approval',
                'footprint_margin_m':.15,'requires_native_revalidation':True}

    def bounded_lateral_goal_profile(self,candidate,margin_from_boundary=.75,max_lateral_offset=1.):
        """Restrict inward goal alternatives without reducing boundary margin.

        A width bound is only a necessary condition. Native selected endpoint,
        curved swept footprint and Drivable Area must still be validated.
        Narrow shoulders incompatible with the retained policy fail closed.
        """
        if margin_from_boundary<.15 or max_lateral_offset<0:
            raise ValueError('INVALID_BOUNDARY_POLICY')
        width=self.rows[candidate.removeprefix('SH-')]['min_width_m']
        available=width-1.896-margin_from_boundary-.15
        if available<0:raise ValueError('BOUNDARY_POLICY_INCOMPATIBLE_WITH_SHOULDER')
        return {'goal_planner.goal_search.margin_from_boundary':margin_from_boundary,
                'goal_planner.goal_search.max_lateral_offset':min(max_lateral_offset,available),
                'footprint_margin_m':.15,'requires_native_revalidation':True,
                'execution_authorized':False,'scope':'target search restriction only; not trajectory approval'}

    def adaptive_target_profile(self, candidate, fixture):
        """Geometry-derived placement, preserving all trajectory safety checks.

        A small nonzero lateral search avoids a degenerate zero-width search
        strip. This is only a proposed constructor profile; native path and
        full padded-body validation are required before any operational use.
        """
        profile = self.centred_goal_profile(candidate, fixture)
        offset = profile['goal_planner.goal_search.margin_from_boundary']
        if offset < .75:
            room = self.rows[candidate[3:]]['min_width_m'] - 1.896 - offset - .15
            if room < .025:
                raise ValueError('INSUFFICIENT_LATERAL_SEARCH_ROOM')
            profile['goal_planner.goal_search.max_lateral_offset'] = min(.05, room)
            profile['goal_planner.goal_search.lateral_offset_interval'] = .025
        profile['execution_authorized'] = False
        return profile


    def swept_shift_profile(self, candidate, fixture):
        """Optional long, gentle SHIFT proposal after baseline placement fails.

        Narrow straight shoulders can contain the final body yet reject its
        front overhang during a short SHIFT. Native 0.2 m departure expansion
        and the independent 0.15 m body audit are unchanged. This profile was
        measured with native replay; it still requires a fresh full-path check
        from the caller's actual start, not a historical start substitution.
        Early activation avoids IDLE while a valid ~41 m approach is waiting
        beyond the default 40 m request window. It does not grant DRIVE.
        """
        profile = self.adaptive_target_profile(candidate, fixture)
        profile.update({
            'goal_planner.center_line_path_interval': .5,
            'goal_planner.pull_over.shift_parking.minimum_lateral_jerk': .04,
            'goal_planner.pull_over.shift_parking.maximum_lateral_jerk': .1,
            'goal_planner.pull_over.shift_parking.after_shift_straight_distance': 5.,
            'goal_planner.pull_over.minimum_request_length': 60.,
            'scope': 'optional swept SHIFT constructor profile; fresh native path required',
            'execution_authorized': False,
        })
        return profile

    def geometry_window_shift_profile(self, candidate, fixture):
        """Search the remaining physical goal-placement room, not just 5 cm.

        The prior small window was a candidate-search restriction, not an
        obstacle or lane-departure margin. A centred 2.5 m shoulder leaves
        additional inward placements that can avoid front-overhang sweep.
        Every candidate still faces native 0.2 m departure checking and the
        complete 0.15 m audit; this proposal authorizes no movement.
        """
        profile = self.swept_shift_profile(candidate, fixture)
        width = self.rows[candidate.removeprefix('SH-')]['min_width_m']
        outer = profile['goal_planner.goal_search.margin_from_boundary']
        room = width - 1.896 - outer - .15
        if room < .025:
            raise ValueError('INSUFFICIENT_LATERAL_SEARCH_ROOM')
        profile.update({
            'goal_planner.goal_search.max_lateral_offset': min(1., room),
            'goal_planner.goal_search.lateral_offset_interval': .025,
            'scope': 'geometry-bounded goal window; fresh native swept-body validation required',
            'execution_authorized': False,
        })
        return profile

    def goal_neighborhood_profile(self, candidate, fixture, radius_m=1.):
        """Keep native goal alternatives near the geometry-checked request.

        The usual -20/+40 m search can select a different longitudinal site,
        including one near a junction even when the requested site was clear.
        This optional constructor profile narrows the search, not any safety
        margin. Scene checks and full native path validation remain mandatory.
        It uses normal SHIFT dynamics rather than forcing a longer manoeuvre.
        """
        if not math.isfinite(radius_m) or not 0 < radius_m <= 20:
            raise ValueError('INVALID_GOAL_NEIGHBORHOOD')
        profile = self.adaptive_target_profile(candidate, fixture)
        width = self.rows[candidate.removeprefix('SH-')]['min_width_m']
        room = width - 1.896 - profile['goal_planner.goal_search.margin_from_boundary'] - .15
        if room < .025:
            raise ValueError('INSUFFICIENT_LATERAL_SEARCH_ROOM')
        profile.update({
            'goal_planner.goal_search.max_lateral_offset': min(1., room),
            'goal_planner.goal_search.lateral_offset_interval': .025,
            'goal_planner.goal_search.backward_goal_search_length': radius_m,
            'goal_planner.goal_search.forward_goal_search_length': radius_m,
            'goal_planner.goal_search.goal_search_interval': min(.5, radius_m),
            # Native request length includes backward_goal_search_length.
            # Narrowing the goal window must not make a stationary 25–35 m
            # approach wait on a lane-only path instead of planning parking.
            'goal_planner.pull_over.minimum_request_length': 60.,
            'scope': 'optional local goal search; fresh native path and scene required',
            'execution_authorized': False,
        })
        return profile


def _persistent_cache_path(map_sha256, vehicle_sha256):
    default='/interactive_logs/pull_over_geometry_cache' if Path('/interactive_logs').is_dir() else '/tmp/pull_over_geometry_cache'
    root=Path(os.environ.get('PULL_OVER_GEOMETRY_CACHE_DIR', default))
    return root/f'shoulder-map-v{ShoulderMap.CACHE_SCHEMA}-{map_sha256}-{vehicle_sha256}.pickle'


@lru_cache(maxsize=4)
def _cached(path,map_sha256,vehicle_sha256):
    cache=_persistent_cache_path(map_sha256,vehicle_sha256)
    try:
        with cache.open('rb') as f: payload=pickle.load(f)
        if (payload.get('schema')==ShoulderMap.CACHE_SCHEMA and
                payload.get('map_sha256')==map_sha256 and
                payload.get('vehicle_sha256')==vehicle_sha256):
            obj=ShoulderMap.__new__(ShoulderMap)
            obj.__dict__.update(payload['state'])
            obj._cache_status='disk_hit'
            return obj
    except (OSError,ValueError,EOFError,pickle.PickleError,AttributeError,TypeError):
        pass
    obj=ShoulderMap(path)
    obj._cache_status='built'
    # Relations are only needed while building the immutable inventory.
    state={k:v for k,v in obj.__dict__.items() if k!='rels'}
    try:
        cache.parent.mkdir(parents=True,exist_ok=True)
        fd,tmp=tempfile.mkstemp(prefix=cache.name+'.',dir=str(cache.parent))
        try:
            with os.fdopen(fd,'wb') as f:
                pickle.dump({'schema':ShoulderMap.CACHE_SCHEMA,'map_sha256':map_sha256,
                             'vehicle_sha256':vehicle_sha256,'state':state},f,protocol=pickle.HIGHEST_PROTOCOL)
                f.flush();os.fsync(f.fileno())
            os.replace(tmp,cache)
        finally:
            if os.path.exists(tmp):os.unlink(tmp)
    except OSError:
        # Cache failure must never prevent geometry-based selection.
        pass
    return obj


def map_inventory(path):
    p=Path(path);map_sha=hashlib.sha256(p.read_bytes()).hexdigest()
    vehicle=Path(__file__).resolve().parents[2]/'config/vehicles/ford_crown/vehicle_info.param.yaml'
    vehicle_sha=hashlib.sha256(vehicle.read_bytes()).hexdigest()
    return _cached(str(p),map_sha,vehicle_sha)


@lru_cache(maxsize=256)
def _location(candidate,path,mtime,size):
    # Admission only needs one relation; avoid a whole-map geometry audit in a
    # real-time observer. Cache invalidates when the map file changes.
    root=ET.parse(path).getroot();lid=candidate.removeprefix('SH-')
    rels={r.get('id'):r for r in root.findall('relation')}
    rel=rels[lid];t=tags(rel)
    if t.get('subtype')!='road_shoulder':raise ValueError('NOT_A_SHOULDER')
    bounds=lambda r:{m.get('role'):m.get('ref')for m in r.findall('member')if m.get('role')in('left','right')}
    sb=bounds(rel)
    roads=[k for k,r in rels.items()if tags(r).get('subtype')=='road'and bounds(r).get('right')==sb['left']]
    if len(roads)!=1:raise ValueError('NO_UNIQUE_SAME_DIRECTION_ADJACENT_ROAD')
    nodes={n.get('id'):(float(tags(n)['local_x']),float(tags(n)['local_y']))for n in root.findall('node')}
    ways={w.get('id'):[nodes[n.get('ref')]for n in w.findall('nd')]for w in root.findall('way')if w.get('id')in sb.values()}
    l,ll=resample(ways[sb['left']],40);r,rl=resample(ways[sb['right']],40)
    return (int(roads[0]),int(lid),int(t['carla_road_id']),int(t['carla_lane_id']),min(math.dist(a,b)for a,b in zip(l,r)),(ll+rl)/2)


def location_for(candidate,map_path):
    p=Path(map_path);s=p.stat()
    return _location(candidate,str(p),s.st_mtime_ns,s.st_size)
