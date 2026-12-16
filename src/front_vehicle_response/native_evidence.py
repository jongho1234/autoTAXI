"""Bounded, read-only active-map screening for a stopped-lead bypass.

Only an immediate adjacent lane on the same straight road section is supported
in this first version. Curves, overlaps, intersections and ambiguous occupancy
fail closed. A geometry lower bound never becomes Planner approval.
"""
import hashlib
import json
import math
import re
import time
from pathlib import Path

from .policy import assess_adjacent_lane


class NativeEvidence:
    def __init__(self, map_path, project_root, carla_map=None):
        import lanelet2
        import autoware_lanelet2_extension_python.regulatory_elements  # noqa: F401  (roundabout element)
        self.native = lanelet2
        self.map_path = Path(map_path)
        self.map_hash = hashlib.sha256(self.map_path.read_bytes()).hexdigest()
        self.map = lanelet2.io.load(str(map_path), lanelet2.projection.LocalCartesianProjector(
            lanelet2.io.Origin(0, 0)))
        self.rules = lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,
                                                  lanelet2.traffic_rules.Participants.Vehicle)
        self.graph = lanelet2.routing.RoutingGraph(self.map, self.rules)
        self.carla_map = carla_map
        markings = json.loads((Path(project_root)/'config/maps/town03_v4_markings.json').read_text())
        self.roundabouts = {int(v) for v in markings['roundabout_lanelets']}

    def contains(self, lane, x, y):
        return self.native.geometry.inside(lane, self.native.core.BasicPoint2d(x, y))

    def same_nonjunction_road(self, source, target):
        """Road Lanelets in this OSM have no CARLA road tags. Verify geometry
        against the live static CARLA Map instead of assuming missing tags.
        get_waypoint is a map lookup, not an actor/tick/control operation.
        """
        if self.carla_map is None:return False
        import carla
        from preemptive_lane_change import _polyline_metrics, _sample_centerline
        roads=set()
        for lane in (source,target):
            line=self.line(lane);length=_polyline_metrics(line)[-1]
            for fraction in (.1,.5,.9):
                x,y=_sample_centerline(line,length*fraction)
                native_point=min(lane.centerline,key=lambda p:math.hypot(p.x-x,p.y-y))
                surface_z=float(native_point.z)
                waypoint=self.carla_map.get_waypoint(carla.Location(x=x,y=-y,z=surface_z+.5),
                    project_to_road=True,lane_type=carla.LaneType.Driving)
                if waypoint is None or waypoint.is_junction:return False
                pos=waypoint.transform.location
                if math.hypot(pos.x-x,pos.y+y)>1. or abs(pos.z-surface_z)>.5:return False
                a=_sample_centerline(line,max(0,length*fraction-.1))
                b=_sample_centerline(line,min(length,length*fraction+.1))
                angle=math.atan2(b[1]-a[1],b[0]-a[0])
                carla_angle=-math.radians(waypoint.transform.rotation.yaw)
                if abs((angle-carla_angle+math.pi) % (2*math.pi)-math.pi)>math.radians(5):
                    return False
                roads.add((waypoint.road_id,waypoint.section_id))
        return len(roads)==1

    @staticmethod
    def line(lane):
        return [(float(p.x), float(p.y)) for p in lane.centerline]

    def road_speed_limit_mps(self, lane):
        """Return only an explicitly unit-tagged Lanelet speed limit.

        Do not infer units for bare numeric tags or default traffic-rule
        values. The native TrafficRules value must agree with the tagged value
        before it is converted to SI.
        """
        raw = str(dict(lane.attributes).get('speed_limit', '')).strip().lower()
        match = re.fullmatch(r'([0-9]+(?:\.[0-9]+)?)\s*(km/h|kmh|mph|m/s)', raw)
        if not match:
            return None
        value, unit = float(match.group(1)), match.group(2)
        try:
            native_value = float(self.rules.speedLimit(lane).speedLimit)
        except (AttributeError, TypeError, ValueError):
            return None
        if not math.isfinite(value) or value <= 0 or not math.isclose(native_value, value,
                                                                         rel_tol=1e-6, abs_tol=1e-6):
            return None
        factor = {'km/h': 1.0/3.6, 'kmh': 1.0/3.6,
                  'mph': 0.44704, 'm/s': 1.0}[unit]
        return value * factor

    def current_lane(self, ego, route_ids):
        from preemptive_lane_change import _project_station, _sample_centerline
        found = []
        for lane_id in route_ids:
            lane = self.map.laneletLayer[int(lane_id)]
            if not self.rules.canPass(lane) or not self.contains(lane, ego['x'], ego['y']):
                continue
            line = self.line(lane)
            distance, station = _project_station(line, ego['x'], ego['y'])
            a, b = _sample_centerline(line, max(0, station-.1)), _sample_centerline(line, station+.1)
            angle = abs((math.atan2(b[1]-a[1], b[0]-a[0])-ego['yaw_rad']+math.pi) % (2*math.pi)-math.pi)
            if angle < math.radians(15):
                found.append((distance, lane))
        found.sort(key=lambda pair: pair[0])
        if not found or (len(found) > 1 and found[1][0]-found[0][0] < 0.2):
            raise ValueError('CURRENT_LANE_AMBIGUOUS')
        return found[0][1]

    def scope(self, ego, route_ids, objects):
        lane = self.current_lane(ego, route_ids)
        # Include all native route alternatives, not just preferred primitives.
        signals = set()
        for lane_id in route_ids:
            for reg in self.map.laneletLayer[int(lane_id)].regulatoryElements:
                subtype = str(reg.attributes.get('subtype', ''))
                if subtype == 'traffic_light':
                    signals.add(int(reg.id))
                elif subtype not in ('right_of_way', 'all_way_stop', 'traffic_sign'):
                    raise ValueError('UNRECOGNIZED_ROUTE_REGULATORY_ELEMENT')
        same_lane = [obj for obj in objects if self.contains(lane, obj['x'], obj['y'])]
        return lane, signals, same_lane

    @staticmethod
    def footprint_inside(lane, ego):
        from shapely.geometry import Polygon
        polygon=Polygon([(p.x,p.y) for p in lane.leftBound]+
                        [(p.x,p.y) for p in reversed(list(lane.rightBound))])
        f=(math.cos(ego['yaw_rad']),math.sin(ego['yaw_rad']));r=(-f[1],f[0])
        corners=[(ego['x']+sx*ego['length_m']/2*f[0]+sy*ego['width_m']/2*r[0],
                  ego['y']+sx*ego['length_m']/2*f[1]+sy*ego['width_m']/2*r[1])
                 for sx,sy in ((1,1),(1,-1),(-1,-1),(-1,1))]
        return polygon.covers(Polygon(corners))

    def candidates(self, *, ego, objects, lead, route_ids, goal, profile, config, lane_return=None):
        # A bypass requires a positively classified, geometrically confirmed
        # stopped vehicle. Unknown/non-vehicle obstacles must never reach the
        # route-via candidate calculation as an eligible lead.
        if lead is None and lane_return is None:
            return []
        from preemptive_lane_change import _project_station, _sample_centerline, _polyline_metrics
        # Shapely is only a footprint preflight. Native permissions and BPP's
        # actual footprint/collision checks are independently required later.
        from shapely.geometry import Polygon
        from shapely.ops import unary_union
        started = time.monotonic()
        source = self.current_lane(ego, route_ids)
        source_id = int(source.id)
        if source_id in self.roundabouts:
            return []
        line = self.line(source)
        _, station = _project_station(line, ego['x'], ego['y'])
        goal_lane = self.map.laneletLayer[int(goal['lanelet_id'])]
        result = []
        for side in ('left', 'right'):
            if time.monotonic()-started > 0.2:
                raise TimeoutError('NATIVE_CANDIDATE_BUDGET_EXCEEDED')
            target = getattr(self.graph, side)(source)
            if target is None or int(target.id) in self.roundabouts:
                continue
            if lane_return is not None:
                if (source_id != lane_return['source_lane'] or
                        int(target.id) != lane_return['target_lane']):
                    continue
                if lane_return['next_preferred'] not in {
                        int(lane.id) for lane in self.graph.following(target)}:
                    continue
            bound = source.leftBound if side == 'left' else source.rightBound
            attrs = bound.attributes
            if (str(attrs.get('subtype', '')) != 'dashed' or
                    str(attrs.get('lane_change', '')) == 'no' or
                    str(attrs.get('lane_change:'+side, '')) == 'no'):
                continue
            if not self.same_nonjunction_road(source,target):
                continue
            for lane in (source, target):
                if str(lane.attributes.get('subtype', '')) != 'road':
                    break
            else:
                target_line = self.line(target)
                directions = [math.atan2(b[1]-a[1], b[0]-a[0])
                              for points in (line, target_line) for a, b in zip(points, points[1:])
                              if math.dist(a,b) > 1e-5]
                if not directions or any(abs((a-directions[0]+math.pi) % (2*math.pi)-math.pi)
                                         > math.radians(5) for a in directions):
                    continue
                suffix = self.graph.shortestPath(target, goal_lane, 0, False)
                if suffix is None:
                    continue
                target_station = _project_station(target_line, ego['x'], ego['y'])[1]
                offset = math.dist(_sample_centerline(line, station),
                                   _sample_centerline(target_line, target_station))
                v = max(float(profile['min_velocity_mps']), float(ego['speed_mps']))
                accel, jerk = float(profile['max_lateral_accel_mps2']), float(profile['max_lateral_jerk_mps3'])
                if min(v, accel, jerk, offset) <= 0:
                    continue
                # Conservative smooth quintic lateral profile duration. These
                # derivative maxima bound the geometric screening maneuver.
                duration = max(math.sqrt(5.774*offset/accel), (60*offset/jerk)**(1/3))
                prepare = v*float(profile['min_prepare_duration_s'])
                change = v*duration
                finish = float(profile['finish_buffer_m'])
                required = prepare+change+finish
                available = _polyline_metrics(line)[-1] - station
                if lane_return is None:
                    available = min(available, float(lead['gap_m']) -
                                    float(config['minimum_standstill_margin_m']))
                    extra = float(lead['length_m']) + float(config['minimum_standstill_margin_m'])
                else:
                    obstacle = next((obj for obj in objects
                                     if obj['track_id'] == lane_return['obstacle_id']), None)
                    if (obstacle is None or not self.contains(target, obstacle['x'], obstacle['y'])
                            or obstacle['speed_mps'] > config['stopped_lead_speed_mps']):
                        continue
                    obstacle_station = _project_station(target_line, obstacle['x'], obstacle['y'])[1]
                    clearance = (target_station - obstacle_station -
                                 (ego['length_m'] + obstacle['length_m']) / 2)
                    if clearance < max(10.0, config.get('minimum_return_clearance_m', 10.0),
                                       v * config['adjacent_reaction_time_s']):
                        continue
                    extra = 0.0
                if available < required:
                    continue
                target_end = target_station + required + extra
                if target_end+ego['length_m']/2 > _polyline_metrics(target_line)[-1]:
                    continue
                polygon = unary_union([Polygon([(p.x,p.y) for p in lane.leftBound]+
                                               [(p.x,p.y) for p in reversed(list(lane.rightBound))])
                                       for lane in (source, target)])
                angle = directions[0]
                # Every preflight footprint must stay in the union. This is
                # a screening envelope, never a claim about BPP's actual path.
                footprint_ok = True
                for i in range(81):
                    distance = required*i/80
                    u = min(1., max(0., (distance-prepare)/max(change,1e-6)))
                    blend = 10*u**3-15*u**4+6*u**5
                    a = _sample_centerline(line, station+distance)
                    b = _sample_centerline(target_line, target_station+distance)
                    x,y = a[0]+blend*(b[0]-a[0]), a[1]+blend*(b[1]-a[1])
                    # Account for lateral slope in rectangle heading.
                    heading = angle + math.atan2((b[1]-a[1])*math.cos(angle)-(b[0]-a[0])*math.sin(angle),
                                                  max(change,1e-6))*30*u*u*(1-u)*(1-u)
                    f=(math.cos(heading),math.sin(heading)); r=(-f[1],f[0])
                    corners=[(x+sx*ego['length_m']/2*f[0]+sy*ego['width_m']/2*r[0],
                              y+sx*ego['length_m']/2*f[1]+sy*ego['width_m']/2*r[1])
                             for sx,sy in ((1,1),(1,-1),(-1,-1),(-1,1))]
                    if not polygon.covers(Polygon(corners)):
                        footprint_ok=False; break
                if not footprint_ok:
                    continue
                # All classes occupy space, including pedestrians and unknowns.
                front, rear = float(config['adjacent_observation_horizon_m']), float(config['adjacent_observation_horizon_m'])
                vf,vr = 0., float(config['unobserved_rear_speed_bound_mps'])
                uncertain = False
                for obj in objects:
                    if not self.contains(target, obj['x'], obj['y']):
                        continue
                    s = _project_station(target_line,obj['x'],obj['y'])[1]-target_station
                    gap=abs(s)-ego['length_m']/2-obj['length_m']/2
                    if gap < 0: uncertain=True;break
                    if s >= 0 and gap < front: front,vf=gap,obj['speed_mps']
                    elif s < 0 and gap < rear: rear,vr=gap,obj['speed_mps']
                gaps = assess_adjacent_lane(front_gap_m=front, front_speed_mps=vf,
                    rear_gap_m=rear, rear_speed_mps=vr, ego_speed_mps=v, age_s=0,
                    reaction_time_s=config['adjacent_reaction_time_s'],
                    decel_mps2=config['adjacent_deceleration_mps2'],
                    standstill_gap_m=config['adjacent_standstill_gap_m'],
                    minimum_rear_ttc_s=config['minimum_rear_ttc_s'])
                front_closing = max(0.0, v - vf)
                front_ttc = front / front_closing if front_closing > 1e-3 else math.inf
                if (uncertain or not gaps['safe'] or
                        front_ttc < config.get('minimum_front_ttc_s', 3.0)):
                    continue
                via=_sample_centerline(target_line,target_end)
                if int(target.id)==int(goal_lane.id) and _project_station(target_line,goal['x'],goal['y'])[1] <= target_end:
                    continue
                cost=sum(float(self.native.geometry.length2d(lane)) for lane in suffix)
                result.append(dict(side=side,source_lane=source_id,target_lane=int(target.id),
                    route_distance_m=cost, same_direction=True,native_change_allowed=True,
                    outside_forbidden_zone=True,space_sufficient=True,goal_reachable=True,
                    footprint_safe=True,adjacent_safe=True,waypoint_valid=True,
                    waypoint={'x':via[0],'y':via[1],'yaw_rad':angle},
                    required_distance_m=required,available_distance_m=available,
                    front_ttc_s=front_ttc if math.isfinite(front_ttc) else None,
                    rear_ttc_s=gaps['rear_ttc_s'] if math.isfinite(gaps['rear_ttc_s']) else None,
                    map_sha256=self.map_hash))
        return result
