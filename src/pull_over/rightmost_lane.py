"""Read-only ordinary-road detection and stopping goals. Never generates a lane change.

Lanelet2 RoutingGraph supplies legal/adjacent relations. Goals are requests to
Autoware, not trajectories. Runtime native path and obstacle checks remain required.
"""
import math
from .automatic_selection import project
from .geometry import footprint, contained


def polygon(lane):
    return [(p.x,p.y) for p in lane.leftBound]+[(p.x,p.y) for p in reversed(lane.rightBound)]


def angle(a,b):return abs((a-b+math.pi)%(2*math.pi)-math.pi)


class RightmostLaneDetector:
    def __init__(self, graph):self.graph=graph

    def detect(self, pose):
        if len(pose)!=3 or not all(math.isfinite(v) for v in pose):raise ValueError('INVALID_POSE')
        g=self.graph;matches=[]
        for lid,lane in g.lanelets.items():
            pr,_=project(g.lines[lid],pose)
            if pr[0]<3 and angle(pr[2],pose[2])<.35 and contained(footprint(*pose),polygon(lane)):
                matches.append(lid)
        if len(matches)!=1:raise ValueError('EGO_NOT_UNAMBIGUOUSLY_INSIDE_ONE_ROAD')
        current=matches[0];chain=[current];relations=[]
        while True:
            lane=g.lanelets[chain[-1]];right=g.routing.right(lane);legal=right is not None
            if right is None:right=g.routing.adjacentRight(lane)
            if right is None:break
            rid=int(right.id)
            if rid not in g.lanelets:break # shoulders never ordinary target lanes
            if rid in chain:raise ValueError('CYCLIC_RIGHT_ADJACENCY')
            a,_=project(g.lines[chain[-1]],pose);b,_=project(g.lines[rid],pose)
            if angle(a[2],b[2])>.35:break # opposing flow is not a right lane
            chain.append(rid);relations.append({'from':chain[-2],'to':rid,'lane_change_allowed':legal})
        return {'current_lanelet':current,'target_lanelet':chain[-1],'right_chain':chain,
                'relations':relations,'already_rightmost':len(chain)==1,
                'lane_change_required':len(chain)>1,'all_changes_legal':all(r['lane_change_allowed']for r in relations),
                'ego_pose':list(pose),'footprint_margin_m':.15,
                'lane_state':'ALREADY_RIGHTMOST' if len(chain)==1 else 'LANE_CHANGE_REQUIRED' if all(r['lane_change_allowed']for r in relations) else 'RIGHTMOST_UNREACHABLE'}

    def arrived(self,pose,target):
        try:
            d=self.detect(pose)
            return d['already_rightmost'] and d['current_lanelet']==target
        except ValueError:return False

    def lane_change_stop_goal(self,pose,*,assess_space,minimum_stop_distance=10.):
        """Propose a Native BPP goal, never a lateral path or Drive approval.

        Initially bounded to one legal right transition within the paired
        lanelets. Multi-step changes require separate execution evidence.
        assess_space reuses the installed BPP-profile lower-bound assessment.
        """
        d=self.detect(pose)
        if d['already_rightmost']:raise ValueError('ALREADY_RIGHTMOST')
        if not d['all_changes_legal']:raise ValueError('NO_LEGAL_RIGHT_LANE_CHANGE')
        if len(d['right_chain'])!=2:raise ValueError('MULTI_STEP_RIGHT_CHANGE_NOT_VALIDATED')
        if not math.isfinite(minimum_stop_distance) or minimum_stop_distance<=0:
            raise ValueError('INVALID_STOPPING_DISTANCE')
        source,target=d['right_chain'];line=self.graph.lines[target]
        pr,length=project(line,pose)
        if angle(pr[2],pose[2])>.35:raise ValueError('TARGET_DIRECTION_MISMATCH')
        # Use a prospective endpoint to obtain existing BPP lower bounds.
        evidence=assess_space(source,target,line[-1][:2],pose[:2])
        if evidence.get('status')!='SUFFICIENT_LOWER_BOUND_ONLY':
            raise ValueError('BPP_SPACE:'+evidence.get('reason','UNKNOWN'))
        prepare=evidence['required_prepare_space_m']
        change=evidence['required_completion_space_lower_bound_m']
        distance=prepare+change+minimum_stop_distance
        if pr[1]+distance+4.1664>=length:
            raise ValueError('INSUFFICIENT_REMAINING_CHANGE_AND_STOP_SPACE')
        # The existing same-lane goal sampler checks the complete padded body.
        station=0.;projected=None
        for a,b in zip(line,line[1:]):
            n=math.dist(a[:2],b[:2])
            if n and station+n>=pr[1]:
                t=(pr[1]-station)/n
                projected=(a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1]),math.atan2(b[1]-a[1],b[0]-a[0]));break
            station+=n
        if projected is None:raise ValueError('TARGET_PROJECTION_UNAVAILABLE')
        goal=self.stop_goal(projected,0.,minimum_distance=distance)['goal_pose']
        # A full boundary length alone overstates space when Ego is near its end.
        source_pr,source_length=project(self.graph.lines[source],pose)
        required=prepare+evidence['required_change_section_lower_bound_m']
        if source_length-source_pr[1]<required or length-pr[1]<required:
            raise ValueError('INSUFFICIENT_REMAINING_LEGAL_CHANGE_SECTION')
        return dict(d,goal_pose=goal,space_evidence=evidence,
                    remaining_target_distance_m=length-pr[1],
                    route_distance_lower_bound_m=distance,execution_authorized=False)

    def stop_goal(self,pose,speed,*,minimum_distance=10.,deceleration=.3):
        """Forward same-road goal; reject short lanes instead of inventing connectivity."""
        d=self.detect(pose)
        if not d['already_rightmost']:raise ValueError('LANE_CHANGE_REQUIRED')
        if (not all(math.isfinite(v) for v in (speed,deceleration,minimum_distance)) or
                speed<0 or deceleration<=0 or minimum_distance<=0):raise ValueError('INVALID_BRAKING_INPUT')
        line=self.graph.lines[d['current_lanelet']];pr,length=project(line,pose)
        required=max(minimum_distance,speed*1.+speed*speed/(2*deceleration)+5.)
        target_s=pr[1]+required
        if target_s+4.1664>=length:raise ValueError('INSUFFICIENT_SAME_LANE_STOPPING_DISTANCE')
        s=0.
        for a,b in zip(line,line[1:]):
            n=math.dist(a[:2],b[:2])
            if n and s+n>=target_s:
                t=(target_s-s)/n;p=(a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1]),math.atan2(b[1]-a[1],b[0]-a[0]))
                if not self.arrived(p,d['target_lanelet']):raise ValueError('GOAL_BODY_OUTSIDE_RIGHTMOST_ROAD')
                return dict(d,goal_pose=list(p),route_distance_lower_bound_m=required,
                            execution_authorized=False,requires=['native_route','native_path','fresh_obstacles','junction_crosswalk_clearance','coordinator_admission'])
            s+=n
        raise ValueError('NO_FORWARD_GOAL')

    def lane_change_stop_corridor(self,pose,*,assess_space,maximum_distance=80.,minimum_stop_distance=10.):
        """Extend only through unique, continuously legal Native right pairs.

        This supplements the same-Lanelet proposal when its remaining room is
        insufficient. No synthetic path, changed safety margin or detour search.
        Native BPP must still create and validate the actual manoeuvre.
        """
        d=self.detect(pose)
        if not d['all_changes_legal']:raise ValueError('NO_LEGAL_RIGHT_LANE_CHANGE')
        if len(d['right_chain'])!=2:raise ValueError('ONE_RIGHT_CHANGE_REQUIRED')
        if not all(math.isfinite(v)and v>0 for v in (maximum_distance,minimum_stop_distance)):
            raise ValueError('INVALID_CORRIDOR_BUDGET')
        g=self.graph;source,target=d['right_chain'];sources=[source];targets=[target]
        sp,sl=project(g.lines[source],pose);tp,tl=project(g.lines[target],pose)
        source_room=sl-sp[1];target_room=tl-tp[1];prepare=change=completion=0.;evidence=[]
        while True:
            s,t=sources[-1],targets[-1]
            start=pose[:2]if len(sources)==1 else g.lines[s][0][:2]
            e=assess_space(s,t,g.lines[t][-1][:2],start)
            keys=('required_prepare_space_m','required_change_section_lower_bound_m','required_completion_space_lower_bound_m')
            if e.get('status')not in ('SUFFICIENT_LOWER_BOUND_ONLY','INSUFFICIENT') or any(
                not isinstance(e.get(k),(int,float))or not math.isfinite(e[k])or e[k]<0 for k in keys):
                raise ValueError('BPP_CORRIDOR_PROFILE_OR_GEOMETRY_UNCONFIRMED')
            evidence.append(e);prepare=max(prepare,e[keys[0]]);change=max(change,e[keys[1]]);completion=max(completion,e[keys[2]])
            required=prepare+completion+minimum_stop_distance
            if required+4.1664>maximum_distance:raise ValueError('CORRIDOR_DISTANCE_BUDGET_EXCEEDED')
            if target_room>required+4.1664 and source_room>=prepare+change:break
            sf={int(l.id)for l in g.routing.following(g.lanelets[s])if int(l.id)in g.lanelets}
            tf={int(l.id)for l in g.routing.following(g.lanelets[t])if int(l.id)in g.lanelets}
            pairs=[]
            for a in sf:
                right=g.routing.right(g.lanelets[a])
                if right is not None and int(right.id)in tf:pairs.append((a,int(right.id)))
            if len(pairs)!=1:raise ValueError('NO_UNIQUE_CONTINUOUS_LEGAL_RIGHT_CORRIDOR')
            a,b=pairs[0]
            if a in sources or b in targets:raise ValueError('CYCLIC_RIGHT_CORRIDOR')
            # Native following alone is not proof of geometric continuity.
            if math.dist(g.lines[s][-1][:2],g.lines[a][0][:2])>.1 or math.dist(g.lines[t][-1][:2],g.lines[b][0][:2])>.1:
                raise ValueError('RIGHT_CORRIDOR_CENTERLINE_DISCONTINUITY')
            sources.append(a);targets.append(b)
            source_room+=project(g.lines[a],g.lines[a][0])[1];target_room+=project(g.lines[b],g.lines[b][0])[1]
        remaining=tp[1]+required;goal=None;goal_lane=None
        for lid in targets:
            line=g.lines[lid];length=project(line,line[0])[1]
            if remaining>length:remaining-=length;continue
            for a,b in zip(line,line[1:]):
                n=math.dist(a[:2],b[:2])
                if n and remaining<=n:
                    u=remaining/n;goal=[a[0]+u*(b[0]-a[0]),a[1]+u*(b[1]-a[1]),math.atan2(b[1]-a[1],b[0]-a[0])];break
                remaining-=n
            goal_lane=lid;break
        if goal is None or not self.arrived(goal,goal_lane):raise ValueError('CORRIDOR_GOAL_BODY_NOT_CONFIRMED')
        return dict(d,target_lanelet=goal_lane,goal_pose=goal,source_chain=sources,target_chain=targets,
                    route_lanelets=sources+targets,space_evidence=evidence,
                    initial_source_remaining_m=sl-sp[1],initial_target_remaining_m=tl-tp[1],
                    required_prepare_m=prepare,required_change_m=change,
                    route_distance_lower_bound_m=required,maximum_route_distance_m=maximum_distance,
                    execution_authorized=False)
