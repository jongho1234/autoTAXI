"""Passenger target-scoped use of existing rightmost-road stop generators."""
import math
from .virtual_meeting_point_selection import VirtualCandidate,actor_origin
from .stop_completion import ExistingShoulderCompletion
from .virtual_meeting_point_selection import NativeStopProof
from pull_over.geometry import footprint,contained
from pull_over.rightmost_lane import polygon


def target_stop_candidates(detector,target,scope,maximum,*,cancel,deadline,clock):
    """Proposal seeds are NOT Ego poses. Native must route actual Ego to them.

    Existing stop_goal performs direction/full-body/stop-distance checks. This
    adapter only bounds its goals to C/D, never requests a blind near-Ego stop.
    """
    seen=set()
    for lid,line in detector.graph.lines.items():
        if cancel.is_set()or clock()>=deadline:return
        # Reuse native centreline poses; no new lateral/entry path is generated.
        for a,b in zip(line,line[1:]):
            if math.dist(a[:2],target[:2])>maximum:continue
            seed=(a[0],a[1],math.atan2(b[1]-a[1],b[0]-a[0]))
            try:
                p=detector.stop_goal(seed,0.)
                x,y,t=p['goal_pose'];z=min(line,key=lambda q:math.dist(q[:2],(x,y)))[2]
                pose=(x,y,z,t);key=tuple(round(v,6)for v in pose)
                if key in seen or math.dist(actor_origin(pose),target)>maximum:continue
                seen.add(key);lane=p['target_lanelet']
                yield VirtualCandidate('RIGHTMOST:'+str(lane)+':'+str(len(seen)),str(lane),pose,
                    tuple(polygon(detector.graph.lanelets[lane])),scope.map_sha256,scope.vehicle_sha256,'RIGHTMOST_LANE_STOP')
            except ValueError:continue


class ExistingRightmostStopChecker:
    def __init__(self,detector,map_path):self.detector=detector;self.map_path=map_path
    def __call__(self,scope,plan,observation):
        import hashlib
        from pathlib import Path
        if hashlib.sha256(Path(self.map_path).read_bytes()).hexdigest()!=scope.map_sha256:raise RuntimeError('STOP_MAP_FILE_CHANGED')
        x,y,z,t=observation.rear_axle_pose;lane=int(plan.candidate.lanelet_id)
        if not self.detector.arrived((x,y,t),lane):raise RuntimeError('ACTUAL_BODY_NOT_IN_RIGHTMOST_ROAD')
        return NativeStopProof(scope,observation.frame,str(lane),observation.rear_axle_pose,
                               'existing_RightmostLaneDetector_arrived_margin015','RIGHTMOST_LANE_STOP')


class ExistingRightmostCompletion(ExistingShoulderCompletion):
    def __init__(self,*,detector,**kwargs):
        self.detector=detector
        super().__init__(native_checker=ExistingRightmostStopChecker(detector,kwargs['map_path']),**kwargs)
    def parking_polygon(self,plan,road_lanelet):
        lane=int(plan.candidate.lanelet_id)
        if not self.detector.arrived(plan.candidate.rear_axle_pose[::1][:2]+(plan.candidate.rear_axle_pose[3],),lane):
            raise RuntimeError('GOAL_NOT_IN_RIGHTMOST_ROAD')
        return polygon(self.detector.graph.lanelets[lane])
