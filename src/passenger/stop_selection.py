"""Reuse shoulder catalog first; rightmost only after definitive exclusion.

No route, lateral path, admission or stop algorithm. Unknown Native results
are not treated as a reason to silently bypass a usable shoulder.
"""
import time,threading
from .virtual_meeting_point_selection import CandidateBinding
from .rightmost_stop import target_stop_candidates


class PassengerStopSelection:
    def __init__(self,bindings,*,rightmost_detector=None,scene_check=None):
        self.allowed_lanelets=None
        self.bindings=bindings;self.detector=rightmost_detector;self.scene_check=scene_check
    def prepare(self,target,scope,*,kind='PICKUP',cancel=None,timeout_s=30.,request_reference=None,excluded_keys=()):
        if kind not in ('PICKUP','DROPOFF'):raise ValueError('INVALID_PASSENGER_LEG')
        cancel=cancel or threading.Event();deadline=time.monotonic()+timeout_s;b=self.bindings
        settings=b.native_preparation.settings
        maximum=settings.pickup_search_radius_m if kind=='PICKUP'else settings.dropoff_search_radius_m
        import math
        from .virtual_meeting_point_selection import actor_origin
        search_target=tuple(request_reference)if request_reference is not None else tuple(target)
        proximity=settings.max_board_distance_m if kind=='PICKUP'else settings.max_dropoff_distance_m
        shoulders=[];excluded=[]
        for c in b.catalog.candidates(search_target,maximum,scope,cancel,deadline):
            if self.allowed_lanelets is not None and c.lanelet_id not in self.allowed_lanelets:continue
            if c.key in excluded_keys:continue
            if math.dist(actor_origin(c.rear_axle_pose),target)>proximity:continue
            facts=b.native_preparation.facts(CandidateBinding(scope,kind,c,tuple(target)))
            if facts['osm_footprint']=='PASS'and facts['native_footprint']=='PASS'and facts['configured_goal_profile']['state']=='PASS_NECESSARY_WIDTH_ONLY':
                shoulders.append(c)
            else:excluded.append(dict(key=c.key,reason=facts['configured_goal_profile']))
        if cancel.is_set()or time.monotonic()>=deadline:
            return dict(state='INCOMPLETE',candidates=(),execution_authorized=False)
        if getattr(b.catalog,'stats',{}).get('errors'):
            return dict(state='BLOCKED_SHOULDER_CATALOG_INCOMPLETE',reason=b.catalog.stats['errors'],candidates=(),execution_authorized=False)
        if shoulders:return dict(state='NATIVE_SHOULDER_PLANNING_REQUIRED',candidates=tuple(shoulders),excluded=excluded,execution_authorized=False)
        if self.detector is None or self.scene_check is None:
            return dict(state='BLOCKED',reason='RIGHTMOST_NATIVE_GRAPH_AND_SCENE_PROVIDER_REQUIRED',candidates=(),excluded=excluded,execution_authorized=False)
        roads=[];unknown_scene=0
        for c in target_stop_candidates(self.detector,search_target,scope,maximum,cancel=cancel,deadline=deadline,clock=time.monotonic):
            if self.allowed_lanelets is not None and c.lanelet_id not in self.allowed_lanelets:continue
            if c.key in excluded_keys:continue
            if math.dist(actor_origin(c.rear_axle_pose),target)>proximity:continue
            # Existing live scene margins/stop lines must pass; no empty provider PASS.
            try:scene=self.scene_check(c)
            except ValueError as error:excluded.append(dict(key=c.key,reason=str(error)));continue
            if scene is None:unknown_scene+=1;continue
            roads.append(c)
            # One fully checked proposal suffices for a Native planning request.
            # Exhausting every seed is not an execution or safety prerequisite.
            return dict(state='NATIVE_RIGHTMOST_PLANNING_REQUIRED',candidates=tuple(roads),
                        excluded=excluded,search_complete=False,execution_authorized=False)
        if cancel.is_set()or time.monotonic()>=deadline:return dict(state='INCOMPLETE',candidates=(),execution_authorized=False)
        return dict(state='NATIVE_RIGHTMOST_PLANNING_REQUIRED'if roads else'BLOCKED_SCENE_UNCONFIRMED'if unknown_scene else'NO_COMPATIBLE_STOP',
                    candidates=tuple(roads),excluded=excluded,execution_authorized=False)
