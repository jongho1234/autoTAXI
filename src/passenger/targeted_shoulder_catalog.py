"""Passenger-only extra proposals using EXISTING ShoulderMap search options.

No new geometry validator, map edges, parking approval or path generation.
The inherited catalog still applies its original 3D actor-origin distance cap
and Native footprint proof. Legacy/Weather generators are never changed.
"""
import math,time
from .virtual_meeting_point_selection import StationaryShoulderCatalog
from pull_over.automatic_selection import project,pose_tuple


class PassengerTargetedShoulderCatalog(StationaryShoulderCatalog):
    def __init__(self,automatic_selector,sites,*,refine=True,longitudinal_spacing_m=2.,placement_limit=16,centerline=False):
        super().__init__(automatic_selector,sites)
        if not isinstance(refine,bool):raise ValueError('BOOLEAN_REFINEMENT_REQUIRED')
        if not math.isfinite(longitudinal_spacing_m) or longitudinal_spacing_m<2.:
            raise ValueError('EXISTING_MINIMUM_LONGITUDINAL_SPACING_REQUIRED')
        if not isinstance(placement_limit,int) or isinstance(placement_limit,bool) or not 1<=placement_limit<=16:
            raise ValueError('EXISTING_PLACEMENT_LIMIT_REQUIRED')
        self.refine=refine;self.spacing=longitudinal_spacing_m;self.limit=placement_limit
        self.centerline=centerline
        self.sampling={};self.sources={}
    def candidates(self,*args,**kwargs):
        self.sampling={};self.sources={}
        yield from super().candidates(*args,**kwargs)

    def options(self,lid,target,cancel,deadline):
        def alive():
            if cancel.is_set():raise RuntimeError('PASSENGER_SEARCH_CANCELLED')
            if time.monotonic()>=deadline:raise RuntimeError('PASSENGER_SEARCH_TIMEOUT')
        alive()
        if self.centerline:
            options=self.inventory.passenger_centerline_options(lid,target,self.limit,self.spacing)
            alive()
            return options
        base=super().options(lid,target,cancel,deadline)
        self.sampling[lid]=dict(coarse=len(base),refinement_enabled=self.refine)
        groups=[('LEGACY_PROPOSAL',base)]
        if self.refine:
            alive();cid='SH-'+lid
            dense=self.inventory.goal_options(cid,None,approach_m=10.,longitudinal_spacing_m=self.spacing)
            groups.append(('EXISTING_DENSE_GOAL_OPTIONS',dense));alive()
            projection,total=project(self.inventory.rows[lid]['centre'],target)
            fraction=projection[1]/total if total>0 else None
            targeted=[];goal=[]
            if fraction is not None and 0<fraction<1:
                try:goal=[self.inventory.goal(cid,None,10.,goal_fraction=fraction)]
                except ValueError:pass
                alive()
                targeted=self.inventory.placement_options(cid,limit=self.limit,minimum_spacing_m=2.,goal_fraction=fraction)
            groups.extend((('EXISTING_TARGET_FRACTION_GOAL',goal),('EXISTING_TARGET_FRACTION_PLACEMENTS',targeted)))
            self.sampling[lid].update(projected_fraction=fraction,dense=len(dense),targeted_goal=len(goal),targeted_placements=len(targeted))
        alive();out=[];seen=set()
        for name,values in groups:
            for fixture in values:
                x,y,yaw=pose_tuple(fixture['goal_pose']);p=(x,y,fixture['goal_pose']['position']['z'],yaw)
                self.sources.setdefault((lid,p),set()).add(name)
                if p not in seen:seen.add(p);out.append(fixture)
        self.sampling[lid]['unique_proposals']=len(out)
        return out
    def source_for(self,candidate):
        return sorted(self.sources.get((candidate.lanelet_id,candidate.rear_axle_pose),()))
