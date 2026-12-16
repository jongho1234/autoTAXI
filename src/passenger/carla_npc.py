"""CARLA adapter using existing coordinate helper and WalkerControl.

Only sampled navigation locations are spawn candidates. A short, inspected
Sidewalk/Shoulder corridor is required; opaque AI paths across roads are not used.
"""
import json,math,time,hashlib
from pathlib import Path
from .npc import rear_right_target


class CarlaNpcBackend:
    def __init__(self,world,ego,*,safety_scope,session_id,epoch,directory,
                 spawn_radius_m=3.,nav_samples=6000,nav_timeout_s=5.,walk_timeout_s=30.):
        import carla
        from shapely.geometry import LineString,MultiPoint
        self.carla=carla;self.LineString=LineString;self.MultiPoint=MultiPoint
        self.world,self.ego,self.scope=world,ego,safety_scope
        self.session,self.epoch=session_id,epoch
        self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=True)
        self.radius,self.samples,self.nav_timeout,self.walk_timeout=spawn_radius_m,nav_samples,nav_timeout_s,walk_timeout_s
        self.owned={};self.initial=ego.get_transform()
        self.nav_cache=[];self.nav_cache_at=0.;self.nav_diagnostics={}
    def restore(self):
        p=self.directory/'npc-state.json'
        if not p.is_file():return None
        data=json.loads(p.read_text())
        if (data.get('session'),data.get('world'),data.get('ego'))!=(self.session,self.world.id,self.ego.id):
            raise RuntimeError('NPC_REGISTRY_FROM_DIFFERENT_SESSION_REQUIRES_REVIEW')
        if data.get('epoch')!=self.epoch and data.get('current'):
            data['current']['state']='STALE_EPOCH_NEEDS_CANCEL'
        self.owned=data.get('owned',{})
        for ident,record in self.owned.items():self._actor(int(ident),record['request_id'])
        return data
    def check(self,s):
        if (s.session_id!=self.session or s.world_id!=self.world.id or s.actor_id!=self.ego.id or s.epoch!=self.epoch):
            raise RuntimeError('NPC_SESSION_OR_EPOCH_CHANGED')
        age=time.monotonic()-s.observed_at
        reasons=[]
        if s.coordinator_state!='HOLD':reasons.append('COORDINATOR_NOT_HOLD')
        if s.hold_confirmed is not True:reasons.append('HOLD_UNCONFIRMED')
        if s.pending_requests:reasons.append('COORDINATOR_REQUEST_PENDING')
        if not s.stop_mode_confirmed:reasons.append('STOP_MODE_UNCONFIRMED')
        if not s.physical_stop_confirmed:reasons.append('STABLE_PHYSICAL_STOP_UNCONFIRMED')
        if not 0<=age<1.:reasons.append('PHYSICAL_OBSERVATION_STALE')
        if s.frame<=0:reasons.append('INVALID_CARLA_FRAME')
        speeds=(s.speed_mps,s.odom_speed_mps)
        if not all(math.isfinite(v) and abs(v)<.1 for v in speeds):
            reasons.append('VEHICLE_SPEED_NOT_CONFIRMED_BELOW_0_1_MPS')
        controls=(s.brake,s.throttle)
        if not all(math.isfinite(v) for v in controls):reasons.append('BRAKE_OR_THROTTLE_NONFINITE')
        elif s.brake<.5 or abs(s.throttle)>1e-6:reasons.append('BRAKE_HOLD_NOT_CONFIRMED')
        if reasons:
            error=RuntimeError('NPC_REQUIRES_FRESH_BRAKED_HOLD')
            # Keep the existing fail-closed result while preserving the exact
            # failed predicates for the door-sequence retry log.
            error.observation=dict(frame=s.frame,coordinator_state=s.coordinator_state,
                hold_confirmed=s.hold_confirmed,pending_requests=s.pending_requests,
                stop_mode_confirmed=s.stop_mode_confirmed,
                physical_stop_confirmed=s.physical_stop_confirmed,
                observation_age_s=age,speed_mps=s.speed_mps,
                odom_speed_mps=s.odom_speed_mps,brake=s.brake,throttle=s.throttle,
                failed_conditions=reasons)
            raise error
        if self.ego.get_location().distance(self.initial.location)>.05:raise RuntimeError('EGO_MOVED')
    def owner_tag(self,key):return 'passenger_'+self.session[:8]+'_'+hashlib.sha256(key.encode()).hexdigest()[:12]
    def persist(self,current,seen):
        p=self.directory/'npc-state.json';tmp=p.with_suffix('.tmp')
        tmp.write_text(json.dumps(dict(session=self.session,world=self.world.id,ego=self.ego.id,epoch=self.epoch,current=current,seen=seen,owned=self.owned),indent=2));tmp.replace(p)
    def position(self,actor_id):
        for _ in range(3):
            snapshot=self.world.wait_for_tick(2.);actor=snapshot.find(actor_id)
            if actor is not None:
                p=actor.get_transform().location
                return dict(x=p.x,y=p.y,z=p.z,ros_x=p.x,ros_y=-p.y,frame=snapshot.frame)
        raise RuntimeError('NPC_SNAPSHOT_NOT_AVAILABLE')
    def _near_nav(self,point,radius,cancelled,*,include_target=False):
        # CARLA 0.9.15 exposes random navmesh samples, not a nearest-nav query.
        # Retain samples from this world/operation rather than independently
        # missing the same small area in spawn and approach searches.
        now=time.monotonic()
        if now-self.nav_cache_at>30.:
            self.nav_cache=[];self.nav_cache_at=now
        start=now;draws=0
        def nearby():
            return [p for p in self.nav_cache if math.hypot(p.x-point.x,p.y-point.y)<=radius and abs(p.z-point.z)<1.5]
        candidates=nearby()
        for _ in range(self.samples):
            if cancelled.is_set():raise RuntimeError('USER_CANCELLED')
            if len(candidates)>=8 or time.monotonic()-start>self.nav_timeout:break
            p=self.world.get_random_location_from_navigation();draws+=1
            if p is None:continue
            # Bound storage; far-away navmesh points are irrelevant to this Ego.
            # Explicit stationary pickups may be far from Ego. Cache the same
            # bounded target points too; legacy callers keep the old default.
            if p.distance(self.initial.location)<=50. or (include_target and p.distance(point)<=radius):
                self.nav_cache.append(p)
                if math.hypot(p.x-point.x,p.y-point.y)<=radius and abs(p.z-point.z)<1.5:candidates.append(p)
        candidates.sort(key=lambda p:math.hypot(p.x-point.x,p.y-point.y))
        self.nav_diagnostics=dict(draws=draws,cached=len(self.nav_cache),found=len(candidates),
            radius_m=radius,elapsed_s=time.monotonic()-start,method='BOUNDED_RANDOM_NAVMESH_SAMPLES_NOT_EXHAUSTIVE')
        return candidates[:8]
    def spawn_near(self,pose,key,cancelled):
        from geometry_msgs.msg import Pose
        from autoware_carla_interface.modules.carla_utils import ros_pose_to_carla_transform
        p=Pose();p.position.x=pose['x'];p.position.y=pose['y'];p.position.z=pose['z'];p.orientation.w=1.
        requested=ros_pose_to_carla_transform(p).location
        choices=self._near_nav(requested,self.radius,cancelled)
        if not choices:raise RuntimeError('NO_VERIFIED_NAVMESH_SPAWN_NEAR_PICKUP')
        for point in choices:
            if point.distance(self.ego.get_location())<3.:continue
            with self.scope()as s:
                self.check(s)
                if cancelled.is_set():raise RuntimeError('USER_CANCELLED')
                # The blueprint is shared with the existing RViz pedestrian tool.
                bp=self.world.get_blueprint_library().find('walker.pedestrian.0001')
                if not bp.has_attribute('role_name'):raise RuntimeError('NPC_OWNERSHIP_TAG_UNSUPPORTED')
                bp.set_attribute('role_name',self.owner_tag(key))
                actor=self.world.try_spawn_actor(bp,self.carla.Transform(point))
                if actor is not None:
                    self.owned[str(actor.id)]=dict(request_id=key,role=self.owner_tag(key),type_id=actor.type_id)
                    try:actor.apply_control(self.carla.WalkerControl(speed=0.))
                    except Exception:actor.destroy();self.owned.pop(str(actor.id));raise
                    return actor.id
        raise RuntimeError('NAVMESH_SPAWN_COLLISION_OR_TOO_CLOSE_TO_EGO')
    def _actor(self,actor_id,key=None):
        r=self.owned.get(str(actor_id));a=self.world.get_actor(actor_id)
        if not r or(key is not None and r['request_id']!=key):raise RuntimeError('FOREIGN_NPC_OWNERSHIP')
        if a is None:return None
        if a.type_id!=r['type_id']or a.attributes.get('role_name')!=r['role']:raise RuntimeError('NPC_ACTOR_ID_REUSED_OR_FOREIGN')
        return a
    def stop_owned(self,actor_id,key=None):
        a=self._actor(actor_id,key)
        if a is not None:a.apply_control(self.carla.WalkerControl(speed=0.))
    def destroy_owned(self,actor_id,key):
        a=self._actor(actor_id,key)
        if a is not None:
            a.apply_control(self.carla.WalkerControl(speed=0.))
            if not a.destroy():raise RuntimeError('OWNED_NPC_DESTROY_FAILED')
        self.owned.pop(str(actor_id),None)
    def door_target(self):
        b=self.ego.bounding_box;t=self.ego.get_transform()
        return rear_right_target((b.location.x,b.location.y,b.location.z),(b.extent.x,b.extent.y,b.extent.z),
                                 (t.location.x,t.location.y,t.location.z,math.radians(t.rotation.yaw)))
    def _corridor(self,actor,target):
        start=actor.get_location();distance=math.hypot(target.x-start.x,target.y-start.y)
        corridor=self.LineString([(start.x,start.y),(target.x,target.y)]).buffer(max(actor.bounding_box.extent.x,actor.bounding_box.extent.y)+.15)
        for a in self.world.get_actors():
            if a.id==actor.id or not a.type_id.startswith(('vehicle.','walker.')):continue
            points=a.bounding_box.get_world_vertices(a.get_transform());poly=self.MultiPoint([(p.x,p.y)for p in points]).convex_hull
            if corridor.intersects(poly):raise RuntimeError('NPC_PATH_INTERSECTS_VEHICLE_OR_PEDESTRIAN')
        m=self.world.get_map();n=max(1,math.ceil(distance/.2))
        for i in range(n+1):
            p=self.carla.Location(x=start.x+(target.x-start.x)*i/n,y=start.y+(target.y-start.y)*i/n,z=start.z)
            wp=m.get_waypoint(p,project_to_road=False,lane_type=self.carla.LaneType.Sidewalk|self.carla.LaneType.Shoulder)
            if wp is None:raise RuntimeError('NPC_PATH_REQUIRES_ROAD_CROSSING_OR_UNVERIFIED_WALK_SURFACE')
        if distance>.6:
            # Three body-height rays; only this walker's own initial bounding
            # box may be ignored, never every PEDESTRIAN/UNKNOWN object.
            for z in (.3,1.,1.6):
                a=self.carla.Location(x=start.x,y=start.y,z=start.z+z)
                b=self.carla.Location(x=target.x,y=target.y,z=start.z+z)
                for hit in self.world.cast_ray(a,b):
                    if hit.label==self.carla.CityObjectLabel.Pedestrians and actor.bounding_box.contains(hit.location,actor.get_transform()):continue
                    raise RuntimeError('NPC_PATH_STATIC_OBSTACLE')
        return distance
    def plan_approach(self,actor_id,target):
        actor=self._actor(actor_id)
        if actor is None:raise RuntimeError('PASSENGER_ACTOR_LOST')
        desired=self.carla.Location(x=target.waiting[0],y=target.waiting[1],z=actor.get_location().z)
        import threading
        points=self._near_nav(desired,1.,threading.Event())
        if not points:raise RuntimeError('NO_NAVMESH_AT_REAR_RIGHT_DOOR_WAITING_POINT: SEARCH_BUDGET_EXHAUSTED '+json.dumps(self.nav_diagnostics))
        errors=[]
        for p in points:
            # Sampling near a staging point must not silently move the final
            # passenger outside the existing 2.5m boarding-distance condition.
            if math.hypot(p.x-target.anchor[0],p.y-target.anchor[1])>2.5:
                errors.append('NAVMESH_POINT_TOO_FAR_FROM_RR_DOOR');continue
            try:
                distance=self._corridor(actor,p)
                return dict(target=[p.x,p.y,p.z],distance_m=distance,anchor=list(target.anchor),
                            estimated_door_target=True,nav_search=dict(self.nav_diagnostics))
            except RuntimeError as e:errors.append(str(e))
        raise RuntimeError(';'.join(sorted(set(errors))))
    def walk(self,actor_id,plan,cancelled):
        actor=self._actor(actor_id);goal=self.carla.Location(*plan['target']);deadline=time.monotonic()+self.walk_timeout
        initial=actor.get_location();last_progress=time.monotonic();best=math.inf;closest=math.inf
        try:
            while time.monotonic()<deadline:
                if cancelled.is_set():raise RuntimeError('USER_CANCELLED')
                self.world.wait_for_tick(2.)
                p=actor.get_location();d=math.hypot(goal.x-p.x,goal.y-p.y)
                if d<best-.05:best=d;last_progress=time.monotonic()
                if time.monotonic()-last_progress>5.:raise RuntimeError('NPC_APPROACH_NO_PROGRESS')
                self._corridor(actor,goal)
                with self.scope()as s:
                    self.check(s)
                    if d<=.4:
                        actor.apply_control(self.carla.WalkerControl(speed=0.))
                        return dict(actual=[p.x,p.y,p.z],target=plan['target'],remaining_m=d,
                                    travelled_m=math.hypot(p.x-initial.x,p.y-initial.y),door_distance_m=math.hypot(p.x-plan['anchor'][0],p.y-plan['anchor'][1]))
                    direction=self.carla.Vector3D(x=(goal.x-p.x)/d,y=(goal.y-p.y)/d)
                    actor.apply_control(self.carla.WalkerControl(direction=direction,speed=.6))
            raise RuntimeError('NPC_APPROACH_TIMEOUT')
        finally:
            if actor.is_alive:actor.apply_control(self.carla.WalkerControl(speed=0.))
    def boarding_position_safe(self,actor_id,target):
        a=self._actor(actor_id)
        if a is None:return False
        with self.scope()as s:self.check(s)
        p=a.get_location();anchor=target['anchor']
        return math.hypot(p.x-anchor[0],p.y-anchor[1])<=2.5
