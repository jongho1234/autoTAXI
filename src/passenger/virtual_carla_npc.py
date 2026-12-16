"""Explicit stationary-only CARLA port, never instantiated by session startup.

Reuses existing PassengerNpc registry and CarlaNpcBackend ownership/HOLD checks.
Reuses the legacy CARLA NPC spawn-point query only; no walking route/door
operations. Missing actual spawn geometry fails closed.
"""
from dataclasses import dataclass
import math,time,json
from .carla_npc import CarlaNpcBackend
from .virtual_service import VirtualScope,NpcObservation,xyz

# CARLA 0.9.15 WalkerFactory maps 0001 to BP_Walker_Female1_v1_C.
# The project's CARLA 0.9.15 cooked asset is documented as having a
# centre-origin capsule half-height of 93 cm. Do not change this value
# without measuring that asset in the running simulator.
STATIONARY_WALKER_BLUEPRINT = 'walker.pedestrian.0001'
STATIONARY_WALKER_CAPSULE_HALF_HEIGHT_M = 0.93

# Prefer a short downward ray near the user's RViz Z so a roof/overpass
# tens of metres above the intended pedestrian surface is not selected.
# RViz Z can be stale/zero, so retain the original long-range fallback.
NEAR_GROUND_RAY_START_ABOVE_M = 2.0
NEAR_GROUND_RAY_LENGTH_M = 10.0
FALLBACK_GROUND_RAY_START_ABOVE_M = 50.0
FALLBACK_GROUND_RAY_LENGTH_M = 100.0

# Reject surfaces which are unambiguously not ground. Some custom CARLA maps
# use an 'Other' label for road geometry; keep those cases diagnosable rather
# than rejecting them solely because of a nonstandard semantic label.
NON_GROUND_LABELS = frozenset({
    'buildings', 'walls', 'fences', 'poles', 'vegetation', 'vehicles',
    'pedestrians', 'trafficlights', 'trafficsigns', 'guardrail',
    'water', 'sky', 'car', 'truck', 'bus', 'train', 'motorcycle',
    'bicycle', 'rider', 'dynamic',
})


def _hit_label(hit):
    label = getattr(hit, 'label', None)
    return str(getattr(label, 'name', label)).split('.')[-1]


def _spawn_height_observation(world, actor, before_frame, ground_z):
    """Measure a newly observed pose. Bounding-box height is diagnostic only."""
    try:
        snapshot = world.get_snapshot()
        if snapshot.frame <= before_frame or snapshot.find(actor.id) is None:
            snapshot = world.wait_for_tick(0.75)
        if snapshot is None or snapshot.frame <= before_frame:
            return {'height_observation': 'FRESH_FRAME_UNAVAILABLE'}
        observed = snapshot.find(actor.id)
        if observed is None:
            return {'height_observation': 'ACTOR_SNAPSHOT_UNAVAILABLE'}
        transform = observed.get_transform()
        actual = transform.location
        if not all(math.isfinite(v) for v in (actual.x, actual.y, actual.z)):
            return {'height_observation': 'NONFINITE_ACTOR_POSE'}
        fields = dict(height_observation='CARLA_SNAPSHOT', observed_frame=snapshot.frame,
                      observed_actor_origin_map=(actual.x,-actual.y,actual.z),
                      observed_origin_above_ground_m=actual.z-ground_z)
        try:
            bottom = min(vertex.z for vertex in actor.bounding_box.get_world_vertices(transform))
            fields.update(actor_bbox_bottom_z=bottom, bbox_ground_delta_m=round(bottom-ground_z,4))
        except (AttributeError, RuntimeError, TypeError, ValueError):
            fields['bbox_ground_delta_m']=None
        return fields
    except (AttributeError, RuntimeError, TypeError, ValueError) as error:
        return {'height_observation':'UNAVAILABLE','height_observation_reason':str(error)}


@dataclass(frozen=True)
class StationarySpawnSite:
    scope: VirtualScope
    requested_map: tuple
    actor_origin_map: tuple
    observed_at: float
    surface_source: str
    walker_shape_source: str
    scene_source: str
    issues: tuple = ('STATIONARY_GROUND_CAPSULE_AND_COLLISION_SCENE_UNCONFIRMED',)


class CarlaStationaryNpcBackend(CarlaNpcBackend):
    def __init__(self,*args,spawn_site_provider=None,current_world_id=None,use_mapped_sidewalk=False,**kwargs):
        super().__init__(*args,**kwargs)
        self.use_mapped_sidewalk=use_mapped_sidewalk
        self.spawn_site_provider=spawn_site_provider;self.current_world_id=current_world_id;self.removed={}

    def _current_world(self):
        observer=getattr(self,'current_world_id',None)
        if observer is None:raise RuntimeError('CURRENT_WORLD_ID_PROVIDER_UNAVAILABLE')
        if observer()!=self.world.id:raise RuntimeError('CARLA_WORLD_CHANGED')

    def _project_selected_surface(self, clicked, record):
        """Resolve CARLA surface Z without changing the selected XY.

        Use the near ray first to avoid an unrelated overhead surface. An RViz
        click may carry Z=0 even on an elevated CARLA map, so a long ray is a
        compatibility fallback, not a reason to move the person's XY.
        """
        rays = (
            ('NEAR_RVIZ_Z', NEAR_GROUND_RAY_START_ABOVE_M,
             NEAR_GROUND_RAY_LENGTH_M),
            ('FALLBACK', FALLBACK_GROUND_RAY_START_ABOVE_M,
             FALLBACK_GROUND_RAY_LENGTH_M),
        )
        for source, offset, length in rays:
            try:
                hit = self.world.ground_projection(
                    self.carla.Location(clicked.x, clicked.y, clicked.z + offset),
                    length,
                )
            except RuntimeError as error:
                record(result='GROUND_HEIGHT_QUERY_FAILED',ray_source=source,reason=str(error))
                raise RuntimeError('PICKUP_GROUND_HEIGHT_QUERY_FAILED') from error
            if hit is None:
                continue
            label = _hit_label(hit)
            z = float(hit.location.z)
            if not math.isfinite(z):
                record(result='REJECTED', reason='PICKUP_GROUND_HEIGHT_NONFINITE',
                       ray_source=source, surface_z=z, surface_label=label)
                raise RuntimeError('PICKUP_GROUND_HEIGHT_NONFINITE')
            if label.lower() in NON_GROUND_LABELS:
                # Do not fall through to a deeper surface when a non-ground
                # object already occupies the user's exact selected XY.
                record(result='REJECTED', reason='PICKUP_SURFACE_NOT_GROUND',
                       ray_source=source, surface_z=z, surface_label=label)
                raise RuntimeError('PICKUP_SURFACE_NOT_GROUND: ' + label)
            return z, label, source
        record(result='GROUND_HEIGHT_UNAVAILABLE')
        raise RuntimeError('PICKUP_GROUND_HEIGHT_UNAVAILABLE')

    def spawn_stationary(self,request,scope,*,cancelled=None):
        if self.spawn_site_provider is None and not getattr(self,'use_mapped_sidewalk',False):raise RuntimeError('VERIFIED_STATIONARY_SPAWN_SITE_PROVIDER_UNAVAILABLE')
        self._current_world()
        if (scope.session_id,scope.world_id,scope.ego_id,scope.epoch)!=(self.session,self.world.id,self.ego.id,self.epoch):raise RuntimeError('SPAWN_SCOPE_CHANGED')
        requested=tuple(request['pickup'][k]for k in ('x','y','z'))
        if not all(isinstance(value,(int,float)) and math.isfinite(value) for value in requested):
            raise RuntimeError('PICKUP_COORDINATES_NONFINITE')
        requested=xyz(requested)
        mapped=getattr(self,'use_mapped_sidewalk',False)
        positions=[]
        def record(**row):
            row.update(request_id=scope.request_id,world_id=self.world.id,ego_id=self.ego.id,
                       epoch=scope.epoch,requested_map=requested,wall=time.time())
            with (self.directory/'spawn-attempts.jsonl').open('a')as stream:stream.write(json.dumps(row)+'\n')
            print(json.dumps(dict(event='stationary_npc_spawn',**row)),flush=True)
        if mapped:
            # Trust the user's selected XY. Only resolve its vertical ground
            # coordinate; do not require a Lanelet/CARLA sidewalk label or
            # move the actor to a nearby navigation sample.
            import threading
            from geometry_msgs.msg import Pose
            from autoware_carla_interface.modules.carla_utils import ros_pose_to_carla_transform
            cancelled=cancelled if cancelled is not None else threading.Event()
            if cancelled.is_set():
                raise RuntimeError('USER_CANCELLED')
            clicked=self.carla.Location(x=requested[0],y=-requested[1],z=requested[2])
            surface_z, surface_label, ray_source = self._project_selected_surface(
                clicked, record)
            # Keep the existing spawn origin calculation; 0.93 is not a
            # generic CARLA offset and must be calibrated against this asset.
            position=(requested[0],requested[1],surface_z+STATIONARY_WALKER_CAPSULE_HALF_HEIGHT_M)
            surface_map=(requested[0],requested[1],surface_z)
            ego=self.ego.get_location()
            # Keep the existing proximity reference independent of spawn height.
            proximity=(requested[0],requested[1],surface_z+0.1)
            if math.dist(proximity,(ego.x,-ego.y,ego.z))<3.:
                record(result='REJECTED',reason='PICKUP_TOO_CLOSE_TO_EGO',surface_z=surface_z,
                       surface_label=surface_label, ray_source=ray_source)
                raise RuntimeError('PICKUP_TOO_CLOSE_TO_EGO_FOR_NPC')
            pickup=Pose()
            for key in ('x','y','z'):setattr(pickup.position,key,float(request['pickup'][key]))
            for key in ('qx','qy','qz','qw'):setattr(pickup.orientation,{'qx':'x','qy':'y','qz':'z','qw':'w'}[key],float(request['pickup'][key]))
            heading=ros_pose_to_carla_transform(pickup).rotation.yaw
            if not math.isfinite(heading):
                record(result='REJECTED', reason='PICKUP_HEADING_NONFINITE')
                raise RuntimeError('PICKUP_HEADING_NONFINITE')
            positions=[(position,heading,surface_map)]
            record(result='GROUND_HEIGHT_CONFIRMED',surface_z=surface_z,
                   surface_label=surface_label,ray_source=ray_source,
                   requested_z=requested[2],surface_map=surface_map,
                   actor_origin_map=position,
                   blueprint=STATIONARY_WALKER_BLUEPRINT,
                   capsule_half_height_m=STATIONARY_WALKER_CAPSULE_HALF_HEIGHT_M,
                   placement='EXACT_USER_SELECTED_XY_CAPSULE_CENTRE_HEIGHT')
        else:
            proof=self.spawn_site_provider(requested,scope)
            if not isinstance(proof,StationarySpawnSite)or proof.scope!=scope or proof.requested_map!=requested:raise RuntimeError('SPAWN_SITE_CONTEXT_MISMATCH')
            if proof.issues or not all((proof.surface_source,proof.walker_shape_source,proof.scene_source)):raise RuntimeError('SPAWN_SITE_GEOMETRY_UNCONFIRMED')
            if not 0<=time.monotonic()-proof.observed_at<1.:raise RuntimeError('SPAWN_SITE_STALE')
            position=xyz(proof.actor_origin_map)
            if math.dist(position[:2],requested[:2])>1e-4:raise RuntimeError('EXACT_PICKUP_XY_REQUIRED')
            # Z may be a validated ground/capsule-origin conversion; never invent it.
            positions=[(position,None,None)]
        for position,heading,surface_map in positions:
            with self.scope()as safety:
                self.check(safety)  # Existing physical STOP/epoch/brake checks.
                if mapped and cancelled.is_set():raise RuntimeError('USER_CANCELLED')
                bp=self.world.get_blueprint_library().find(STATIONARY_WALKER_BLUEPRINT)
                if not bp.has_attribute('role_name'):raise RuntimeError('NPC_OWNERSHIP_TAG_UNSUPPORTED')
                bp.set_attribute('role_name',self.owner_tag(scope.request_id))
                snapshot=self.world.get_snapshot()
                if snapshot.frame<=0:raise RuntimeError('CARLA_ACTOR_SNAPSHOT_NOT_READY')
                if any(a.attributes.get('role_name')==self.owner_tag(scope.request_id) for a in self.world.get_actors().filter('walker.pedestrian.*')):
                    raise RuntimeError('REQUEST_TAG_ALREADY_EXISTS_RECONCILE_WITHOUT_DUPLICATE_SPAWN')
                statefile=self.directory/'npc-state.json'
                saved=json.loads(statefile.read_text())if statefile.exists()else {}
                seen=saved.get('seen',{})
                if scope.request_id in seen and seen[scope.request_id]!=request:raise RuntimeError('PERSISTED_REQUEST_CONFLICT')
                seen[scope.request_id]=request
                if saved.get('current',{} )and saved['current'].get('state')in ('SPAWN_OUTCOME_UNCONFIRMED','STATIONARY_SPAWN_PENDING') and saved['current'].get('actor_id')is None:
                    raise RuntimeError('SPAWN_OUTCOME_UNCONFIRMED_RECONCILE_BEFORE_RETRY')
                transform=self.carla.Transform(self.carla.Location(position[0],-position[1],position[2]))
                if mapped:
                    transform.rotation.yaw=heading
                    # Distinguish the ground point from the centre-origin pose
                    # in the persisted pending state for postmortem debugging.
                    self.persist(dict(request_id=scope.request_id,mission_id=scope.mission_id,actor_id=None,
                        state='STATIONARY_SPAWN_PENDING',flow='STATIONARY_VIRTUAL',request=request,
                        actor_origin_map=position,ground_surface_map=surface_map),seen)
                    try:
                        # try_spawn_actor hides RuntimeError's reason. The same
                        # CARLA spawn RPC with its error preserved distinguishes a
                        # confirmed collision from a transport/unknown outcome.
                        actor=self.world.spawn_actor(bp,transform)
                        if actor is None:raise RuntimeError('CARLA spawn returned no actor without a rejection reason')
                    except RuntimeError as error:
                        record(result='REJECTED',actor_origin_map=position,reason=str(error))
                        if 'collision at spawn position'in str(error).lower():
                            self.persist(None,seen)
                            continue
                        self.persist(dict(request_id=scope.request_id,mission_id=scope.mission_id,actor_id=None,
                            state='SPAWN_OUTCOME_UNCONFIRMED',reason=str(error),request=request),seen)
                        raise RuntimeError('STATIONARY_NPC_SPAWN_OUTCOME_UNCONFIRMED: '+str(error))from error
                else:
                    actor=self.world.try_spawn_actor(bp,transform)
                    if actor is None:raise RuntimeError('STATIONARY_NPC_SPAWN_COLLISION_OR_FAILURE')
                self.owned[str(actor.id)]=dict(request_id=scope.request_id,role=self.owner_tag(scope.request_id),type_id=actor.type_id)
                if getattr(self,'use_mapped_sidewalk',False):self.owned[str(actor.id)].update(
                    # Preserve resolved_pickup()'s existing contract for its
                    # callers; never silently change its Z from origin to ground.
                    resolved_pickup_map=position,
                    actor_origin_map=position,
                    ground_surface_map=surface_map,
                    spawn_surface='CLICKED_GROUND_HEIGHT')
                # Persist identity before another RPC: unknown outcome cannot retry.
                self.persist(dict(request_id=scope.request_id,mission_id=scope.mission_id,actor_id=actor.id,state='STATIONARY_SPAWN_PENDING',flow='STATIONARY_VIRTUAL',request=request),seen)
                try:
                    actor.apply_control(self.carla.WalkerControl(speed=0.))
                except Exception as error:
                    # This is a created actor, not a failed spawn. Retain its
                    # persisted ID; the caller must reconcile before retrying.
                    if mapped:
                        record(result='ACTOR_CREATED_CONTROL_FAILED',actor_id=actor.id,
                               actor_origin_map=position,reason=repr(error))
                    raise
            if mapped:
                # Observation may wait for the bridge's next tick. The actor's
                # identity is durable and the Coordinator lock is already free.
                record(result='API_RETURNED_ACTOR',actor_id=actor.id,
                       actor_origin_map=position,ground_surface_map=surface_map,
                       **_spawn_height_observation(self.world,actor,snapshot.frame,surface_map[2]))
            return actor.id
        if mapped:
            raise RuntimeError('STATIONARY_NPC_CLICKED_LOCATION_SPAWN_COLLISION')
        raise RuntimeError('STATIONARY_NPC_SPAWN_COLLISION_OR_FAILURE')

    def resolved_pickup(self,ident,key):
        """Existing behaviour: CARLA actor origin in map coordinates (not feet)."""
        record=self.owned.get(str(ident))or{}
        if record.get('request_id')!=key:raise RuntimeError('FOREIGN_NPC_OWNERSHIP')
        return record.get('resolved_pickup_map')

    def resolved_pickup_ground(self,ident,key):
        """Actual projected ground point (if mapped); not the walker origin."""
        record=self.owned.get(str(ident))or{}
        if record.get('request_id')!=key:raise RuntimeError('FOREIGN_NPC_OWNERSHIP')
        return record.get('ground_surface_map')

    def sample_owned(self,ident,key):
        self._current_world()
        record=self.owned.get(str(ident))or self.removed.get(str(ident))
        if not record or record['request_id']!=key:raise RuntimeError('FOREIGN_NPC_OWNERSHIP')
        snapshot=self.world.get_snapshot();actor=self.world.get_actor(ident);row=snapshot.find(ident)
        if actor is not None and (actor.type_id!=record['type_id']or actor.attributes.get('role_name')!=record['role']):raise RuntimeError('NPC_ACTOR_ID_REUSED')
        if actor is None and row is None:return NpcObservation(ident,self.world.id,snapshot.frame,time.monotonic(),None,0.,False,'CARLA_SNAPSHOT_OWNED_ACTOR_ABSENT')
        if actor is None or row is None:raise RuntimeError('ACTOR_SNAPSHOT_PRESENCE_DISAGREES')
        p=row.get_transform().location;v=row.get_velocity()
        return NpcObservation(ident,self.world.id,snapshot.frame,time.monotonic(),(p.x,-p.y,p.z),math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z),True,'CARLA_SAME_FRAME_STATIONARY_NPC')

    def destroy_owned(self,ident,key):
        self._current_world()
        actor=self._actor(ident,key)
        if actor is None:raise RuntimeError('NPC_GONE_BEFORE_OWNED_REMOVE_COMMAND')
        record=dict(self.owned[str(ident)])
        if not actor.destroy():raise RuntimeError('OWNED_NPC_DESTROY_FAILED_OR_UNKNOWN')
        self.removed[str(ident)]=record;self.owned.pop(str(ident))
        # Success is not inferred here; the next fresh snapshot must be absent.

    def walk(self,*args,**kwargs):raise RuntimeError('STATIONARY_VIRTUAL_FLOW_NEVER_WALKS')
    def plan_approach(self,*args,**kwargs):raise RuntimeError('STATIONARY_VIRTUAL_FLOW_HAS_NO_DOOR_APPROACH')
