"""V4 passenger choreography. Never owns a Route or issues Drive."""
from contextlib import contextmanager
from dataclasses import replace
import math
import time

from passenger.door_safety import CoordinatorDoorScope
from passenger.timed_carla_door import DoorCommandDeferred, DoorState, TimedCarlaDoor

DRIVE_INTERLOCK = 'passenger-rr-door-open'


def dropoff_route_handoff(state, generation, previous_uuid, observed_uuid, *, changed_only=False):
    ownership = state.get('route_ownership') or {}
    lease = ownership.get('lease') or {}
    if (lease.get('phase') != 'ACTIVE' or lease.get('family') != 'normal'
            or lease.get('epoch') != state['epoch'] or lease.get('generation') != generation
            or not previous_uuid or not observed_uuid or previous_uuid == observed_uuid
            or not any(bytes.fromhex(observed_uuid))):
        return 'REJECTED'

    def same_scope(receipt):
        return all(receipt.get(key) == lease.get(key) for key in ('mission_id', 'generation', 'epoch'))

    pending = ownership.get('pending') or ownership.get('awaiting_route')
    if pending and same_scope(pending) and pending.get('revision') == lease['revision']:
        pending_uuid = pending.get('observed_uuid') or pending.get('expected_uuid')
        if pending_uuid and bytes(pending_uuid).hex() != observed_uuid:
            return 'REJECTED'
        return 'WAITING'
    if bytes(ownership.get('route_uuid') or []).hex() != observed_uuid:
        return 'REJECTED'

    target, revision = observed_uuid, lease['revision']
    history = ownership.get('history', [])
    for index in range(len(history)-1, -1, -1):
        receipt = history[index]
        if (not same_scope(receipt) or receipt.get('revision') != revision
                or receipt.get('outcome') != 'ACCEPTED' or receipt.get('current') is not True
                or bytes(receipt.get('observed_uuid') or []).hex() != target):
            break
        if revision == lease['revision'] and receipt.get('goal_fingerprint') != lease.get('goal_fingerprint'):
            break
        source_uuid = bytes(receipt.get('source_uuid') or [])
        if receipt['action'] == 'change' and receipt.get('normal_change_segments'):
            if changed_only and source_uuid.hex() == previous_uuid:
                return 'ACCEPTED'
            target, revision = source_uuid.hex(), revision-1
            continue
        if receipt['action'] != 'set' or changed_only:
            break
        if source_uuid.hex() == previous_uuid:
            return 'ACCEPTED'
        if source_uuid and not any(source_uuid) and index:
            clear_index, clear_revision = index - 1, revision - 1
            prior = history[clear_index]
            # An explicitly rejected set with no observed Route does not
            # change the C → clear → D ownership chain for the same Goal.
            if (clear_index and same_scope(prior) and prior.get('family') == receipt.get('family')
                    and prior.get('action') == 'set' and prior.get('outcome') == 'REJECTED'
                    and prior.get('current') is True and prior.get('revision') == clear_revision
                    and not prior.get('observed_uuid')
                    and prior.get('source_uuid') == receipt.get('source_uuid')
                    and prior.get('goal_fingerprint') == receipt.get('goal_fingerprint')):
                clear_index -= 1
                clear_revision -= 1
            clear = history[clear_index]
            if (clear.get('action') == 'clear' and same_scope(clear)
                    and clear.get('family') == receipt.get('family')
                    and clear.get('outcome') == 'ACCEPTED' and clear.get('current') is True
                    and clear.get('revision') == clear_revision
                    and bytes(clear.get('source_uuid') or []).hex() == previous_uuid):
                return 'ACCEPTED'
        break
    return 'REJECTED'


class PassengerDoorSequence:
    def __init__(self, manager, data, frame):
        import carla
        self.m = manager
        self.data = data
        self.leg = manager.passenger_leg
        self.scope = manager.passenger_scope
        self.guard = manager.log_dir / DRIVE_INTERLOCK
        self.route_uuid = manager.passenger_route_uuid
        self.last_sim = frame['sim_time']
        self.deadline = time.monotonic() + 35.
        self.stage = 'opening'
        self.vehicle = frame['world'].get_actor(frame['ego_id'])
        self.origin = self.vehicle.get_transform()
        self.close_attempted = False
        if (self.vehicle.type_id != 'vehicle.ford.crown'
                or self.vehicle.attributes.get('role_name') != 'ego_vehicle'
                or self.vehicle.attributes.get('has_dynamic_doors', '').lower() != 'true'):
            raise RuntimeError('RR_DOOR_UNSUPPORTED')
        self.door = TimedCarlaDoor(self.vehicle, carla.VehicleDoor.RR, self.command_scope)
        self.owns_guard = False

    def log(self, stage, **fields):
        self.m.log('passenger_rr_door', request_id=self.data['request_id'],
                   leg=self.leg, stage=stage, sim=self.last_sim, **fields)

    def verify_identity(self):
        world = self.m.client.get_world()
        if world.id != self.scope.world_id:
            raise RuntimeError('RR_DOOR_WORLD_CHANGED')
        egos = [actor for actor in world.get_actors().filter('vehicle.*')
                if actor.attributes.get('role_name') == 'ego_vehicle']
        if len(egos) != 1 or egos[0].id != self.vehicle.id:
            raise RuntimeError('RR_DOOR_EGO_CHANGED')

    def verify_stationary(self, frame):
        self.verify_identity()
        pose = self.vehicle.get_transform()
        angular = max(abs(math.remainder(getattr(pose.rotation, field) -
                           getattr(self.origin.rotation, field), 360.))
                      for field in ('yaw', 'pitch', 'roll'))
        displacement = pose.location.distance(self.origin.location)
        if (abs(frame['speed_mps']) >= .05 or displacement > .05 or angular > 1.):
            self.log('EGO_MOTION_DURING_DOOR', displacement_m=displacement,
                     angular_deg=angular, speed_mps=frame['speed_mps'])
            raise RuntimeError('EGO_MOTION_DURING_DOOR')

    def check_nearby_actors(self):
        # Conservative exclusion around the right side. This checks nearby
        # dynamic actors, not the door's static collision mesh or latch.
        import carla
        box = self.vehicle.bounding_box
        pose = self.vehicle.get_transform()
        center = pose.transform(carla.Location(x=box.location.x-box.extent.x*.4,
                                                 y=box.location.y+box.extent.y+.65))
        world = self.vehicle.get_world()
        for actor in world.get_actors():
            if actor.id == self.vehicle.id or not actor.type_id.startswith(('vehicle.', 'walker.', 'static.prop.')):
                continue
            extent = actor.bounding_box.extent
            radius = math.hypot(extent.x, extent.y)
            if center.distance(actor.get_location()) <= 1.35 + radius:
                self.log('RR_DOOR_NEARBY_ACTOR', actor=actor.id, type=actor.type_id)
                raise RuntimeError('RR_DOOR_NEARBY_ACTOR')

    @contextmanager
    def command_scope(self, opening):
        frame = self.m.passenger_frame()
        self.verify_identity()
        if opening:
            self.verify_stationary(frame)
        self.check_nearby_actors()
        with self.m.mode_coordinator.locked() as state:
            active = self.m.passenger_port.request
            epoch = self.m.passenger_expected_epoch
            if opening and (not active or active['request_id'] != self.data['request_id']
                            or frame['route_uuid'] != self.route_uuid):
                raise RuntimeError('RR_DOOR_OPEN_SCOPE_CHANGED')
            odom = frame.get('stop_odom')
            if (state['state'] != 'HOLD' or not state['confirmed'] or state['pending']
                    or (opening and state['epoch'] != epoch) or not frame['stable_stop']
                    or not 0 <= time.monotonic()-frame['received_at'] < 1.
                    or not odom or abs(odom[0].twist.twist.linear.x) >= .05
                    or frame['control']['brake'] < .5 or abs(frame['control']['throttle']) > 1e-6):
                raise DoorCommandDeferred(
                    'RR_DOOR_REQUIRES_FRESH_CONFIRMED_HOLD',
                    dict(frame=frame['frame'],carla_speed=frame['speed_mps'],
                         odom_speed=odom[0].twist.twist.linear.x if odom else None,
                         brake=frame['control']['brake'],throttle=frame['control']['throttle'],
                         stable_stop=frame['stable_stop'],hold=state['state'],
                         hold_confirmed=state['confirmed'],pending=bool(state['pending'])))
            if opening:
                with self.guard.open('x') as stream:
                    stream.write(self.data['request_id'] + '\n')
                self.owns_guard = True
            yield frame['sim_time']

    def start(self):
        self.door.open_rear_right_door()
        self.log('OPENING', evidence='RPC_RETURNED')

    def close(self):
        try:
            self.door.close_rear_right_door()
        except DoorCommandDeferred:
            raise
        except Exception:
            self.close_attempted = True
            raise
        self.close_attempted = True
        self.log('CLOSING', evidence='RPC_RETURNED')

    def spawn_dropoff(self, frame):
        import carla
        from passenger.virtual_carla_npc import CarlaStationaryNpcBackend
        box = self.vehicle.bounding_box
        # Far enough outboard to retain the existing 3 m Ego exclusion and
        # leave the door sweep free. One location only; no relocation fallback.
        target = self.vehicle.get_transform().transform(carla.Location(
            x=box.location.x-box.extent.x*.45, y=max(3.45,box.location.y+box.extent.y+2.5)))
        key = self.scope.request_id + ':dropoff'
        self.drop_scope = replace(self.m.passenger_scope, request_id=key)
        self.drop_request = dict(self.data, request_id=key,
            pickup=dict(x=target.x,y=-target.y,z=target.z,qx=0.,qy=0.,qz=0.,qw=1.))
        self.drop_backend = CarlaStationaryNpcBackend(
            frame['world'],self.vehicle,
            safety_scope=CoordinatorDoorScope(self.m.mode_coordinator,self.m.passenger_stop_safety),
            session_id=self.drop_scope.session_id,epoch=self.drop_scope.epoch,
            directory=self.m.log_dir/'passenger-dropoff-npc',
            current_world_id=lambda:self.m.client.get_world().id,use_mapped_sidewalk=True)
        self.drop_backend.restore()
        if self.drop_backend.owned:
            raise RuntimeError('DROPOFF_NPC_REGISTRY_NOT_EMPTY')
        try:
            self.drop_actor = self.drop_backend.spawn_stationary(self.drop_request,self.drop_scope,
                cancelled=self.m.passenger_search_cancel)
        except RuntimeError as error:
            if str(error)!='NPC_REQUIRES_FRESH_BRAKED_HOLD':
                raise
            # spawn_stationary checks the same locked HOLD/physical-stop
            # evidence immediately before any spawn RPC or pending-state write.
            # A missing/renewing stable-stop window is therefore safe to retry:
            # leave the door sequence in wait_open and keep HOLD until a later
            # tick supplies fresh evidence or the existing sequence deadline.
            observation=getattr(error,'observation',None) or dict(
                frame=frame.get('frame'),carla_speed=frame.get('speed_mps'),
                brake=(frame.get('control') or {}).get('brake'),
                throttle=(frame.get('control') or {}).get('throttle'),
                stable_stop=frame.get('stable_stop'),
                hold='HOLD_RECHECK_REQUIRED')
            raise DoorCommandDeferred(str(error),observation) from error
        self.log('DROPOFF_NPC_SPAWNED', actor=self.drop_actor)

    def remove(self, frame):
        m = self.m
        pickup = self.leg == 'pickup'
        backend, actor, scope, request = ((m.passenger_backend,m.passenger_actor_id,m.passenger_scope,self.data)
            if pickup else (self.drop_backend,self.drop_actor,self.drop_scope,self.drop_request))
        with backend.scope() as safety:
            backend.epoch = scope.epoch
            backend.initial = self.origin
            try:
                backend.check(safety)
            except RuntimeError as error:
                if str(error)!='NPC_REQUIRES_FRESH_BRAKED_HOLD':
                    raise
                # No destroy RPC has been issued. Keep all checks and wait
                # for fresh paired CARLA/odometry evidence on the next tick.
                raise DoorCommandDeferred(str(error),dict(
                    frame=safety.frame,carla_speed=safety.speed_mps,
                    odom_speed=safety.odom_speed_mps,brake=safety.brake,
                    throttle=safety.throttle,stable_stop=safety.physical_stop_confirmed,
                    hold=safety.coordinator_state,hold_confirmed=safety.hold_confirmed,
                    pending=safety.pending_requests)) from error
            observed = backend.sample_owned(actor,scope.request_id)
            if not observed.exists or abs(observed.speed_mps) >= .1:
                raise RuntimeError('STATIONARY_OWNED_NPC_NOT_AVAILABLE')
            if pickup and math.dist(frame['origin_map'],observed.position_map)>m.passenger_settings.max_board_distance_m:
                raise RuntimeError('Actual NPC distance exceeds 50m')
            backend.destroy_owned(actor,scope.request_id)
            backend.persist(dict(request_id=scope.request_id,actor_id=actor,state='DOOR_SEQUENCE_REMOVE_PENDING'),
                            {scope.request_id:request})
            record = dict(backend.removed[str(actor)])
        if pickup:
            m.passenger_removal_accepted=True
        self.removal = m.passenger_door_executor.submit(m.confirm_passenger_removal,scope,actor,record,
            max(frame['frame'],frame['world'].get_snapshot().frame),time.monotonic()+5.)
        self.log('NPC_REMOVAL_REQUEST_ACCEPTED',actor=actor)

    def tick(self, frame, *, route_ready=True):
        sim_time = frame['sim_time']
        if not math.isfinite(sim_time) or sim_time < self.last_sim:
            raise RuntimeError('RR_DOOR_SIM_CLOCK_INVALID')
        self.last_sim = sim_time
        # Route preparation may take longer than the door choreography.
        # Keep the closed-door Drive interlock until the owned D Route is ready.
        if self.stage != 'pickup_closed' and time.monotonic() >= self.deadline:
            raise RuntimeError('RR_DOOR_SEQUENCE_TIMED_OUT')
        self.verify_stationary(frame)
        status = self.door.get_door_state(self.last_sim)
        if self.stage == 'opening' and status.state == DoorState.OPEN:
            self.log('OPEN', evidence=status.evidence, physically_confirmed=False)
            self.until = self.last_sim+3.
            self.stage = 'wait_open'
        elif self.stage == 'wait_open' and self.last_sim >= self.until:
            if self.leg == 'pickup':
                self.remove(frame)
                self.stage = 'pickup_removed'
            elif self.leg == 'waypoint':
                # A waypoint is a courtesy stop only: never create, remove,
                # board, or alight an NPC here.
                self.close()
                self.stage = 'closing'
            else:
                self.spawn_dropoff(frame)
                self.until = self.last_sim+3.
                self.stage = 'dropoff_spawned'
        elif self.stage == 'pickup_removed' and self.removal.done():
            self.removal.result()
            if not getattr(self.m,'passenger_onboard',False):
                self.m.passenger_backend.persist(dict(request_id=self.scope.request_id,
                    actor_id=None,state='VIRTUAL_ONBOARD',npc_removal_confirmed=True),
                    {self.scope.request_id:self.data})
                self.m.passenger_actor_id=None
                self.m.passenger_onboard=True
            self.close()
            self.stage = 'closing'
        elif self.stage == 'dropoff_spawned' and self.last_sim>=self.until:
            self.close()
            self.stage = 'closing'
        elif self.stage == 'closing' and status.state == DoorState.CLOSED:
            self.log('CLOSED',evidence=status.evidence,physically_confirmed=False)
            if self.leg == 'dropoff':
                self.remove(frame)
                self.stage = 'dropoff_removed'
            elif self.leg == 'waypoint':
                self.finish()
                return True
            elif route_ready:
                self.finish()
                return True
            else:
                self.stage = 'pickup_closed'
                self.log('WAITING_OWNED_D_ROUTE',evidence='DOOR_SETTLING_ELAPSED')
        elif self.stage == 'pickup_closed' and route_ready:
            self.finish()
            return True
        elif self.stage == 'dropoff_removed' and self.removal.done():
            self.removal.result()
            self.drop_backend.persist(None,{})
            self.finish()
            return True
        return False

    def finish(self):
        if self.owns_guard:
            self.guard.unlink()
            self.owns_guard = False

    def cancel(self, frame):
        self.verify_identity()
        if not self.owns_guard:
            return True
        if self.door.status.state == DoorState.ERROR and self.close_attempted:
            raise RuntimeError('RR_DOOR_CLOSE_OUTCOME_UNCONFIRMED')
        if not self.close_attempted:
            self.close()
            return False
        status=self.door.get_door_state(frame['sim_time'])
        if status.state != DoorState.CLOSED:
            return False
        if hasattr(self,'drop_actor') and not hasattr(self,'removal'):
            self.remove(frame)
            return False
        if hasattr(self,'removal'):
            if not self.removal.done():
                return False
            self.removal.result()
            if self.leg == 'dropoff':
                self.drop_backend.persist(None,{})
            else:
                self.m.passenger_actor_id=None
                self.m.passenger_backend.persist(None,{})
        self.finish()
        return True
