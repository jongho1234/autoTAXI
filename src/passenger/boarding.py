"""Stationary-only NPC/door transaction. No Route, Drive or Coordinator writes."""
from .door_controller import DoorState


class StationaryBoarding:
    def __init__(self, npc, door, *, validate_site, status=lambda _: None):
        self.npc, self.door = npc, door
        self.validate_site, self.status = validate_site, status

    def prepare_final_approach(self,request_id,candidate,binding,planner,cancelled):
        """Read-only stage-two gate; never opens a door or walks a passenger.

        The first NavMesh stage must have physically reached its waiting point.
        After the normal OPEN transaction, the future executor may request this
        fresh plan. A plan is not a walk-complete or boarding-complete event.
        """
        from .final_approach import FinalApproachResult
        def blocked(reason):return FinalApproachResult(binding,'FINAL_APPROACH_UNCONFIRMED',reason)
        if cancelled.is_set():return blocked('USER_CANCELLED')
        site=self.validate_site()
        if not isinstance(site,dict)or site.get('state')!='SHOULDER_BODY_CONFIRMED':
            return blocked('SHOULDER_STOP_UNCONFIRMED')
        observed=self.door.get_door_state()
        if not observed.confirmed or observed.state!=DoorState.OPEN:
            return blocked('DOOR_STATE_UNCONFIRMED_OR_NOT_OPEN')
        return self.npc.prepare_final_approach(request_id,candidate,binding,planner,cancelled)

    def run(self, request_id, cancelled):
        """Providers must supply actual site/stop/door evidence, never booleans.

        This does not fake PassengerWorkflow.arrived(): the full mission owns
        its route/epoch and must call this transaction only after real arrival.
        """
        result = dict(request_id=request_id, state='BOARDING_HOLD',
                      departure_authorized=False, animation_verified=False)
        def emit(state, **fields):
            result.update(state=state, **fields)
            self.status(dict(result))
            return dict(result)
        try:
            if cancelled.is_set():raise RuntimeError('USER_CANCELLED')
            current = self.npc.current
            if not current or current['request_id'] != request_id or current['state'] not in ('SPAWNED','APPROACH_BLOCKED'):
                raise RuntimeError('NO_APPROACHABLE_PASSENGER')
            site = self.validate_site()
            if not isinstance(site, dict) or site.get('state') != 'SHOULDER_BODY_CONFIRMED':
                raise RuntimeError('SHOULDER_STOP_UNCONFIRMED')
            emit('OPENING', site=site)
            opened = self.door.open_rear_right_door()
            if not opened.confirmed or opened.state != DoorState.OPEN:
                raise RuntimeError('DOOR_STATE_UNCONFIRMED: '+opened.reason)
            if cancelled.is_set():raise RuntimeError('USER_CANCELLED')
            emit('APPROACHING')
            approach = self.npc.approach(request_id, cancelled)
            if cancelled.is_set():raise RuntimeError('USER_CANCELLED')
            if approach['state'] != 'APPROACHED_WAITING_DOOR_CHECK':
                raise RuntimeError(approach.get('reason','NPC_APPROACH_NOT_COMPLETE'))
            # Repeat full site and fresh DoorController checks before removing
            # the owned walker. A prior open command is not open-state evidence.
            site = self.validate_site()
            if site.get('state') != 'SHOULDER_BODY_CONFIRMED':raise RuntimeError('SHOULDER_STOP_UNCONFIRMED')
            boarded = self.npc.virtual_board(request_id, self.door)
            emit('VIRTUAL_ONBOARD', representation=boarded['representation'])
            closed = self.door.close_rear_right_door()
            if not closed.confirmed or closed.state != DoorState.CLOSED:
                raise RuntimeError('DOOR_STATE_UNCONFIRMED: '+closed.reason)
            return emit('VIRTUAL_BOARDING_COMPLETE_HOLD', door_state='CLOSED')
        except Exception as error:
            current = self.npc.current
            if current and current['request_id'] == request_id and current.get('actor_id') is not None:
                self.npc.backend.stop_owned(current['actor_id'], request_id)
                if cancelled.is_set():self.npc.cleanup(request_id)
            # Do not force a close across a pedestrian or assume departure is
            # safe. Cleanup/close must pass the same real clearance checks.
            return emit('BOARDING_BLOCKED_HOLD', reason=str(error))
