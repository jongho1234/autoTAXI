"""Rear-right CARLA door commands, independently gated and observation-bound.

There is deliberately no Drive/route/Coordinator writer here. A future Passenger
Manager MUST call assert_departure_allowed() and its normal admission checks.
The safety_scope supplied by that integration must hold the Coordinator command
lock across validation and the short CARLA call. Merely sleeping after a command
never constitutes door-state evidence.
"""
from dataclasses import dataclass, replace
from enum import Enum
import math
import threading
import time
import uuid
from typing import Callable, ContextManager


class DoorState(str, Enum):
    OPEN = 'OPEN'
    CLOSED = 'CLOSED'
    UNCONFIRMED = 'DOOR_STATE_UNCONFIRMED'


@dataclass(frozen=True)
class DoorSafety:
    """Fresh evidence supplied by the existing stop/scene observation adapter.

    IDs and epoch are fixed to this controller instance. Clearance must be
    independently checked for the opening sweep OR closing pinch zone; neither
    a CARLA blueprint flag nor zero speed proves that clearance.
    """
    session_id: str
    world_id: int
    actor_id: int
    epoch: int
    frame: int
    observed_at: float
    coordinator_state: str = 'UNKNOWN'
    hold_confirmed: bool = False
    pending_requests: bool = True
    stop_mode_confirmed: bool = False
    physical_stop_confirmed: bool = False
    speed_mps: float = math.inf
    odom_speed_mps: float = math.inf
    brake: float = 0.
    throttle: float = 1.
    clearance_verified: bool = False
    clearance_source: str = ''


@dataclass(frozen=True)
class DoorObservation:
    """Actual RR observation, never inferred from command completion.

    The provider is trusted instrumentation, not an unvalidated ROS boolean.
    command_id must identify the operation observed; frame/time must be newer
    than that operation. No production observer exists in CARLA's Python API.
    """
    state: DoorState
    session_id: str
    world_id: int
    actor_id: int
    command_id: str
    frame: int
    observed_at: float
    source: str
    door: str = 'RR'


@dataclass(frozen=True)
class DoorResult:
    state: DoorState = DoorState.UNCONFIRMED
    operation: str = 'IDLE'
    command_id: str | None = None
    command_attempted: bool = False
    api_call_returned: bool = False
    confirmed: bool = False
    reason: str = 'DOOR_STATE_UNCONFIRMED'
    departure_allowed: bool = False


class DoorController:
    def __init__(self, vehicle, *, rear_right_door, session_id: str, world_id: int,
                 epoch: int, safety_scope: Callable[[], ContextManager[DoorSafety]],
                 observer: Callable[[str, int, float], DoorObservation | None] | None = None,
                 vehicle_door_type=None,
                 timeout_s=5., evidence_timeout_s=1., poll_s=.05,
                 clock=time.monotonic, sleep=time.sleep):
        if not session_id or not callable(safety_scope):
            raise ValueError('session and atomic safety scope required')
        for value in (timeout_s, evidence_timeout_s, poll_s):
            if not math.isfinite(value) or value <= 0:
                raise ValueError('finite positive time bounds required')
        self.vehicle = vehicle
        self.rr = rear_right_door
        if vehicle_door_type is None:
            import carla
            vehicle_door_type = carla.VehicleDoor
        # String 'RR' happens to look identical but is not accepted by CARLA's
        # Boost.Python VehicleDoor binding. Tests inject their explicit enum type.
        if not isinstance(self.rr, vehicle_door_type) or self.rr != vehicle_door_type.RR:
            raise ValueError('only an actual VehicleDoor.RR enum is allowed')
        self.session_id, self.world_id, self.epoch = session_id, world_id, epoch
        self.actor_id = vehicle.id
        self.safety_scope, self.observer = safety_scope, observer
        self.timeout_s, self.evidence_timeout_s, self.poll_s = timeout_s, evidence_timeout_s, poll_s
        self.clock, self.sleep = clock, sleep
        self._lock = threading.RLock()
        self._command_lock = threading.Lock()
        self._result = DoorResult()
        self._sent_at = None
        self._sent_frame = None

    def _safety_error(self, s):
        if not isinstance(s, DoorSafety):
            return 'SAFETY_EVIDENCE_MISSING'
        if (s.session_id, s.world_id, s.actor_id, s.epoch) != (
                self.session_id, self.world_id, self.actor_id, self.epoch):
            return 'SESSION_WORLD_ACTOR_OR_EPOCH_CHANGED'
        if not self.vehicle.is_alive or self.vehicle.id != self.actor_id:
            return 'EGO_ACTOR_UNAVAILABLE'
        if self.vehicle.get_world().id != self.world_id:
            return 'WORLD_CHANGED'
        if (self.vehicle.type_id != 'vehicle.ford.crown' or
                self.vehicle.attributes.get('role_name') != 'ego_vehicle'):
            return 'UNEXPECTED_EGO_MODEL_OR_ROLE'
        if str(self.vehicle.attributes.get('has_dynamic_doors', '')).lower() != 'true':
            return 'DYNAMIC_DOORS_UNSUPPORTED'
        age = self.clock()-s.observed_at
        if not math.isfinite(age) or not 0 <= age < self.evidence_timeout_s or s.frame <= 0:
            return 'STOP_EVIDENCE_STALE'
        if s.coordinator_state != 'HOLD' or s.hold_confirmed is not True or s.pending_requests is not False:
            return 'COORDINATOR_HOLD_UNCONFIRMED'
        if s.stop_mode_confirmed is not True or s.physical_stop_confirmed is not True:
            return 'STOP_MODE_OR_PHYSICAL_HOLD_UNCONFIRMED'
        if (not all(math.isfinite(x) for x in (s.speed_mps,s.odom_speed_mps,s.brake,s.throttle)) or
                abs(s.speed_mps) >= .1 or abs(s.odom_speed_mps) >= .1 or s.brake < .5 or abs(s.throttle) > 1e-6):
            return 'EGO_NOT_IN_BRAKED_STOP'
        if s.clearance_verified is not True or not s.clearance_source:
            return 'DOOR_SWEEP_OR_PINCH_CLEARANCE_UNCONFIRMED'
        return None

    def _invalidate(self, reason, operation=None):
        with self._lock:
            self._result = replace(self._result, state=DoorState.UNCONFIRMED,
                                   confirmed=False, reason=reason, departure_allowed=False,
                                   operation=operation or self._result.operation)
            return self._result

    def _observe(self):
        with self._lock:
            result = self._result
            if self.observer is None or self._sent_at is None:
                return self._invalidate('DOOR_STATE_UNCONFIRMED')
            try:
                o = self.observer(result.command_id,self._sent_frame,self._sent_at)
            except Exception as error:
                return self._invalidate('DOOR_OBSERVER_ERROR: '+str(error))
            if not isinstance(o, DoorObservation):
                return self._invalidate('DOOR_STATE_UNCONFIRMED')
            if ((o.session_id,o.world_id,o.actor_id,o.command_id,o.door) !=
                    (self.session_id,self.world_id,self.actor_id,result.command_id,'RR') or
                    not isinstance(o.state, DoorState) or o.state not in (DoorState.OPEN,DoorState.CLOSED) or
                    not o.source or not math.isfinite(o.observed_at) or
                    not self._sent_at <= o.observed_at <= self.clock() or
                    not 0 <= self.clock()-o.observed_at < self.evidence_timeout_s or
                    o.frame <= self._sent_frame):
                return self._invalidate('DOOR_OBSERVATION_STALE_OR_MISMATCHED')
            self._result = replace(result,state=o.state,confirmed=True,
                                   reason='OBSERVED_'+o.state.value,departure_allowed=False)
            return self._result

    def get_door_state(self):
        """Read/refresh observed state. Never emits door, mode or route commands."""
        with self._lock:
            # A failed or superseded transaction cannot be revived by a late observation.
            if self._result.operation in ('FAILED','TIMEOUT','REJECTED'):
                return self._result
            try:
                with self.safety_scope() as evidence:
                    error = self._safety_error(evidence)
                    if error:
                        return self._invalidate(error)
            except Exception as error:
                return self._invalidate('SAFETY_OBSERVATION_ERROR: '+str(error))
            result = self._observe()
            allowed = (result.state == DoorState.CLOSED and result.confirmed and
                       result.api_call_returned and result.operation == 'CONFIRMED')
            self._result = replace(result,departure_allowed=allowed)
            return self._result

    def _command(self, target):
        if not self._command_lock.acquire(blocking=False):
            return DoorResult(operation='REJECTED',reason='DOOR_COMMAND_IN_PROGRESS')
        try:
            # Opening invalidates previous CLOSED proof even if the RPC subsequently fails.
            with self._lock:
                self._sent_at = self._sent_frame = None
                self._result = DoorResult(operation='VALIDATING',command_id=uuid.uuid4().hex)
            try:
                with self.safety_scope() as s:
                    error = self._safety_error(s)
                    if error:
                        return self._invalidate(error,'REJECTED')
                    with self._lock:
                        self._sent_at, self._sent_frame = self.clock(), s.frame
                        self._result = replace(self._result,operation='OPENING' if target==DoorState.OPEN else 'CLOSING',
                                               command_attempted=True)
                    # In production rear_right_door is exactly carla.VehicleDoor.RR.
                    if target == DoorState.OPEN:
                        self.vehicle.open_door(self.rr)
                    else:
                        self.vehicle.close_door(self.rr)
                    with self._lock:
                        self._result = replace(self._result,api_call_returned=True)
            except TimeoutError as error:
                return self._invalidate('DOOR_COMMAND_TIMEOUT: '+str(error),'TIMEOUT')
            except Exception as error:
                # RPC failure can be ambiguous: never retry or claim the old CLOSED state.
                return self._invalidate('DOOR_COMMAND_ERROR: '+str(error),'FAILED')
            if self.observer is None:
                return self._invalidate('DOOR_STATE_UNCONFIRMED','AWAITING_OBSERVATION')
            deadline = self._sent_at+self.timeout_s
            while self.clock() < deadline:
                try:
                    with self.safety_scope() as s:
                        error = self._safety_error(s)
                        if error:
                            return self._invalidate(error,'FAILED')
                except Exception as error:
                    return self._invalidate('SAFETY_OBSERVATION_ERROR: '+str(error),'FAILED')
                result = self._observe()
                if result.reason.startswith('DOOR_OBSERVER_ERROR:'):
                    return self._invalidate(result.reason,'FAILED')
                if result.confirmed and result.state == target:
                    with self._lock:
                        self._result = replace(result,operation='CONFIRMED',departure_allowed=target==DoorState.CLOSED)
                        return self._result
                self.sleep(min(self.poll_s,max(0.,deadline-self.clock())))
            return self._invalidate('DOOR_OBSERVATION_TIMEOUT','TIMEOUT')
        finally:
            self._command_lock.release()

    def open_rear_right_door(self):
        return self._command(DoorState.OPEN)

    def close_rear_right_door(self):
        return self._command(DoorState.CLOSED)

    def assert_departure_allowed(self):
        """Mandatory future Passenger Manager precondition; never requests Drive.

        This is not connected to the existing GUI Drive in phase 3. The Manager
        must additionally retain its own HOLD interlock through normal admission.
        """
        state = self.get_door_state()
        if not state.departure_allowed:
            raise PermissionError('DEPARTURE_BLOCKED: '+state.reason)
        return state
