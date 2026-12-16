"""Native RR animation lifecycle. CARLA 0.9.15 exposes no door angle/latch readback."""
from dataclasses import dataclass
from enum import Enum
import math


class DoorCommandDeferred(RuntimeError):
    """A pre-dispatch HOLD check needs a newer observation."""


class DoorState(str, Enum):
    CLOSED = 'CLOSED'
    OPENING = 'OPENING'
    OPEN = 'OPEN'
    CLOSING = 'CLOSING'
    ERROR = 'ERROR'


@dataclass(frozen=True)
class DoorStatus:
    state: DoorState
    evidence: str
    physically_confirmed: bool = False


class TimedCarlaDoor:
    def __init__(self, vehicle, rear_right, safety_scope, *, settle_s=2.0):
        if not math.isfinite(settle_s) or settle_s <= 0:
            raise ValueError('Invalid door settling time')
        self.vehicle, self.rear_right, self.safety_scope = vehicle, rear_right, safety_scope
        self.settle_s = settle_s
        self.status = DoorStatus(DoorState.CLOSED, 'INITIAL_STATE_ASSUMED')
        self.deadline = None

    def _command(self, opening):
        transient, completed = ((DoorState.OPENING, DoorState.OPEN) if opening
                                else (DoorState.CLOSING, DoorState.CLOSED))
        if self.status.state in (transient, completed):
            return self.status
        if opening and self.status.state != DoorState.CLOSED:
            raise RuntimeError('RR_DOOR_NOT_READY_TO_OPEN')
        try:
            with self.safety_scope(opening) as sim_time:
                if opening:
                    self.vehicle.open_door(self.rear_right)
                else:
                    self.vehicle.close_door(self.rear_right)
            self.deadline = sim_time + self.settle_s
            self.status = DoorStatus(transient, 'RPC_RETURNED')
        except DoorCommandDeferred:
            raise
        except Exception:
            self.status = DoorStatus(DoorState.ERROR, 'COMMAND_FAILED_OR_OUTCOME_UNKNOWN')
            raise
        return self.status

    def open_rear_right_door(self):
        return self._command(True)

    def close_rear_right_door(self):
        return self._command(False)

    def get_door_state(self, sim_time):
        if self.deadline is not None and sim_time >= self.deadline:
            if self.status.state == DoorState.OPENING:
                self.status = DoorStatus(DoorState.OPEN, 'SIM_TIME_SETTLING_ELAPSED')
            elif self.status.state == DoorState.CLOSING:
                self.status = DoorStatus(DoorState.CLOSED, 'SIM_TIME_SETTLING_ELAPSED')
        return self.status
