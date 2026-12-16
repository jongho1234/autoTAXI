"""Read-only adapter to the project's existing Coordinator lock.

The callback must return cached observations without waiting/spinning under the
Coordinator lock. The live observer must supply fresh physical STOP/mode and actual door-clearance
observations. This adapter does not synthesize them or create a HOLD/Drive permit.
"""
from contextlib import contextmanager
from dataclasses import replace
from .door_controller import DoorSafety


class CoordinatorDoorScope:
    def __init__(self, coordinator, observe_stop_and_clearance):
        self.coordinator = coordinator
        self.observe = observe_stop_and_clearance

    @contextmanager
    def __call__(self):
        # CARLA dispatch is short and occurs while the same lock used by Drive
        # admission is held. No journal values are modified here.
        with self.coordinator.locked() as state:
            evidence = self.observe()
            if not isinstance(evidence, DoorSafety):
                raise RuntimeError('STOP_AND_CLEARANCE_OBSERVATION_UNAVAILABLE')
            yield replace(evidence,epoch=state.get('epoch'),
                          coordinator_state=state.get('state','UNKNOWN'),
                          hold_confirmed=state.get('confirmed') is True,
                          pending_requests=bool(state.get('pending') or
                              state.get('passenger_route_pending') or state.get('weather_route_pending')))
