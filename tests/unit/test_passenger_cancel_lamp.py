"""A cancelled call must report when its passenger has been removed."""
import json
from types import SimpleNamespace
from unittest import mock

from interactive_pose_manager import InteractivePoseManager as Manager


def manager(cleanup):
    sent = []
    m = SimpleNamespace(
        passenger_port=SimpleNamespace(request=None), passenger_cleanup=cleanup, passenger_onboard=False,
        passenger_leg='pickup', passenger_actor_id=7 if cleanup else None, passenger_spawn_future=None,
        passenger_last_status=None, passenger_weather_retry=None, log=lambda *a, **k: None,
        write_json=lambda *a: None, passenger_destination_id=lambda request: None,
        passenger_status_pub=SimpleNamespace(publish=lambda msg: sent.append(json.loads(msg.data))),
        reset_taxi_ui_for_new_iteration=lambda: None, refresh_passenger_pull_over_display=lambda: None,
        advance_passenger_door_sequence=lambda: False, mode_coordinator=None,
        gui_weather_runtime=SimpleNamespace(forward=None))
    for name in ('passenger_status', 'announce_passenger_cancel_settled', 'check_passenger_goal'):
        setattr(m, name, getattr(Manager, name).__get__(m))
    m.safety = SimpleNamespace(coordinator_state='HOLD', hold_confirmed=True, pending_requests=False,
                               physical_stop_confirmed=False)
    m.passenger_backend = mock.MagicMock(owned={'7': {'request_id': 'call'}})
    m.passenger_backend.scope.return_value.__enter__.return_value = m.safety
    return m, sent


def test_cancel_is_settled_only_after_the_passenger_is_removed():
    m, sent = manager(cleanup=True)
    m.passenger_status('CANCELLED', request_id='call', automatic_resume=False)
    assert sent[-1]['npc_cleanup_pending'] and not sent[-1]['npc_cleanup_confirmed']
    m.check_passenger_goal()  # still braking
    assert len(sent) == 1
    m.safety.physical_stop_confirmed = True
    m.check_passenger_goal()
    assert len(sent) == 2
    assert sent[-1]['state'] == 'CANCELLED' and sent[-1]['request_id'] == 'call'
    assert sent[-1]['npc_cleanup_confirmed'] and not sent[-1]['npc_cleanup_pending']
    m.check_passenger_goal()
    assert len(sent) == 2  # not repeated


def test_cancel_while_the_passenger_is_still_being_placed():
    m, sent = manager(cleanup=False)
    done = []
    m.passenger_spawn_future = SimpleNamespace(done=lambda: bool(done))
    m.passenger_status('CANCELLED', request_id='call')
    m.check_passenger_goal()
    assert len(sent) == 1
    done.append(True)
    m.check_passenger_goal()
    assert sent[-1]['npc_cleanup_confirmed'] and len(sent) == 2
