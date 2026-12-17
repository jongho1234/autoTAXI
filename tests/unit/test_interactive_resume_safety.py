"""Non-driving regression tests for persistent rain/route command safety."""
import importlib.util
import unittest
import time
import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

spec = importlib.util.spec_from_file_location('interactive_pose_manager_test', Path(__file__).resolve().parents[2] / 'scripts/run/interactive_pose_manager.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
Manager = module.InteractivePoseManager

class ResumeSafety(unittest.TestCase):
    def test_start_rejection_is_visible_in_gui(self):
        with tempfile.TemporaryDirectory() as directory:
            status = Path(directory) / 'ui-command.status'
            status.write_text('READY')
            state = SimpleNamespace(args=SimpleNamespace(phase='persistent'),
                iteration_state=lambda: {'phase': 'STOPPED'}, log_dir=Path(directory),
                assert_no_rain_autonomous_inflight=Mock(side_effect=RuntimeError('test pending request')),
                log=Mock(), write_json=Mock())
            Manager.on_start(state, None)
            self.assertEqual(status.read_text(), 'REJECTED start — test pending request\n')

    def test_start_rejection_does_not_hide_running_command(self):
        with tempfile.TemporaryDirectory() as directory:
            status = Path(directory) / 'ui-command.status'
            status.write_text('RUNNING hold')
            state = SimpleNamespace(args=SimpleNamespace(phase='persistent'),
                iteration_state=lambda: {'phase': 'STOPPED'}, log_dir=Path(directory),
                log=Mock(), write_json=Mock())
            Manager.on_start(state, None)
            self.assertEqual(status.read_text(), 'RUNNING hold')

    def weather_failure_state(self, mode='HOLD', pending=None):
        coordinator = Mock()
        coordinator.snapshot.return_value = {'state': mode, 'pending': pending or {}}
        world = Mock()
        world.get_weather.side_effect = RuntimeError('time-out of 5000ms')
        return SimpleNamespace(world=world, mode_coordinator=coordinator,
            change_stop=Mock(), gui_weather_runtime=Mock(), log=Mock(), write_json=Mock())

    def test_weather_rpc_timeout_keeps_start_goal_receiver_alive_in_hold(self):
        state = self.weather_failure_state()
        Manager.check_rain_parking(state)
        self.assertTrue(state.weather_observation_failed)
        state.change_stop.call_async.assert_not_called()
        state.mode_coordinator.fail.assert_not_called()
        state.gui_weather_runtime.tick.assert_not_called()
        self.assertFalse(state.write_json.call_args.args[1]['automatic_resume_allowed'])

    def test_weather_rpc_timeout_while_driving_revokes_ticket_and_requests_stop(self):
        state = self.weather_failure_state('DRIVING')
        Manager.check_rain_parking(state)
        state.mode_coordinator.fail.assert_called_once()
        state.change_stop.call_async.assert_called_once()
        state.gui_weather_runtime.tick.assert_not_called()

    def test_weather_rpc_timeout_never_duplicates_pending_stop(self):
        state = self.weather_failure_state('DRIVE_PENDING', {'s': {'kind': 'stop'}})
        Manager.check_rain_parking(state)
        Manager.check_rain_parking(state)
        state.change_stop.call_async.assert_not_called()
        state.mode_coordinator.fail.assert_called_once()

    def test_weather_recovery_only_reenters_checked_runtime(self):
        state = self.weather_failure_state()
        Manager.check_rain_parking(state)
        state.world.get_weather.side_effect = None
        state.world.get_weather.return_value = SimpleNamespace(precipitation=0)
        state.args = SimpleNamespace(rain_threshold=10, phase='persistent', carla_map_suffix='/Town03_Opt')
        state.gui_weather_runtime.tick.return_value = True
        Manager.check_rain_parking(state)
        self.assertFalse(state.weather_observation_failed)
        state.gui_weather_runtime.tick.assert_called_once_with(False)
        state.change_stop.call_async.assert_not_called()

    def test_persistent_gui_weather_event_calls_runtime(self):
        runtime=Mock();runtime.tick.return_value=True
        state=SimpleNamespace(world=SimpleNamespace(get_weather=lambda:SimpleNamespace(precipitation=60)),
            args=SimpleNamespace(rain_threshold=10,phase='persistent',carla_map_suffix='/Town03_Opt'),
            gui_weather_runtime=runtime)
        Manager.check_rain_parking(state)
        runtime.tick.assert_called_once_with(True)

    def test_gui_executor_owns_hold_supervision_while_running(self):
        runtime=SimpleNamespace(process=SimpleNamespace(poll=lambda:None))
        Manager.check_mode_hold(SimpleNamespace(gui_weather_runtime=runtime))

    def test_dry_weather_does_not_request_autonomous(self):
        client = Mock()
        state = SimpleNamespace(world=SimpleNamespace(get_weather=lambda: SimpleNamespace(precipitation=0)),
            args=SimpleNamespace(rain_threshold=10,phase='active'), rain_limit_active=False, rain_offset_reset=True,
            rain_using_existing_route=True, rain_dry_resume_requested=False, rain_stage='done',
            rain_was_active=True, change_autonomous=client, log=Mock(), write_json=Mock())
        Manager.check_rain_parking(state)
        client.call_async.assert_not_called()
        self.assertFalse(state.rain_using_existing_route)
        self.assertEqual(state.rain_stage, 'watching')

    def test_rejected_rain_drive_clears_offset_and_does_not_report_parking(self):
        state = SimpleNamespace(rain_autonomous_future=Mock(), rain_stage='routing',
            rain_goal_generation=2, log=Mock(), update_iteration_state=Mock(),
            write_json=Mock(), publish_lateral_offset=Mock())
        future = Mock()
        future.result.return_value.status = SimpleNamespace(success=False, code=1,
                                                           message='HOLD unconfirmed')
        Manager.after_rain_autonomous(state, future)
        self.assertEqual(state.rain_stage, 'done')
        state.publish_lateral_offset.assert_called_once_with(0.0, 'rain_parking_admission_rejected')
        self.assertFalse(state.update_iteration_state.call_args.kwargs['parking_completed'])
        self.assertEqual(state.write_json.call_args.args[1]['state'], 'RAIN_PARKING_BLOCKED')

    def test_new_mission_forgets_old_rain_authorization(self):
        state = SimpleNamespace(rain_using_existing_route=True, rain_dry_resume_requested=True,
            rain_goal_generation=9, rain_autonomous_requested=True, rain_candidate={'old':True},
            rain_stage='routing', rain_was_active=True, log=Mock())
        Manager.invalidate_rain_mission(state, 'new_start')
        self.assertFalse(state.rain_using_existing_route)
        self.assertIsNone(state.rain_goal_generation)
        self.assertIsNone(state.rain_candidate)
        self.assertEqual(state.rain_stage, 'watching')

    def test_new_mission_rejected_until_rain_callback_processed(self):
        state = SimpleNamespace(rain_autonomous_future=Mock(), route_transition_inflight=False)
        with self.assertRaises(RuntimeError): Manager.assert_no_rain_autonomous_inflight(state)
        state.rain_autonomous_future = None
        state.route_transition_inflight = True
        with self.assertRaises(RuntimeError): Manager.assert_no_rain_autonomous_inflight(state)
        state.route_transition_inflight = False
        Manager.assert_no_rain_autonomous_inflight(state)

    def test_old_route_response_does_not_overwrite_new_goal(self):
        state = SimpleNamespace(goal_generation=8, log=Mock(), write_json=Mock(), update_iteration_state=Mock())
        future = Mock()
        Manager.after_clear(state, future, None, 7)
        future.result.assert_not_called()
        # A stale set response is now read once to resolve its ownership receipt, never published.
        Manager.after_set_route(state, future, 7)
        future.result.assert_called_once_with()
        state.write_json.assert_not_called()
        state.update_iteration_state.assert_not_called()

    def test_mission_change_requires_stopped_mode_and_fresh_physical_stop(self):
        velocity = SimpleNamespace(length=lambda: 0.0)
        actor = SimpleNamespace(attributes={'role_name': 'ego_vehicle'}, get_velocity=lambda: velocity)
        actors = SimpleNamespace(filter=lambda _pattern: [actor])
        now = time.monotonic()
        state = SimpleNamespace(operation_mode=(module.OperationModeState.STOP, True, True),
            operation_mode_in_transition=False, operation_mode_received_at=now,
            mode_debug=SimpleNamespace(status='STOP',in_transition=False),mode_debug_received_at=now,
            last_rain_autonomous_completed_at=None, last_odom_received_at=now,
            last_odom_speed=0.0, world=SimpleNamespace(get_actors=lambda: actors))
        Manager.assert_stable_mission_stop(state)
        state.operation_mode_received_at = now - 2.0
        Manager.assert_stable_mission_stop(state) # API is latched; fresh native telemetry is authoritative.
        state.mode_debug_received_at = now - 2.0
        with self.assertRaises(RuntimeError): Manager.assert_stable_mission_stop(state)
        state.mode_debug_received_at = now
        state.operation_mode_received_at = now
        state.operation_mode_in_transition = True
        with self.assertRaises(RuntimeError): Manager.assert_stable_mission_stop(state)
        state.operation_mode_in_transition = False
        state.last_rain_autonomous_completed_at = now + .01
        with self.assertRaises(RuntimeError): Manager.assert_stable_mission_stop(state)
        state.last_rain_autonomous_completed_at = None
        velocity.length = lambda: 1.0
        with self.assertRaises(RuntimeError): Manager.assert_stable_mission_stop(state)

if __name__ == '__main__': unittest.main()
