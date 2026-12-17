import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts/run'))
from drive_stop_coordinator import Coordinator
from interactive_drive_admission import check_admission_state, mission_context
from interactive_gui_mode import queue_drive
from interactive_gui_mode import GuiModeAdapter
from types import SimpleNamespace
from unittest.mock import Mock, patch


class GuiAdmissionTests(unittest.TestCase):
    def test_initial_dijkstra_requires_application_and_binds_observed_uuid(self):
        reply=dict(success=True,iteration=3,goal_generation=7,initial_dijkstra=True)
        path=self.path/'route-response.json'
        path.write_text(json.dumps(reply))
        with self.assertRaisesRegex(RuntimeError,'applied and observed'):
            mission_context(self.path)
        reply.update(route_applied=True,route_uuid='ab'*16)
        path.write_text(json.dumps(reply))
        self.assertEqual(mission_context(self.path)['initial_route_uuid'],'ab'*16)
        self.assertNotIn('route_uuid',mission_context(self.path))

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name)
        self.co = Coordinator(self.path)
        self.goal = {'valid': True, 'iteration': 3, 'goal_generation': 7,
                     'selected_goal': {'x': 10., 'y': 20.}}
        (self.path / 'selected-goal-pose.json').write_text(json.dumps(self.goal))
        (self.path / 'route-response.json').write_text(json.dumps(
            {'success': True, 'iteration': 3, 'goal_generation': 7}))

    def test_auto_queues_once_without_sending_or_confirming_drive(self):
        queue_drive(self.path, self.co)
        self.assertEqual((self.path / 'ui-command.request').read_text(), 'drive\n')
        self.assertFalse(self.co.snapshot()['confirmed'])
        self.assertEqual(self.co.snapshot()['state'], 'HOLD')
        with self.assertRaises(FileExistsError):
            queue_drive(self.path, self.co)

    def test_stop_invalidates_ticket_and_blocks_new_auto(self):
        ticket = self.co.ticket()
        self.co.fail('user STOP')
        with self.assertRaises(RuntimeError):
            check_admission_state(self.co.snapshot(), ticket)
        with self.assertRaises(RuntimeError):
            queue_drive(self.path, self.co)

    def test_weather_and_passenger_holds_are_not_released(self):
        for blocked in ({'drive_inhibit': {'reason': 'weather'}},
                        {'passenger_mission': {'holds': ['BOARDING']}},
                        {'weather_mission': {'phase': 'WEATHER_HOLD'}},
                        {'weather_route_pending': {'id': 'pending'}}):
            state = self.co.snapshot()
            state.update(blocked)
            with self.assertRaises(RuntimeError):
                check_admission_state(state, state['epoch'])

    def test_new_goal_cannot_reuse_old_route_success(self):
        self.goal['goal_generation'] += 1
        (self.path / 'selected-goal-pose.json').write_text(json.dumps(self.goal))
        with self.assertRaises(RuntimeError):
            mission_context(self.path)

    def test_busy_gui_does_not_queue_delayed_drive(self):
        (self.path / 'ui-command.status').write_text('RUNNING apply')
        with self.assertRaises(RuntimeError):
            queue_drive(self.path, self.co)
        self.assertFalse((self.path / 'ui-command.request').exists())

    def test_early_auto_waits_once_for_same_goal(self):
        self._exercise_early_auto()

    def test_early_auto_waits_for_observed_route_after_client_timeout(self):
        self._exercise_early_auto(timed_out=True)

    def test_early_auto_cancels_on_stop_new_goal_or_rejection(self):
        for change in ('stop', 'new_goal', 'rejected'):
            with self.subTest(change=change):
                self.setUp()
                self._exercise_early_auto(change)

    def _exercise_early_auto(self, change=None, *, timed_out=False):
        adapter = GuiModeAdapter.__new__(GuiModeAdapter)
        adapter.pending_drive = None
        adapter.manager = SimpleNamespace(
            log_dir=self.path, mode_coordinator=self.co, goal_generation=7,
            iteration_state=lambda: {'iteration': 3},
            world=SimpleNamespace(get_weather=lambda: SimpleNamespace(precipitation=0.)),
            args=SimpleNamespace(rain_threshold=10.), log=Mock())
        def reply(success, message):
            (self.path / 'route-response.json').write_text(json.dumps(
                dict(success=success, message=message, iteration=3, goal_generation=7)))
        if timed_out:
            with self.co.locked() as state:
                route = [4] * 16
                lease = dict(phase='ACTIVE', family='normal', epoch=state['epoch'],
                             revision=2, generation=7, mission_id='current')
                receipt = dict(lease, owner='gui', action='set', observed_uuid=route)
                state['route_ownership'] = dict(lease=lease, pending=receipt, route_uuid=route)
                self.co.write(state)
            (self.path / 'route-response.json').write_text(json.dumps(dict(
                success=False, outcome='UNKNOWN_TIMEOUT', phase='set_route_points',
                iteration=3, goal_generation=7)))
        else:
            reply(False, 'route request pending')
        response = SimpleNamespace(status=SimpleNamespace(success=None, message=''))
        adapter.auto(None, response)
        self.assertTrue(response.status.success)
        adapter.poll_pending_drive()
        self.assertFalse((self.path / 'ui-command.request').exists())
        if change == 'stop':
            self.co.fail('STOP')
        if change == 'new_goal':
            adapter.manager.goal_generation += 1
        reply(change != 'rejected', 'route rejected' if change == 'rejected' else '')
        adapter.poll_pending_drive()
        self.assertEqual((self.path / 'ui-command.request').exists(), change is None)
        self.assertIsNone(adapter.pending_drive)
        if change is None:
            (self.path / 'ui-command.request').unlink()
            adapter.poll_pending_drive()
            self.assertFalse((self.path / 'ui-command.request').exists())

    def test_rain_rejects_explicit_gui_auto_without_queueing(self):
        manager = SimpleNamespace(world=SimpleNamespace(get_weather=lambda: SimpleNamespace(precipitation=60.)),
            args=SimpleNamespace(rain_threshold=10.), log=Mock())
        adapter = GuiModeAdapter.__new__(GuiModeAdapter)
        adapter.manager = manager
        adapter.pending_drive = None
        response = SimpleNamespace(status=SimpleNamespace(success=None, message=''))
        with patch('interactive_gui_mode.queue_drive') as queue:
            GuiModeAdapter.auto(adapter, None, response)
            queue.assert_not_called()
        self.assertFalse(response.status.success)
        self.assertIn('Rain safety stop', response.status.message)


if __name__ == '__main__':
    unittest.main()
