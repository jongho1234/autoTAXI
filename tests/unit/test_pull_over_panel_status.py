import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import gui_weather_executor


class FakeCoordinator:
    def __init__(self):
        self.state = {
            'state': 'HOLD', 'epoch': 4, 'confirmed': True,
            'last_stop_source': {'source': 'weather_workflow'},
            'weather_mission': {'stop_strategy': 'SHOULDER_STOP'},
        }

    def snapshot(self):
        return self.state


class PullOverPanelStatusTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.executor = gui_weather_executor.Executor.__new__(gui_weather_executor.Executor)
        self.executor.co = FakeCoordinator()
        self.executor.mission = 'gui-test-1'
        self.executor.epoch = 4
        self.executor.out = self.root / self.executor.mission
        self.executor.out.mkdir()
        self.executor.started_wall = time.time()
        self.executor.last_panel_heartbeat = 0.0
        self.executor.panel_status = {
            'current_state': 'NORMAL_DRIVING', 'weather': 'UNKNOWN',
            'route_status': 'UNKNOWN', 'path_status': 'UNKNOWN',
            'drive_status': 'UNKNOWN', 'parking_status': 'NOT COMPLETED',
            'stop_status': 'UNKNOWN', 'recovery_status': 'IDLE',
            'failure_reason': '', 'candidate_count': 0, 'candidate_index': 0,
        }

    def tearDown(self):
        self.temp.cleanup()

    def emit(self, event, **fields):
        with patch.object(gui_weather_executor, 'ROOT', self.root):
            self.executor.event(event, **fields)
        return json.loads((self.root / 'pull-over-status.json').read_text())

    def test_parking_and_recovery_block_are_distinct(self):
        self.emit('SHOULDER_STOP_CONFIRMED', body_margin015=True)
        parked = self.emit('WEATHER_HOLD', stop_strategy='SHOULDER_STOP')
        self.assertEqual(parked['current_state'], 'WEATHER_HOLD')
        self.assertEqual(parked['parking_status'], 'SHOULDER_PARKED')
        self.assertEqual(parked['body_check'], 'PASS')

        self.emit('DRIVE_PRECHECK_REJECTED', resume=True, reason='NATIVE_AREA')
        blocked = self.emit('BLOCKED', reason='planner/scene validation: NATIVE_AREA')
        self.assertEqual(blocked['current_state'], 'RECOVERY_BLOCKED')
        self.assertEqual(blocked['recovery_status'], 'BLOCKED')
        self.assertEqual(blocked['failure_reason'], 'planner/scene validation: NATIVE_AREA')
        self.assertEqual(blocked['drive_status'], 'BLOCKED')

    def test_recovery_does_not_reuse_outbound_drive_approval(self):
        self.emit('DRIVE_ADMISSION_RESULT')
        status = self.emit('ORIGINAL_ROUTE_REQUESTED')
        self.assertEqual(status['drive_status'], 'WAITING')
        self.assertEqual(status['path_status'], 'VALIDATING')
        status = self.emit('DRIVE_PRECHECK_REJECTED', resume=True, reason='NATIVE_AREA')
        self.assertEqual(status['drive_status'], 'BLOCKED')

    def test_minimum_risk_stop_is_not_reported_as_parking_success(self):
        status = self.emit('MINIMUM_RISK_STOP_CONFIRMED', explanation='no valid shoulder path')
        self.assertEqual(status['current_state'], 'MINIMUM_RISK_STOP')
        self.assertEqual(status['parking_status'], 'FAILED')
        self.assertEqual(status['stop_strategy'], 'MINIMUM_RISK_STOP')
        # The rightmost-lane stop is integrated now, so a stop without it reports NOT_EXECUTED.
        self.assertEqual(status['rightmost_lane_status'], 'NOT_EXECUTED')


if __name__ == '__main__':
    unittest.main()
