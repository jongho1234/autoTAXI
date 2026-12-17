"""Non-driving regression: late rain service responses must not restore a mission."""
import importlib.util
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

spec = importlib.util.spec_from_file_location(
    'interactive_pose_manager_race_test',
    Path(__file__).resolve().parents[2] / 'scripts/run/interactive_pose_manager.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class DriveStopRace(unittest.TestCase):
    def test_late_rain_autonomous_response_does_not_restore_driving(self):
        """STOP/dry occurs before the old response callback."""
        state = SimpleNamespace(rain_autonomous_future=Mock(),
            last_rain_autonomous_completed_at=None, rain_goal_generation=9,
            rain_stage='watching', update_iteration_state=Mock(), log=Mock())
        future = Mock()
        future.result.return_value.status = SimpleNamespace(success=True, code=0, message='')
        module.InteractivePoseManager.after_rain_autonomous(state, future)
        state.update_iteration_state.assert_not_called()
        self.assertNotEqual(state.rain_stage, 'parking')

    def test_inflight_request_blocks_new_mission(self):
        state = SimpleNamespace(rain_autonomous_future=Mock(), route_transition_inflight=False)
        with self.assertRaises(RuntimeError):
            module.InteractivePoseManager.assert_no_rain_autonomous_inflight(state)


if __name__ == '__main__':
    unittest.main()
