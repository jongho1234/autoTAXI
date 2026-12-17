import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

sys.path[:0] = [str(Path(__file__).resolve().parents[2]/'src'),
               str(Path(__file__).resolve().parents[2]/'scripts/run')]
from gui_weather_executor import Executor
from drive_stop_coordinator import Coordinator
from pull_over.weather_execution import WeatherTransactions


class Done:
    def __init__(self, value): self.value = value
    def done(self): return True
    def result(self): return self.value


class NativePolicy:
    # recovery_profile now also switches start_planner.enable_back off and restores it.
    def __init__(self): self.value = 'planner_priority'; self.enable_back = True; self.writes = []
    def create_client(self, typ, path):
        def call(req):
            if hasattr(req, 'names'):
                return Done(SimpleNamespace(values=[SimpleNamespace(string_value=self.value),
                                                    SimpleNamespace(bool_value=self.enable_back)]))
            self.value = req.parameters[0].value.string_value
            self.enable_back = req.parameters[1].value.bool_value
            self.writes.append(self.value)
            return Done(SimpleNamespace(result=SimpleNamespace(successful=True)))
        return SimpleNamespace(wait_for_service=lambda **kw: True, call_async=call)
    def destroy_client(self, client): pass


class RecoveryPolicyTests(unittest.TestCase):
    def test_motion_budget_covers_measured_route_without_speed_change(self):
        self.assertEqual(Executor.shoulder_motion_budget(18.9), 120.)
        self.assertGreater(Executor.shoulder_motion_budget(57.7), 57.7/.8+30.)
        self.assertLessEqual(Executor.shoulder_motion_budget(200.), 600.)
        for distance in (0., -1., float('nan'), 201.):
            with self.subTest(distance=distance), self.assertRaises(ValueError):
                Executor.shoulder_motion_budget(distance)
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        self.e = Executor.__new__(Executor)
        self.e.out = Path(self.tmp.name); self.e.n = NativePolicy()
        self.e.co = Coordinator(self.tmp.name); self.e.co.confirm_hold(True)
        self.e.epoch = 0; self.e.mission = 'weather'; self.e.event = Mock()
        self.e.tx = WeatherTransactions(self.e.co, 'weather', [1, 2, 0]); self.e.tx.start(0)

    def test_forward_preference_and_exact_restore(self):
        self.e.recovery_profile(); self.e.recovery_profile()
        self.assertEqual(self.e.n.value, 'distance_priority')
        self.assertFalse(self.e.n.enable_back)
        self.e.recovery_profile(restore=True)
        self.assertEqual(self.e.n.value, 'planner_priority')
        self.assertTrue(self.e.n.enable_back)

    def test_moving_or_unsettled_state_cannot_change_policy(self):
        for update in ({'state': 'DRIVING'}, {'confirmed': False}, {'pending': {'p': {}}}):
            with self.e.co.locked() as s:
                before = dict(s); s.update(update); self.e.co.write(s)
            with self.subTest(update=update), self.assertRaises(RuntimeError):
                self.e.recovery_profile()
            self.assertEqual(self.e.n.writes, [])
            with self.e.co.locked() as s: s.clear(); s.update(before); self.e.co.write(s)

    def test_user_stop_supersedes_weather_parameter_change(self):
        self.e.co.submit('stop', lambda: object(), ticket=0, source='user')
        with self.assertRaises(RuntimeError): self.e.recovery_profile()
        self.assertEqual(self.e.n.writes, [])

    def test_parking_decision_is_bounded_by_native_request_and_restored(self):
        values = {'goal_planner.pull_over.decide_path_distance': 10.,
                  'goal_planner.pull_over.minimum_request_length': 60.}
        writes = []
        def client(typ, path):
            def call(req):
                if hasattr(req, 'names'):
                    return Done(SimpleNamespace(values=[SimpleNamespace(double_value=values[k]) for k in req.names]))
                for p in req.parameters:
                    writes.append(p.name); values[p.name] = p.value.double_value
                return Done(SimpleNamespace(result=SimpleNamespace(successful=True)))
            return SimpleNamespace(wait_for_service=lambda **kw: True, call_async=call)
        self.e.n.create_client = client
        self.e.active_route_cap = 45.
        self.e.parking_decision_profile()
        self.assertEqual(values['goal_planner.pull_over.decide_path_distance'], 45.)
        self.assertEqual(values['goal_planner.pull_over.minimum_request_length'], 60.)
        self.e.parking_decision_profile(restore=True)
        self.assertEqual(values['goal_planner.pull_over.decide_path_distance'], 10.)
        self.assertEqual(set(writes), {'goal_planner.pull_over.decide_path_distance'})


if __name__ == '__main__': unittest.main()
