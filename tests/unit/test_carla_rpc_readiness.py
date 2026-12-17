"""Readiness must use one deadline and observe progressing server frames."""
import contextlib
import importlib.util
import io
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts/run'))
spec = importlib.util.spec_from_file_location('readiness_test_target',
    Path(__file__).resolve().parents[2] / 'scripts/run/baseline_carla_check.py')
m = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, {'carla': SimpleNamespace(Client=Mock(), World=Mock())}):
    spec.loader.exec_module(m)


class DeadlineTests(unittest.TestCase):
    def test_expired_budget_never_sends_rpc(self):
        client, operation = Mock(), Mock()
        with patch.object(m.time, 'monotonic', return_value=10):
            with self.assertRaises(TimeoutError):
                m.call_before_deadline(client, 10, operation)
        operation.assert_not_called()

    def test_native_timeout_is_capped_by_remaining_budget(self):
        client, operation = Mock(), Mock(return_value='ok')
        with patch.object(m.time, 'monotonic', return_value=9.7):
            self.assertEqual(m.call_before_deadline(client, 10, operation), 'ok')
        self.assertAlmostEqual(client.set_timeout.call_args.args[0], .3)

    def test_samples_cannot_renew_the_global_deadline(self):
        now = [0.0]
        world, client = Mock(), Mock()
        client.get_world.return_value = world
        def tick(timeout):
            now[0] += min(1, timeout)
        world.wait_for_tick.side_effect = tick
        with patch.object(m.time, 'monotonic', side_effect=lambda: now[0]), \
             patch.object(m.time, 'sleep', side_effect=lambda delay: now.__setitem__(0, now[0]+delay)), \
             patch.object(m, 'connect', return_value=(client, world)) as connect, \
             patch.object(m, 'world_record', side_effect=lambda *a: {'frame': world.wait_for_tick.call_count}), \
             contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaises(TimeoutError):
                m.readiness(SimpleNamespace(timeout=2, samples=5))
        self.assertEqual(now[0], 2)
        connect.assert_called_once_with(2, 2)

    def test_repeated_or_zero_frame_is_not_ready(self):
        for frame in (0, 7):
            with self.subTest(frame=frame), patch.object(m, 'connect', return_value=(Mock(), Mock())), \
                 patch.object(m, 'world_record', return_value={'frame': frame}), \
                 patch.object(m.time, 'sleep'), contextlib.redirect_stdout(io.StringIO()):
                with self.assertRaises(RuntimeError):
                    m.readiness(SimpleNamespace(timeout=5, samples=2))


if __name__ == '__main__':
    unittest.main()
