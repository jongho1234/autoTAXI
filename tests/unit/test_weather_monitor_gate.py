import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src'))

from pull_over.weather_monitor_gate import weather_monitor_gate


class WeatherMonitorGateTests(unittest.TestCase):
    sha = "expected-hash"

    def status(self, state="OUTSIDE", **changes):
        value = {"scope": "weather_only", "config_sha256": self.sha, "state": state}
        value.update(changes)
        return value

    def test_monitor_initial_unknown_can_wait_only_during_stop(self):
        for state in ("STOPPING", "HOLD"):
            self.assertEqual(weather_monitor_gate(self.status("UNKNOWN"), self.sha, state), "WAIT_STOPPED")

    def test_unknown_never_allows_moving(self):
        for state in ("DRIVING", "READY", "WAITING", "PAUSED"):
            self.assertEqual(weather_monitor_gate(self.status("UNKNOWN"), self.sha, state), "REJECT")

    def test_outside_is_accepted_after_initial_unknown(self):
        self.assertEqual(weather_monitor_gate(self.status("OUTSIDE"), self.sha, "STOPPING"), "ACCEPT")

    def test_normal_is_allowed_for_dry_recovery(self):
        self.assertEqual(weather_monitor_gate(self.status("NORMAL"), self.sha, "HOLD"), "ACCEPT")

    def test_wrong_hash_never_waited_out(self):
        self.assertEqual(weather_monitor_gate(self.status("UNKNOWN", config_sha256="wrong"), self.sha, "HOLD"), "REJECT")

    def test_wrong_scope_never_waited_out(self):
        self.assertEqual(weather_monitor_gate(self.status("UNKNOWN", scope="whole_odd"), self.sha, "STOPPING"), "REJECT")

    def test_missing_and_unrecognized_states_rejected(self):
        for state in ("", "ERROR", "STALE", None):
            self.assertEqual(weather_monitor_gate(self.status(state), self.sha, "HOLD"), "REJECT")

    def test_malformed_monitor_message_rejected(self):
        self.assertEqual(weather_monitor_gate(None, self.sha, "STOPPING"), "REJECT")
        self.assertEqual(weather_monitor_gate([], self.sha, "HOLD"), "REJECT")


if __name__ == '__main__':
    unittest.main()
