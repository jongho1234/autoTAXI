import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts/run'))
from low_speed_validation import validate_speed_plan, validate_speed_window, validate_speed_timestamps, validate_runtime_speed_parameters


class SpeedAdmissionTests(unittest.TestCase):
    def test_previous_ten_percent_slack_is_rejected(self):
        with self.assertRaises(ValueError):
            validate_speed_plan(1., 1., [0., 1.05])

    def test_observed_diagnostic_overshoot_is_rejected(self):
        with self.assertRaises(ValueError):
            validate_speed_plan(.35, .349999994, [.25, .4220566])

    def test_missing_nan_and_wrong_received_cap_are_rejected(self):
        for received, speeds in [(1., []), (1., [float('nan')]), (2., [.5])]:
            with self.subTest(received=received, speeds=speeds), self.assertRaises(ValueError):
                validate_speed_plan(1., received, speeds)

    def test_float32_roundoff_only(self):
        validate_speed_plan(.35, .349999994, [.25, .350000001])

    def test_one_sample_or_stale_or_discontinuous_window_is_not_ready(self):
        for samples, now in [([2.], 2.), ([0., 1., 2.], 2.), ([i / 10 for i in range(21)], 3.)]:
            with self.subTest(samples=samples), self.assertRaises(ValueError):
                validate_speed_window(samples, now)

    def test_fresh_continuous_window(self):
        validate_speed_window([i / 10 for i in range(22)], 2.2)

    def test_republished_old_limit_is_rejected(self):
        with self.assertRaises(ValueError):validate_speed_timestamps(12.,10.,12.)

    def test_old_trajectory_and_future_clock_are_rejected(self):
        for limit,trajectory in [(12.,10.),(13.,12.)]:
            with self.subTest(limit=limit),self.assertRaises(ValueError):
                validate_speed_timestamps(12.,limit,trajectory)

    def test_current_simulation_stamps(self):
        validate_speed_timestamps(12.,11.9,11.95)

    def test_native_readback_does_not_authorize_startup_only_parameter(self):
        with self.assertRaises(ValueError):
            validate_runtime_speed_parameters('/control/trajectory_follower/controller_node_exe',{'max_acc':.2})

    def test_only_verified_native_callbacks_are_admitted(self):
        validate_runtime_speed_parameters('/control/trajectory_follower/controller_node_exe',{'lpf_vel_error_gain':.3})
        with self.assertRaises(ValueError):
            validate_runtime_speed_parameters('/different/controller',{'lpf_vel_error_gain':.3})
