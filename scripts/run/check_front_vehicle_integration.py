#!/usr/bin/env python3
"""Non-driving regression runner; --require-native fails on any skipped test."""
import argparse
import sys
import unittest
from pathlib import Path


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--require-native',action='store_true')
    args=parser.parse_args()
    root=Path(__file__).resolve().parents[2]
    sys.path[:0]=[str(root),str(root/'src'),str(root/'scripts/run')]
    names=['tests.test_front_vehicle_response','tests.test_front_vehicle_ros_adapter',
           'tests.test_front_vehicle_native_evidence','tests.test_mode_coordinator',
           'tests.test_interactive_session_runtime','tests.test_interactive_gui_admission',
           'tests.test_coordinator_deployment','tests.test_preemptive_lane_change_waypoint']
    suite=unittest.defaultTestLoader.loadTestsFromNames(names)
    result=unittest.TextTestRunner(verbosity=2).run(suite)
    return 0 if result.wasSuccessful() and not (args.require_native and result.skipped) else 1


if __name__=='__main__':raise SystemExit(main())
