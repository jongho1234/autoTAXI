import math
import sys
import unittest
from pathlib import Path

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from pull_over.weather_speed_profile import (
 WEATHER_APPROACH_MPS,WEATHER_ENTRY_MPS,WEATHER_TERMINAL_MPS,
 cap_for_remaining_distance,remaining_polyline_distance,
 shoulder_path_evidence_fresh,
)


class WeatherSpeedProfileTest(unittest.TestCase):
    def test_staged_cap_reduces_before_entry_and_stop(self):
        self.assertEqual(cap_for_remaining_distance(40),WEATHER_APPROACH_MPS)
        self.assertEqual(cap_for_remaining_distance(16),WEATHER_ENTRY_MPS)
        self.assertEqual(cap_for_remaining_distance(6),WEATHER_TERMINAL_MPS)
        self.assertEqual(cap_for_remaining_distance(0),WEATHER_TERMINAL_MPS)
        self.assertGreater(WEATHER_ENTRY_MPS,WEATHER_TERMINAL_MPS)

    @pytest.mark.xfail(strict=True,reason='WEATHER_ENTRY_MPS is 2.5 like WEATHER_APPROACH_MPS, but the '
                       'cap_for_remaining_distance docstring still promises a 2.5->1.0 stage')
    def test_entry_stage_is_slower_than_approach(self):
        self.assertGreater(WEATHER_APPROACH_MPS,WEATHER_ENTRY_MPS)

    def test_remaining_distance_uses_path_arc_and_never_moves_cursor_back(self):
        path=[(0,0),(3,0),(3,4)]
        index,distance=remaining_polyline_distance(path,(1,0),0)
        self.assertEqual(index,0);self.assertAlmostEqual(distance,6.)
        index2,distance2=remaining_polyline_distance(path,(2.9,1),index)
        self.assertGreaterEqual(index2,index);self.assertAlmostEqual(distance2,3.1)

    def test_bad_distance_or_path_fails_closed(self):
        for value in (float('nan'),-1.,float('inf')):
            with self.subTest(value=value),self.assertRaises(ValueError):cap_for_remaining_distance(value)
        with self.assertRaises(ValueError):remaining_polyline_distance([(0,0)],(0,0))
        with self.assertRaises(ValueError):remaining_polyline_distance([(0,0),(1,0)],(math.nan,0))

    def test_latched_route_remains_valid_while_path_and_odom_are_fresh(self):
        # A Route is published once per request; its receipt age must not force
        # every subsequent weather speed sample down to the terminal cap.
        self.assertTrue(shoulder_path_evidence_fresh(
            [1,2],[1,2],.04,.03,100.,100.1,100.2))
        self.assertFalse(shoulder_path_evidence_fresh(
            [1,2],[1,3],.04,.03,100.,100.1,100.2))
        self.assertFalse(shoulder_path_evidence_fresh(
            [1,2],[1,2],1.1,.03,100.,100.1,100.2))
        self.assertFalse(shoulder_path_evidence_fresh(
            [1,2],[1,2],.04,.03,100.,99.9,100.2))
        self.assertFalse(shoulder_path_evidence_fresh(
            [1,2],[1,2],.04,.03,100.,100.1,100.7))


if __name__=='__main__':unittest.main()
