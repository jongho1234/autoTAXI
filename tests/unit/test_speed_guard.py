import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts/run'))
from speed_guard import forecast_speed
class SpeedGuardTests(unittest.TestCase):
    def test_sustained_acceleration_still_triggers(self):
        r=forecast_speed([(i*.05,.4+i*.05*1.)for i in range(7)])
        self.assertTrue(r['ready']);self.assertGreater(r['prediction'],.95)
    def test_oscillation_is_not_sustained_acceleration(self):
        r=forecast_speed([(i*.05,v)for i,v in enumerate([.068,.023,.075,.015,.083,.005,.096])])
        self.assertGreater(r['raw_acceleration'],1.8);self.assertLess(r['prediction'],.2)
    def test_bad_clock_is_rejected(self):
        with self.assertRaises(ValueError):forecast_speed([(1,0),(1,.1)])
if __name__=='__main__':unittest.main()
