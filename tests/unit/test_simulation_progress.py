import unittest
from simulation_progress import SimulationProgressWatchdog
from mode_observation import PhysicalStopWindow
class WatchdogTests(unittest.TestCase):
 def test_receiving_duplicate_zero_speed_is_not_time_progress(self):
  w=SimulationProgressWatchdog(0)
  self.assertTrue(w.observe(10,4.,0))
  self.assertTrue(w.observe(10,4.,.9))
  self.assertFalse(w.observe(10,4.,1.))
  self.assertFalse(w.observe(None,None,1.1))
  self.assertTrue(w.observe(11,4.05,1.2))
 def test_reversed_time_or_frame_cannot_clear_barrier(self):
  w=SimulationProgressWatchdog(0)
  w.observe(10,4.,0)
  self.assertFalse(w.observe(11,3.,1.1))
  self.assertFalse(w.observe(9,5.,1.2))
  self.assertTrue(w.observe(12,5.1,1.3))
