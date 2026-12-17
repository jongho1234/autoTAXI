import sys,unittest
from pathlib import Path
from types import SimpleNamespace as S
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts/run'))
from mode_observation import PhysicalStopWindow
class StopWindowTests(unittest.TestCase):
 def sample(self,f,t):return dict(frame=f,sim_time=t,speed=0,position=S(x=1,y=2,z=3))
 def test_only_simulated_stop_time_counts(self):
  w=PhysicalStopWindow()
  for i in range(41):r=w.update(self.sample(i+1,i*.05),True,100+i*.1)
  self.assertTrue(r);self.assertEqual(w.duration,2)
 def test_pause_repeated_frame_backwards_time_and_missing_reset(self):
  for invalid in (None,self.sample(20,1),self.sample(21,.9),self.sample(21,1)):
   w=PhysicalStopWindow();w.update(self.sample(20,1),True,100)
   self.assertFalse(w.update(invalid,True,110));self.assertLess(w.duration,2)
   self.assertFalse(w.update(self.sample(22,1.1),True,110.1))
 def test_slow_simulation_wall_time_not_stop_evidence(self):
  w=PhysicalStopWindow()
  for i in range(9):self.assertFalse(w.update(self.sample(i+1,i*.05),True,100+i*.4))
 def test_stale_telemetry_resets(self):
  w=PhysicalStopWindow();w.update(self.sample(1,1),True,100)
  self.assertFalse(w.update(self.sample(2,1.1),False,100.1));self.assertEqual(w.duration,0)
