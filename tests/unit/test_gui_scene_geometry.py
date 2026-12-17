import sys,unittest
from pathlib import Path
sys.path[:0]=['/interactive_logs/gui-weather-deps',str(Path(__file__).resolve().parents[2]/'src')]
from pull_over.scene_geometry import swept_scene_clear
class SceneTests(unittest.TestCase):
 def check(self,track):
  obj={'kinematics':{'initial_pose_with_covariance':{'pose':{'position':{'x':track[0][0],'y':track[0][1]}}},'predicted_paths':[{'path':[{'position':{'x':x,'y':y}}for x,y in track]}]}}
  return swept_scene_clear({'objects':[obj]},[(0.,0.,0.),(2.,0.,0.),(4.,0.,0.),(6.,0.,0.),(8.,0.,0.),(10.,0.,0.)],(0.,0.,0.),[.2])
 def test_roadside_object_retains_one_metre_body_gap(self):
  clear,details=self.check([(5.,3.)]);self.assertTrue(clear);self.assertGreater(details[0]['minimum_padded_body_clearance_m'],1.)
 def test_obstacle_on_path_blocks(self):self.assertFalse(self.check([(5.,0.)])[0])
 def test_predicted_crossing_blocks(self):self.assertFalse(self.check([(5.,3.),(5.,-3.)])[0])
 def test_less_than_one_metre_padded_body_gap_blocks(self):self.assertFalse(self.check([(5.,2.)])[0])
if __name__=='__main__':unittest.main()
