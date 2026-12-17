import copy,sys,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace as S
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from pull_over.live_validation import validate_native_path

def pose(x,y):return S(position=S(x=x,y=y,z=0.),orientation=S(x=0.,y=0.,z=0.,w=1.))

class LiveAdmissionGeometryTests(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.map=Path(self.tmp.name)/'map.osm'
  nodes=[(1,0,1.75),(2,50,1.75),(3,0,-1.75),(4,50,-1.75),(5,0,-5.25),(6,50,-5.25)]
  xml='<osm>'+''.join(f'<node id="{i}"><tag k="local_x" v="{x}"/><tag k="local_y" v="{y}"/></node>'for i,x,y in nodes)
  xml+=''.join(f'<way id="{i}"><nd ref="{a}"/><nd ref="{b}"/></way>'for i,a,b in [(11,1,2),(12,3,4),(13,5,6)])
  xml+=''.join(f'<relation id="{i}"><tag k="subtype" v="{kind}"/><tag k="carla_road_id" v="43"/><tag k="carla_lane_id" v="-2"/><member role="left" ref="{a}"/><member role="right" ref="{b}"/></relation>'for i,a,b,kind in [(2707,11,12,'road'),(10208417,12,13,'road_shoulder')])+'</osm>';self.map.write_text(xml)
  self.path=S(header=S(frame_id='map'),points=[S(point=S(pose=pose(x,y)))for x,y in [(10,0),(18,-3.5),(30,-3.5)]],left_bound=[S(x=0,y=1.75),S(x=50,y=1.75)],right_bound=[S(x=0,y=-5.25),S(x=50,y=-5.25)])
 def tearDown(self):self.tmp.cleanup()
 def test_continuous_geometry(self):
  result,samples=validate_native_path(self.path,pose(10,0),self.map);self.assertGreater(len(samples),200);self.assertTrue(result['native_and_map_pass'])
 def test_waiting_road_path_is_not_parking(self):
  for p in self.path.points:p.point.pose.position.y=0
  with self.assertRaisesRegex(ValueError,'target shoulder'):validate_native_path(self.path,pose(10,0),self.map)
 def test_missing_native_area_rejected(self):
  self.path.left_bound=[];self.path.right_bound=[]
  with self.assertRaisesRegex(ValueError,'bounds'):validate_native_path(self.path,pose(10,0),self.map)
 def test_midpath_violation_not_hidden_by_valid_goal(self):
  self.path.points[1].point.pose.position.y=4
  with self.assertRaisesRegex(ValueError,'outside'):validate_native_path(self.path,pose(10,0),self.map)

if __name__=='__main__':unittest.main()
