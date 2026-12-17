"""Regression contracts for the narrowly scoped, CARLA-evidenced v3 map."""
import json,math,sys,tempfile,unittest,xml.etree.ElementTree as E
from pathlib import Path
from pull_over_evidence import unpack
R=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(R/'scripts/maps'))
from create_town03_corrected_v3 import build
class MapTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  # corrected_v3 is not released; rebuild it from corrected_v2 and the CARLA audit.
  temp=tempfile.TemporaryDirectory();cls.addClassCleanup(temp.cleanup);cls.evidence=unpack(temp.name);P=cls.evidence/'phase9';cls.v3=Path(temp.name)/'corrected_v3.osm'
  cls.built=build(R/'maps/Town03_corrected_v2/lanelet2_map.osm',P/'connection-audit.json',cls.v3)
  cls.old=E.parse(R/'maps/Town03_corrected_v2/lanelet2_map.osm').getroot();cls.new=E.parse(cls.v3).getroot();cls.audit=json.loads((P/'connection-audit.json').read_text());cls.graph=json.loads((P/'graph-comparison.json').read_text())
 def normalized(self,root,kind):
  return {e.get('id'):(dict(e.attrib),[(c.tag,dict(c.attrib))for c in e])for e in root.findall(kind)}
 def test_rebuilt_map_is_the_recorded_one(self):self.assertEqual(self.built['output_sha256'],json.loads((self.evidence/'phase9/map-change.json').read_text())['output_sha256'])
 def test_all_existing_nodes_and_coordinates_unchanged(self):self.assertEqual(self.normalized(self.old,'node'),self.normalized(self.new,'node'))
 def test_old_boundaries_width_and_regulations_unchanged(self):
  for kind in ['way','relation']:
   a,b=self.normalized(self.old,kind),self.normalized(self.new,kind)
   self.assertTrue(all(b[k]==v for k,v in a.items()))
 def test_only_verified_following_edges_added(self):
  self.assertEqual(self.graph['added_following'],[[11231,941000003],[941000003,3008]]);self.assertFalse(self.graph['removed_following'])
 def test_lane_changes_preserved(self):self.assertFalse(self.graph['added_lane_change']);self.assertFalse(self.graph['removed_lane_change'])
 def test_native_direction_and_lane_link(self):
  roads=self.audit['opendrive_roads'];road=roads['81'];self.assertEqual(E.fromstring(road['link']).find('successor').get('elementId'),'60')
  lane=next(l for l in road['lanes'] if l['id']=='-2');self.assertEqual(lane['type'],'driving');self.assertEqual(E.fromstring(lane['link']).find('successor').get('id'),'-2')
  seq=[(x['waypoint']['road'],x['waypoint']['lane'])for x in self.audit['continuity_samples']];self.assertEqual(seq[0],(81,-2));self.assertEqual(seq[-1],(60,-2))
 def test_2323_failure_not_falsely_attributed_to_single_join(self):
  d=self.graph['targets']['2323']['target_reachability'];self.assertTrue(d['3008']['after']);self.assertTrue(all(not d[str(k)]['after']for k in [1647,1675,2700,5175]))
 def test_bridge_uses_existing_endpoints_and_preserves_width(self):
  nodes={}
  for n in self.new.findall('node'):
   tags={t.get('k'):t.get('v')for t in n.findall('tag')}
   nodes[n.get('id')]=(float(tags['local_x']),float(tags['local_y']))
  widths=[math.dist(nodes[a],nodes[b])for a,b in [('11230','11229'),('2867','2866')]]
  self.assertLess(abs(widths[0]-widths[1]),1e-6)
  self.assertTrue(all(abs(w-3.5)<.01 for w in widths))
 def test_old_planner_evidence_invalid_on_new_map(self):
  from pull_over.location_evidence import load_evidence
  with self.assertRaises(ValueError):
   load_evidence(self.evidence/'phase6/SH-10205097',self.v3,R/'config/vehicles/ford_crown/vehicle_info.param.yaml')
if __name__=='__main__':unittest.main()
