"""Run in the Autoware image with Native Lanelet2 + Shapely; never drives."""
import hashlib
import math
from pathlib import Path
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/maps'),str(ROOT/'scripts/run')]


def final_map():
    return (ROOT/'maps/Town03_corrected_v4/lanelet2_map.osm').read_bytes()


class MapFixtureTest(unittest.TestCase):
    def test_uses_versioned_runtime_map_and_expected_hash(self):
        self.assertEqual(hashlib.sha256(final_map()).hexdigest(),
                         '60523ebfc16aecb446d63fd89e1a5807ef8e238f1b3fca2cc33b0660a97e9a38')


class NativeEvidenceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            import lanelet2
            import shapely
        except ImportError as error:
            raise unittest.SkipTest('Autoware Native Lanelet2/Shapely required: '+str(error))
        from front_vehicle_response.native_evidence import NativeEvidence
        cls.temp=tempfile.TemporaryDirectory()
        path=Path(cls.temp.name)/'map.osm';path.write_bytes(final_map())
        cls.native=NativeEvidence(path,ROOT)

    @classmethod
    def tearDownClass(cls):cls.temp.cleanup()

    def test_roundabout_interiors_have_no_lateral_connections(self):
        for ident in self.native.roundabouts:
            lane=self.native.map.laneletLayer[ident]
            self.assertIsNone(self.native.graph.left(lane),ident)
            self.assertIsNone(self.native.graph.right(lane),ident)

    def test_new_forward_connectors_and_success_lane_pair_preserved(self):
        for source,target in ((10447,940000003),(940000003,2548),
                              (10478,940000004),(940000004,2555)):
            lane=self.native.map.laneletLayer[source]
            self.assertIn(target,[int(v.id) for v in self.native.graph.following(lane)])
        lane=self.native.map.laneletLayer[2362]
        self.assertIn(2369,[int(other.id) for other in
                           (self.native.graph.left(lane),self.native.graph.right(lane)) if other])

    def test_membership_uses_active_route_and_direction(self):
        lane=self.native.map.laneletLayer[2362]
        points=self.native.line(lane);a,b=points[len(points)//2-1:len(points)//2+1]
        ego=dict(x=(a[0]+b[0])/2,y=(a[1]+b[1])/2,yaw_rad=math.atan2(b[1]-a[1],b[0]-a[0]))
        self.assertEqual(int(self.native.current_lane(ego,[2362,2369]).id),2362)
        ego['yaw_rad']+=math.pi
        with self.assertRaises(ValueError):self.native.current_lane(ego,[2362,2369])

    def test_explicit_lane_speed_limit_converts_to_mps(self):
        lane=self.native.map.laneletLayer[7574]
        self.assertAlmostEqual(self.native.road_speed_limit_mps(lane),60.0/3.6)


if __name__=='__main__':unittest.main()
