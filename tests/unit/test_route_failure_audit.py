import math,unittest
from shapely.geometry import Polygon,box
from pull_over.route_failure_audit import classify,interpolate,yaw
from pull_over.geometry import footprint

class FailureAuditTests(unittest.TestCase):
    def test_initial_endcap_is_not_physical_road_end(self):
        body=Polygon(footprint(0,0,0));native=box(-.8,-2,10,2)
        self.assertEqual(classify(body,native,native,box(-10,-2,10,2),True),'START_CORRIDOR_CAP')
        self.assertFalse(native.covers(body))
    def test_other_road_coverage_does_not_authorize_route(self):
        body=box(0,0,2,2);native=box(-1,-1,1,3)
        self.assertEqual(classify(body,native,native,box(-2,-2,4,4),False),'ROUTE_CORRIDOR_SCOPE')
    def test_real_outside_union_remains_failure(self):
        body=box(0,0,2,2);native=box(-1,-1,1,3)
        self.assertEqual(classify(body,native,native,native,False),'OUTSIDE_MAPPED_ROAD_POLYGON')
    def test_interpolation_keeps_both_endpoints_and_wrapped_yaw(self):
        a=(0,0,math.pi-.01);b=(1,0,-math.pi+.01);p=interpolate(a,b)
        self.assertEqual(p[0],a);self.assertEqual(p[-1][:2],b[:2])
        self.assertLess(max(abs(x[2]-y[2])for x,y in zip(p,p[1:])),.01)
        self.assertLessEqual(max(math.dist(x[:2],y[:2])for x,y in zip(p,p[1:])),.10000001)
    def test_whole_body_not_only_rear_axle(self):
        body=Polygon(footprint(0,0,0));self.assertFalse(box(-1,-1,3,1).covers(body))
    def test_yaw_formula_uses_full_quaternion(self):
        q=dict(x=0.,y=0.,z=math.sin(.4),w=math.cos(.4))
        self.assertAlmostEqual(yaw(q),.8)
