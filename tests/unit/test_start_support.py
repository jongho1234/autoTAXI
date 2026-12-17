import unittest
from shapely.geometry import box,Polygon
from pull_over.validate_start_support import support_polygon

class SupportTests(unittest.TestCase):
    def test_only_actual_predecessor_behind_exact_cap(self):
        # Road points forward along +x; width is retained, never inflated.
        l=[(0,2),(10,2)];r=[(0,-2),(10,-2)]
        s=support_polygon(box(-10,-2,0,2),l,r,l,r)
        self.assertAlmostEqual(s.area,1.51*4)
        self.assertEqual(s.bounds,(-1.51,-2.,0.,2.))
    def test_incorrect_native_cap_rejected(self):
        l=[(0,2),(10,2)];r=[(0,-2),(10,-2)]
        with self.assertRaises(ValueError):support_polygon(box(-10,-2,0,2),l,r,[(1,2)],r)
    def test_narrow_predecessor_not_widened(self):
        l=[(0,2),(10,2)];r=[(0,-2),(10,-2)]
        s=support_polygon(box(-10,-1,0,1),l,r,l,r)
        self.assertEqual(s.bounds,(-1.51,-1.,0.,1.))
    def test_side_intrusion_not_covered(self):
        l=[(0,2),(10,2)];r=[(0,-2),(10,-2)]
        s=support_polygon(box(-10,-2,0,2),l,r,l,r).union(box(0,-2,10,2))
        self.assertFalse(s.covers(box(1,1,2,2.1)))
