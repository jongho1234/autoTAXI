import unittest
from dataclasses import replace
from pull_over.geometry import footprint,contained,valid_polygon
from pull_over.manager import Candidate,reject_reason,ValidationStatus
class GeometryTests(unittest.TestCase):
    def test_full_vehicle_and_margin(self):
        poly=[(-10,-1.25),(10,-1.25),(10,1.25),(-10,1.25)]
        self.assertTrue(contained(footprint(0,0,0),poly))
        self.assertFalse(contained(footprint(0,.3,0),poly))
    def test_concave_notch_between_corners(self):
        poly=[(-5,-3),(5,-3),(5,3),(1,3),(1,0),(0,0),(0,3),(-5,3)]
        self.assertFalse(contained(footprint(0,0,0),poly))
    def test_invalid_polygon(self):
        self.assertFalse(valid_polygon([(0,0),(2,2),(0,2),(2,0)]))
    def test_touching_not_safe(self):
        self.assertFalse(contained([(-1,-1),(1,-1),(1,1),(-1,1)],[(-1,-1),(1,-1),(1,1),(-1,1)]))
    def test_filters(self):
        c=Candidate('a','1',('2',),0,0,0,3,40,1,-1,junction_distance=30)
        self.assertEqual(reject_reason(replace(c,footprint_clear=False)),'FOOTPRINT_CONSTRAINT')
        self.assertEqual(reject_reason(replace(c,crosswalk_distance=5)),'CROSSWALK_CONSTRAINT')
        self.assertEqual(reject_reason(replace(c,legal_permission=False)),'STOPPING_PROHIBITED')
