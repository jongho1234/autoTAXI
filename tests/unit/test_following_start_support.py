import unittest
from pull_over.shoulder_segments import joined_following_polygon
from pull_over.geometry import footprint,contained
class FollowingStartSupportTests(unittest.TestCase):
 def test_real_seam_supports_whole_body_without_widening(self):
  a=([(0,2,0),(10,2,0)],[(0,-2,0),(10,-2,0)])
  b=([(10,2,0),(20,2,0)],[(10,-2,0),(20,-2,0)])
  p=joined_following_polygon([a,b])
  self.assertFalse(contained(footprint(9,0,0),[v[:2]for v in a[0]+a[1][::-1]]))
  self.assertTrue(contained(footprint(9,0,0),p))
  self.assertFalse(contained(footprint(9,1,0),p))
 def test_nearby_gap_and_crossing_boundaries_fail(self):
  a=([(0,2,0),(10,2,0)],[(0,-2,0),(10,-2,0)])
  with self.assertRaisesRegex(ValueError,'NOT_IDENTICAL'):
   joined_following_polygon([a,([(10.01,2,0),(20,2,0)],[(10.01,-2,0),(20,-2,0)])])
  with self.assertRaisesRegex(ValueError,'NOT_SIMPLE'):
   joined_following_polygon([a,([(10,2,0),(20,-2,0)],[(10,-2,0),(20,2,0)])])
