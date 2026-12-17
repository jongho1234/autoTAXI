import sys
import tempfile
import unittest
from pathlib import Path

from shapely.geometry import Polygon

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
from pull_over.drivable_area import drivable_area


class DrivableAreaTest(unittest.TestCase):
    def test_exact_osm_lanelet_union_covers_body_across_shared_boundary(self):
        xml='''<osm>
          <node id="1"><tag k="local_x" v="0"/><tag k="local_y" v="0"/></node>
          <node id="2"><tag k="local_x" v="0"/><tag k="local_y" v="10"/></node>
          <node id="3"><tag k="local_x" v="2"/><tag k="local_y" v="10"/></node>
          <node id="4"><tag k="local_x" v="2"/><tag k="local_y" v="0"/></node>
          <node id="5"><tag k="local_x" v="4"/><tag k="local_y" v="10"/></node>
          <node id="6"><tag k="local_x" v="4"/><tag k="local_y" v="0"/></node>
          <way id="10"><nd ref="1"/><nd ref="2"/></way>
          <way id="11"><nd ref="4"/><nd ref="3"/></way>
          <way id="12"><nd ref="4"/><nd ref="3"/></way>
          <way id="13"><nd ref="6"/><nd ref="5"/></way>
          <relation id="100"><member type="way" ref="10" role="left"/><member type="way" ref="11" role="right"/><tag k="type" v="lanelet"/><tag k="subtype" v="road"/></relation>
          <relation id="101"><member type="way" ref="12" role="left"/><member type="way" ref="13" role="right"/><tag k="type" v="lanelet"/><tag k="subtype" v="road_shoulder"/></relation>
        </osm>'''
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'map.osm';path.write_text(xml)
            area,invalid,_=drivable_area(path)
            self.assertEqual(invalid,())
            self.assertTrue(area.covers(Polygon([(1.5,2),(2.5,2),(2.5,3),(1.5,3)])))

    def test_invalid_lanelet_is_reported_and_never_buffered(self):
        xml='''<osm>
          <node id="1"><tag k="local_x" v="0"/><tag k="local_y" v="0"/></node>
          <node id="2"><tag k="local_x" v="2"/><tag k="local_y" v="2"/></node>
          <node id="3"><tag k="local_x" v="0"/><tag k="local_y" v="2"/></node>
          <node id="4"><tag k="local_x" v="2"/><tag k="local_y" v="0"/></node>
          <way id="10"><nd ref="1"/><nd ref="2"/></way>
          <way id="11"><nd ref="3"/><nd ref="4"/></way>
          <relation id="100"><member type="way" ref="10" role="left"/><member type="way" ref="11" role="right"/><tag k="type" v="lanelet"/><tag k="subtype" v="road"/></relation>
        </osm>'''
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'invalid.osm';path.write_text(xml)
            with self.assertRaisesRegex(ValueError,'NO_VALID_DRIVABLE_LANELET_POLYGONS'):
                drivable_area(path)


if __name__=='__main__':unittest.main()
