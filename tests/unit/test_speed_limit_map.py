"""Verify that setting a simulation default cannot alter topology or explicit limits."""
import tempfile
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET

from dynamic_routing import speed_limits
from dynamic_routing.speed_limits import with_default_speed_limit


class SpeedLimitMapTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.source = Path(self.directory.name) / 'source.osm'
        self.output = Path(self.directory.name) / 'copy.osm'
        self.source.write_text('''<osm>
          <node id="1" lat="0" lon="0"/><way id="2"><nd ref="1"/></way>
          <relation id="10"><member type="way" ref="2" role="left"/>
            <tag k="type" v="lanelet"/><tag k="subtype" v="road"/></relation>
          <relation id="11"><tag k="type" v="lanelet"/><tag k="subtype" v="road"/>
            <tag k="speed_limit" v="30 km/h"/></relation>
          <relation id="12"><tag k="type" v="lanelet"/><tag k="subtype" v="road"/>
            <member type="relation" ref="20" role="regulatory_element"/></relation>
          <relation id="13"><tag k="type" v="lanelet"/><tag k="subtype" v="walkway"/></relation>
          <relation id="14"><tag k="type" v="lanelet"/><tag k="subtype" v="road"/>
            <tag k="speed_limit:vehicle" v="20 km/h"/></relation>
          <relation id="20"><tag k="type" v="regulatory_element"/>
            <tag k="subtype" v="speed_limit"/><tag k="sign_type" v="de274-40"/></relation>
        </osm>''')

    def test_only_unspecified_road_limit_changes_and_source_is_preserved(self):
        before = self.source.read_bytes()
        report = with_default_speed_limit(self.source, self.output, 60.0)
        self.assertEqual(report['changed_lanelets'], [10])
        self.assertEqual(self.source.read_bytes(), before)
        source, output = ET.fromstring(before), ET.parse(self.output).getroot()
        lane = output.find("relation[@id='10']")
        tag = lane.find("tag[@k='speed_limit']")
        self.assertEqual(tag.get('v'), '60 km/h')
        lane.remove(tag)
        self.assertEqual(ET.tostring(source), ET.tostring(output))

    def test_refuses_in_place_change(self):
        with self.assertRaises(ValueError):
            with_default_speed_limit(self.source, self.source, 60.0)

    def test_refuses_nonpositive_or_nonfinite_limits(self):
        for speed in (0.0, -1.0, float('nan'), float('inf')):
            with self.subTest(speed=speed), self.assertRaises(ValueError):
                with_default_speed_limit(self.source, self.output, speed)

    def test_signal_manifest_keeps_assignments_and_matches_derived_map(self):
        manifest = Path(self.directory.name) / 'signals.json'
        signals = [{'regulatory_element_id': 200, 'opendrive_id': '3'}]
        digest = hashlib.sha256(self.source.read_bytes()).hexdigest()
        manifest.write_text(json.dumps({'output_sha256': digest, 'signals': signals}))
        subprocess.run([sys.executable, speed_limits.__file__, str(self.source), str(self.output),
                        '--speed-kmh', '60', '--signal-manifest', str(manifest)],
                       check=True, capture_output=True)
        derived = json.loads(self.output.with_suffix('.manifest.json').read_text())
        self.assertEqual(derived['signals'], signals)
        self.assertEqual(derived['speed_limit_source_sha256'], digest)
        self.assertEqual(derived['output_sha256'], hashlib.sha256(self.output.read_bytes()).hexdigest())
        self.assertEqual(json.loads(manifest.read_text())['output_sha256'], digest)

    def test_signal_manifest_mismatch_is_rejected_before_writing(self):
        manifest = Path(self.directory.name) / 'signals.json'
        manifest.write_text(json.dumps({'output_sha256': 'wrong'}))
        result = subprocess.run([sys.executable, speed_limits.__file__, str(self.source), str(self.output),
                                 '--speed-kmh', '60', '--signal-manifest', str(manifest)],
                                capture_output=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse(self.output.exists())


if __name__ == '__main__':
    unittest.main()
