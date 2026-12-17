"""Check the experimental Town03 CARLA-ID map against its locked source map."""

import hashlib
import json
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "maps/Town03/lanelet2_map.osm"
OUTPUT = ROOT / "maps/Town03_signal_ground_truth/lanelet2_map.osm"
MANIFEST = OUTPUT.with_suffix(".manifest.json")


@unittest.skipUnless(SOURCE.exists() and OUTPUT.exists(), "Town03 map is unavailable")
class Town03SignalMapTest(unittest.TestCase):
    def test_map_hashes_and_regulatory_references(self):
        manifest = json.loads(MANIFEST.read_text())
        self.assertEqual(hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
                         manifest["source_sha256"])
        self.assertEqual(hashlib.sha256(OUTPUT.read_bytes()).hexdigest(),
                         manifest["output_sha256"])
        self.assertEqual(manifest["carla_map"], "Town03_Opt")
        records = manifest["signals"]
        self.assertEqual(len(records), 41)
        self.assertEqual(len({record["opendrive_id"] for record in records}), 29)
        self.assertEqual(len({record["regulatory_element_id"] for record in records}), 41)
        self.assertFalse({record["opendrive_id"] for record in records} &
                         set(manifest["excluded_opendrive_ids"]))

        root = ET.parse(OUTPUT).getroot()
        relations = {int(relation.get("id")): relation for relation in root.findall("relation")}
        ways = {int(way.get("id")) for way in root.findall("way")}
        for record in records:
            regulatory_id = record["regulatory_element_id"]
            regulatory = relations[regulatory_id]
            lanelet = relations[record["lanelet_id"]]
            self.assertIn(record["stop_line_id"], ways)
            self.assertTrue(any(member.get("ref") == str(regulatory_id) and
                                member.get("role") == "regulatory_element"
                                for member in lanelet.findall("member")))
            self.assertTrue(any(member.get("ref") == str(record["stop_line_id"]) and
                                member.get("role") == "ref_line"
                                for member in regulatory.findall("member")))


if __name__ == "__main__":
    unittest.main()
