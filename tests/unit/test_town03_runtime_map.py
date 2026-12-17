"""The map derived at startup must be the exact map the session accepts."""
import hashlib
import os
from pathlib import Path
import re
import unittest

from runtime_map import runtime_map

ROOT = Path(__file__).resolve().parents[2]


@unittest.skipIf(os.environ.get('DYNAMIC_ROUTING_TEST_MAP'), 'another runtime map was selected')
class RuntimeMapTest(unittest.TestCase):
    def test_derived_map_matches_the_hash_in_the_start_script(self):
        script = (ROOT / 'scripts/run/interactive_persistent_demo_v4.sh').read_text()
        wanted = re.search(r'corrected_v4\) wanted_hash=([0-9a-f]{64})', script).group(1)
        self.assertEqual(hashlib.sha256(runtime_map().read_bytes()).hexdigest(), wanted)


if __name__ == '__main__':
    unittest.main()
