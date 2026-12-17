"""Build the Town03 corrected_v4 map exactly as interactive_persistent_demo_v4.sh does."""
import atexit
from functools import lru_cache
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]


@lru_cache(maxsize=1)
def runtime_map():
    """Return the map path; DYNAMIC_ROUTING_TEST_MAP selects another runtime map."""
    if os.environ.get('DYNAMIC_ROUTING_TEST_MAP'):
        return Path(os.environ['DYNAMIC_ROUTING_TEST_MAP'])
    scratch = tempfile.TemporaryDirectory(prefix='town03-runtime-map-')
    atexit.register(scratch.cleanup)
    folder = Path(scratch.name) / 'Town03'
    folder.mkdir()
    speed, base, output = (folder / f'lanelet2_map.{name}osm' for name in ('speed.', 'base.', ''))
    scripts, signals = ROOT / 'scripts/maps', ROOT / 'maps/Town03_signal_ground_truth'
    def run(*command):
        subprocess.run([sys.executable, *map(str, command)], check=True, capture_output=True, text=True)
    run(ROOT / 'src/dynamic_routing/speed_limits.py', signals / 'lanelet2_map.osm', speed,
        '--speed-kmh', 60, '--signal-manifest', signals / 'lanelet2_map.manifest.json')
    run(scripts / 'add_town03_parking_lanelets.py', speed,
        ROOT / 'config/maps/town03_parking_lanes.json', base,
        '--manifest', speed.with_suffix('.manifest.json'))
    run(scripts / 'select_town03_corrected_v4.py', base,
        ROOT / 'maps/Town03_corrected_v4/source/lanelet2_map.osm', output,
        '--manifest', base.with_suffix('.manifest.json'))
    return output
