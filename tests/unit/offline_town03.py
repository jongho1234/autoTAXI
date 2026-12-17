"""Static CARLA Town03 map queries without a simulator.

The production code only reads static Waypoints through carla.Client. Here the
same carla.Map class is built from the OpenDRIVE file exported from Town03.
"""
from contextlib import contextmanager
from importlib.util import find_spec
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
XODR = ROOT / 'config/maps/town03_lane_change_evidence/runtime_Town03.xodr'
AVAILABLE = bool(find_spec('carla')) and XODR.is_file()


@contextmanager
def offline_carla():
    import carla
    town = carla.Map('Town03', XODR.read_text())

    class World:
        def get_map(self):
            return town

    class Client:
        def __init__(self, *_):
            pass

        def set_timeout(self, _):
            pass

        def get_world(self):
            return World()

    with patch.object(carla, 'Client', Client):
        yield town
