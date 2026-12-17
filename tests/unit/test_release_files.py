"""Bundled maps and RViz scenario definitions."""
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCENARIOS = json.loads((ROOT / 'config/demos/town03_scenarios.json').read_text())['scenarios']
CASES = json.loads((ROOT / 'tests/integration/cases.json').read_text())


def test_map_files_match_their_manifest():
    files = json.loads((ROOT / 'maps/manifest.json').read_text())['files']
    assert files
    for entry in files:
        content = (ROOT / entry['path']).read_bytes()
        if content.startswith(b'version https://git-lfs.github.com/spec/v1'):
            # Without "git lfs pull" the pointer still names the expected content.
            assert entry['sha256'] in content.decode(), entry['path']
        else:
            assert len(content) == entry['bytes'], entry['path']
            assert hashlib.sha256(content).hexdigest() == entry['sha256'], entry['path']


def test_scenarios_have_the_five_panel_presets():
    assert sorted(SCENARIOS) == ['1', '2', '3', '4', '5']
    assert {k: len(v['actors']) for k, v in SCENARIOS.items()} == {'1': 2, '2': 40, '3': 5, '4': 10, '5': 10}


def test_scenario_vehicles_do_not_overlap():
    for number, scenario in SCENARIOS.items():
        cars = [a for a in scenario['actors'] if a.get('variant', 'open') == 'open']
        assert len({a['name'] for a in cars}) == len(cars)
        for i, a in enumerate(cars):
            for b in cars[i + 1:]:
                assert math.dist(a['pose'][:2], b['pose'][:2]) > 2.5, (number, a['name'], b['name'])


def test_every_panel_preset_has_an_integration_case():
    used = {n for case in CASES.values() if isinstance(case, dict) for n in case.get('presets', [])}
    assert used == {1, 2, 3, 4, 5}
