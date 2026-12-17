"""Real gui-1-2-2f8f4ad1 rejection; never approve a planner goal kink."""
import json
import math
from pathlib import Path
from pull_over.geometry import footprint
from shapely.geometry import Polygon


def test_recorded_recovery_goal_kink_remains_blocked_without_tolerance():
    data = json.loads((Path(__file__).resolve().parents[1]/'fixtures/gui_recovery_native_goal_kink.json').read_text())
    native = Polygon(data['native_left_bound'] + list(reversed(data['native_right_bound'])))
    body = Polygon(footprint(*data['failing_pose']))
    assert native.is_valid
    assert not native.covers(body)
    assert body.difference(native).area > 0
    a,b = data['segment_start_pose'], data['segment_end_pose']
    yaw_delta = (b[2]-a[2]+math.pi)%(2*math.pi)-math.pi
    assert abs(yaw_delta) > math.radians(30)
    assert data['map_contains_body'] is True
    # Isolate the cause: the position and exact original destination fit.
    # Only the generated connector heading makes the padded body leave bounds.
    x,y,_ = data['failing_pose']
    assert native.covers(Polygon(footprint(x,y,a[2])))
    assert native.covers(Polygon(footprint(122.30551147460938,-58.850120544433594,math.pi)))


def test_installed_native_generator_zero_radius_retains_safe_upstream_geometry():
    root = Path(__file__).resolve().parents[2]/'tests/fixtures/pull_over_evidence/phase23_c/native_goal_connector_repro'
    data=json.loads((root/'input.json').read_text())
    output=json.loads((root/'output.json').read_text())
    native=Polygon(data['left_bound']+data['right_bound'][::-1])
    unchanged=output['0.000000']
    assert len(unchanged)==len(data['points'])
    assert all(math.dist(a,b)<1e-10 for a,b in zip(unchanged,data['points']))
    assert any(not native.covers(Polygon(footprint(*p))) for p in output['0.500000'])
    # Same dense full-body check used in GUI admission: no cropped horizon,
    # area epsilon, reduced margin or amended output orientations.
    for a,b in zip(unchanged,unchanged[1:]):
        delta=(b[2]-a[2]+math.pi)%(2*math.pi)-math.pi
        count=max(1,math.ceil(math.dist(a[:2],b[:2])/.1),math.ceil(abs(delta)/math.radians(.5)))
        for j in range(count+1):
            t=j/count
            assert native.covers(Polygon(footprint(a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1]),a[2]+t*delta)))
