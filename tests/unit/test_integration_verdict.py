"""The judgement used by the CARLA integration tests."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'integration'))
from verdict import FAIL, NOT_TESTED, PASS, evaluate, follow_seconds, passed_actors, returned_to_first_lane  # noqa: E402


def row(x, y=0., lane=(1, 2), **extra):
    return dict(t=float(x), x=float(x), y=y, speed=5., lane=list(lane) if lane else None, **extra)


def test_passing_a_parked_car_needs_to_get_ahead_of_it():
    cars = {'car': (10., 0., 0.)}
    assert passed_actors([row(0, 3.5), row(8, 3.5), row(11, 3.5)], cars) == {'car': 3.5}
    assert passed_actors([row(0, 3.5), row(8, 3.5)], cars) == {}


def test_a_distant_road_does_not_count_as_passing():
    assert passed_actors([row(0, 60.), row(20, 60.)], {'car': (10., 0., 0.)}) == {}


def test_lane_return_requires_leaving_and_coming_back():
    out, back = row(1, lane=(1, 3)), row(2)
    assert returned_to_first_lane([row(0), out, back]) is True
    assert returned_to_first_lane([row(0), out]) is False
    assert returned_to_first_lane([row(0), row(1), row(2)]) is False
    assert returned_to_first_lane([row(0, lane=None)]) is None


def test_following_needs_similar_speed_and_distance():
    near = [row(t, lead=dict(gap=12., speed=4.5)) for t in range(5)]
    far = [row(t, lead=dict(gap=60., speed=4.5)) for t in range(5)]
    limits = dict(max_gap_m=30, max_speed_difference_mps=1.5)
    assert follow_seconds(near, limits) == 4.
    assert follow_seconds(far, limits) == 0.


def test_pass_fail_and_not_tested_are_distinct():
    criteria = dict(max_collisions=0, arrived=True)
    trace = [row(0)]
    assert evaluate(dict(trace=trace, collisions=[], arrived=True), criteria)['status'] == PASS
    assert evaluate(dict(trace=trace, collisions=['walker'], arrived=True), criteria)['status'] == FAIL
    assert evaluate(dict(trace=trace, collisions=[], arrived=False), criteria)['status'] == FAIL
    assert evaluate(dict(trace=trace, collisions=None, arrived=True), criteria)['status'] == NOT_TESTED
    assert evaluate(dict(setup_error='no Route'), criteria) == dict(
        status=NOT_TESTED, reason='no Route', checks={})
    assert evaluate(dict(trace=trace), {})['status'] == NOT_TESTED


def test_missing_vehicles_fail_the_spawn_check():
    criteria = dict(spawned=True)
    assert evaluate(dict(spawn=dict(expected=4, present=3)), criteria)['status'] == FAIL
    assert evaluate(dict(spawn=dict(expected=0, present=0)), criteria)['status'] == FAIL
    assert evaluate(dict(spawn=dict(expected=4, present=4)), criteria)['status'] == PASS
