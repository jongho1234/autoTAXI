"""Visiting order of a taxi trip with several destinations."""
from types import SimpleNamespace
from unittest import mock

import pytest

from interactive_pose_manager import InteractivePoseManager, PassengerGoalUnavailable

LANE = dict(start=1, A=2, B=3, C=4)
# Directed costs. The nearest first stop (A) leads to a much longer trip than C, B, A.
COST = {('start', 'A'): 10, ('start', 'B'): 12, ('start', 'C'): 11,
        ('A', 'B'): 50, ('A', 'C'): 50, ('B', 'A'): 5, ('B', 'C'): 50, ('C', 'A'): 50, ('C', 'B'): 5}


def choose(cost):
    names = {lane: name for name, lane in LANE.items()}
    poses = {name: dict(x=float(lane), y=0., z=0.) for name, lane in LANE.items() if name != 'start'}

    def goal(_data, pose):
        lane = int(pose['x'])
        return (None, dict(route_lanelet_id=lane), SimpleNamespace(rear_axle_pose=(lane, 0., 0.)))
    manager = SimpleNamespace(
        passenger_pickup_stop=(None, 1), passenger_pickup_actual_pose=(1., 0., 0.),
        passenger_sites=object(), args=SimpleNamespace(map_path='unused'),
        log=lambda *_args, **_fields: None, read_json=lambda _name: None,
        _select_passenger_goal_for_target=goal, _passenger_lane_options=lambda _g, _s, lane: [lane],
        _passenger_directed_distance=lambda _g, a, _p, b, _q: (cost.get((names[a], names[b])), [], 0.))
    graph = SimpleNamespace(edges={}, lanelets=set(LANE.values()))
    data = dict(request_id='trip', waypoints=[poses['A'], poses['B']], dropoff=poses['C'])
    with mock.patch('dynamic_routing.lanelet_graph.LaneletGraph', return_value=graph):
        return InteractivePoseManager.select_nearest_destination_goal(manager, data)[-1]['plan']['last_selection']


def test_whole_trip_is_compared_instead_of_taking_the_nearest_stop():
    selection = choose(COST)
    assert selection['visiting_order'] == ['C', 'B', 'A']
    assert selection['total_cost_m'] == 21


def test_one_way_connections_are_respected():
    cost = {pair: value for pair, value in COST.items() if pair != ('C', 'B')}
    assert choose(cost)['visiting_order'] == ['B', 'A', 'C']


def test_no_partial_trip_when_a_destination_cannot_be_reached():
    cost = {pair: value for pair, value in COST.items() if 'B' != pair[1]}
    with pytest.raises(PassengerGoalUnavailable, match='NO_COMPLETE_VISITING_ORDER'):
        choose(cost)
