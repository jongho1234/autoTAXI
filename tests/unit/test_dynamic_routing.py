"""Integration tests against the installed Town03 Lanelet2 map, not a mock grid."""
import json
import math
import os
import tempfile
from pathlib import Path
from importlib.util import find_spec
import unittest

ROOT = Path(__file__).resolve().parents[2]
MAP = Path(os.environ.get('DYNAMIC_ROUTING_TEST_MAP',
                          ROOT / 'maps/Town03/lanelet2_map.osm'))
from offline_town03 import AVAILABLE as TOWN03_XODR, offline_carla


@unittest.skipUnless(find_spec('lanelet2'), 'Lanelet2 Python environment required')
class SecondShortestTest(unittest.TestCase):
    def test_road_classes_match_exhaustive_ranking_and_exclude_return_trips(self):
        from types import SimpleNamespace
        from dynamic_routing.lanelet_graph import dijkstra
        from dynamic_routing.road_network import second_road_path, road_path_signature
        graph = SimpleNamespace(lanelets=dict.fromkeys(range(1,10)),
            lengths={1:1.,2:2.,3:3.,4:2.,5:5.,6:1.,7:1.,8:1.,9:8.},
            edges={1:[2,3,5,6],2:[3,4],3:[4],4:[7],5:[4],6:[8],7:[],8:[9],9:[4]})
        network={'lane_to_edge':{1:10,2:20,3:20,4:30,5:50,6:60,7:40,8:50,9:60}}
        for blocked,penalties in ((set(),{}),({5},{}),(set(),{2:10.,3:10.})):
            with self.subTest(blocked=blocked,penalties=penalties):
                costs=SimpleNamespace(blocked=blocked,penalty=lambda lane:penalties.get(lane,0.))
                classes={}
                def enumerate_paths(path):
                    if path[-1]==7:
                        roads=road_path_signature(path,network)
                        if len(roads)==len(set(roads)):
                            amount=sum(graph.lengths[l]+costs.penalty(l) for l in path)
                            classes[roads]=min(classes.get(roads,math.inf),amount)
                        return
                    for lane in graph.edges[path[-1]]:
                        if lane not in path and lane not in blocked: enumerate_paths(path+[lane])
                enumerate_paths([1])
                first,amount,_=dijkstra(graph,1,7,costs)
                report={}
                second,value=second_road_path(graph,network,first,costs,diagnostics=report)
                ranked=sorted(classes.values())
                self.assertAlmostEqual(amount,ranked[0])
                self.assertTrue(report['search_complete'])
                if len(ranked)==1:
                    self.assertFalse(second)
                else:
                    self.assertAlmostEqual(value,ranked[1])
                    roads=road_path_signature(second,network)
                    self.assertNotEqual(roads,road_path_signature(first,network))
                    self.assertEqual(len(roads),len(set(roads)))
                    self.assertEqual(len(second),len(set(second)))

    def test_yen_rank_two_matches_exhaustive_simple_paths(self):
        from types import SimpleNamespace
        from dynamic_routing.lanelet_graph import dijkstra
        from dynamic_routing.road_network import second_shortest_path
        # Shared prefix/suffix, ties, cycles, blocks and changed penalties.
        graph = SimpleNamespace(lanelets=dict.fromkeys(range(1, 9)),
            lengths={1: 1., 2: 2., 3: 3., 4: 3., 5: 4., 6: 1., 7: 2., 8: 1.},
            edges={1:[2], 2:[3,4,5], 3:[2,6], 4:[3,6], 5:[7], 6:[8], 7:[6], 8:[]})
        for blocked, penalties in ((set(), {}), ({3}, {}), ({3,4}, {}),
                                   (set(), {3:20.}), ({6}, {})):
            with self.subTest(blocked=blocked, penalties=penalties):
                costs = SimpleNamespace(blocked=blocked, penalty=lambda lane: penalties.get(lane,0.))
                reference = []
                def enumerate_paths(path):
                    if path[-1] == 8:
                        reference.append((sum(graph.lengths[l]+costs.penalty(l) for l in path), path))
                        return
                    for target in graph.edges[path[-1]]:
                        if target not in path and target not in blocked:
                            enumerate_paths(path+[target])
                enumerate_paths([1])
                reference.sort()
                first, first_cost, _ = dijkstra(graph,1,8,costs)
                report = {}
                second, amount = second_shortest_path(graph,first,costs,diagnostics=report)
                if len(reference) < 2:
                    self.assertFalse(second)
                    continue
                self.assertAlmostEqual(first_cost,reference[0][0])
                self.assertAlmostEqual(amount,reference[1][0])
                self.assertIn((amount,second),reference)
                self.assertNotEqual(first,second)
                self.assertEqual(len(second),len(set(second)))
                self.assertTrue(report['search_complete'])
                self.assertEqual((second[0],second[-1]),(first[0],first[-1]))


@unittest.skipUnless(MAP.exists() and TOWN03_XODR and find_spec('lanelet2') and find_spec('rclpy'),
                     'Town03/ROS Lanelet2 integration environment required')
class RoadNetworkTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import yaml
        from dynamic_routing.lanelet_graph import LaneletGraph
        from dynamic_routing.road_network import load_road_metadata, build_road_network, simplify_display
        cls.graph = LaneletGraph(str(MAP))
        cls.original = {lane: tuple(targets) for lane, targets in cls.graph.edges.items()}
        with tempfile.TemporaryDirectory() as scratch, offline_carla():
            cls.metadata = load_road_metadata(cls.graph, MAP, Path(scratch) / 'road-metadata.json')
        cls.network = build_road_network(cls.graph, cls.metadata)
        cls.view = simplify_display(cls.graph, cls.network, cls.metadata)
        cls.config = yaml.safe_load((Path(__file__).resolve().parents[2] /
                                     'config/dynamic_routing.yaml').read_text())['dynamic_routing']

    def setUp(self):
        from dynamic_routing.cost_model import CostModel
        self.costs = CostModel(self.config)

    def test_graph_provenance_and_no_routing_mutation(self):
        g, n = self.graph, self.network
        self.assertEqual(self.original, {lane: tuple(targets) for lane, targets in g.edges.items()})
        self.assertEqual(set(g.lines), set(n['lane_to_edge']) | set(n['lane_to_node']))
        self.assertFalse(set(n['lane_to_edge']) & set(n['lane_to_node']))
        self.assertLess(len(n['edges']), len(g.lines) / 2)
        for lane_id, lane in g.lanelets.items():
            legal = {int(other.id) for other in g.routing.following(lane)}
            legal.update(int(other.id) for other in (g.routing.left(lane), g.routing.right(lane))
                         if other is not None)
            self.assertEqual(set(g.edges[lane_id]), legal & set(g.lanelets))
        for edge in n['edges'].values():
            # No unrelated crossing may be collapsed into a physical road.
            self.assertEqual({self.metadata[lane]['road'] for lane in edge['lanelets']},
                             {edge['road_id']})
            self.assertEqual(tuple(edge['line'][0]), n['nodes'][edge['nodes'][0]])
            self.assertEqual(tuple(edge['line'][-1]), n['nodes'][edge['nodes'][1]])

    def test_roundabout_ring_and_direction_remain(self):
        from dynamic_routing.road_network import roundabout_junctions
        protected, rings = roundabout_junctions(self.graph, self.metadata)
        self.assertTrue(protected)
        self.assertEqual(len(rings), 1)
        for lane in rings[0]['lanes']:
            edge = self.network['edges'][self.network['lane_to_edge'][lane]]
            self.assertGreater(len(edge['line']), 3)
            # Ring geometry is never a straight shortcut through the center.
            self.assertGreater(min(math.dist(point[:2], rings[0]['center'])
                                   for point in edge['line']), 12)
            self.assertEqual(tuple(self.graph.edges[lane]), self.original[lane])

    def test_all_directional_costs_and_exact_route_sum(self):
        from dynamic_routing.road_network import road_edge_costs, route_contributions
        from dynamic_routing.lanelet_graph import dijkstra, route_cost
        values = road_edge_costs(self.graph, self.network, self.costs)
        self.assertEqual(set(values), set(self.network['edges']))
        for value in values.values():
            self.assertTrue(value['directions'])
            for direction in value['directions']:
                self.assertIsNotNone(direction['total'])
                self.assertAlmostEqual(direction['total'], direction['base'] + direction['transition'] +
                                       direction['congestion'] + direction['obstacle'])
        path, amount, _ = dijkstra(self.graph, 3805, 1986, self.costs)
        parts = route_contributions(self.graph, self.network, path, self.costs)
        self.assertEqual([lane for part in parts for lane in part['lanelets']], path)
        self.assertAlmostEqual(sum(part['total'] for part in parts), amount)
        self.assertAlmostEqual(amount, route_cost(self.graph, path, self.costs))

    def test_alternative_uses_a_different_physical_road(self):
        from dynamic_routing.lanelet_graph import dijkstra, dijkstra_via
        from dynamic_routing.road_network import best_road_alternative, road_sequence
        path, amount, _ = dijkstra(self.graph, 3805, 1986, self.costs)
        alternative, alternate_cost = best_road_alternative(
            self.graph, self.network, path, [], self.costs, {(2346, 11640)})
        self.assertTrue(alternative)
        self.assertGreater(alternate_cost, amount)
        self.assertTrue(set(road_sequence(alternative, self.network)) -
                        set(road_sequence(path, self.network)))
        for source, target in zip(alternative, alternative[1:]):
            self.assertIn(target, self.graph.edges[source])
        # The live waypoint corridor has lane alternatives, but no road detour.
        live, _, _ = dijkstra_via(self.graph, 1048, 3022, [2369], self.costs)
        self.assertEqual(best_road_alternative(self.graph, self.network, live, [2369],
                                             self.costs, {(2346, 11640)}, self.view)[0], [])

    def test_road_block_and_congestion_choose_detour(self):
        from dynamic_routing.lanelet_graph import dijkstra
        from dynamic_routing.road_network import road_sequence, road_edge_costs
        normal, normal_cost, _ = dijkstra(self.graph, 3805, 1986, self.costs)
        edge_id = self.network['lane_to_edge'][2160]
        members = self.network['edges'][edge_id]['lanelets']
        self.costs.update({'blocked_lanelets': members})
        blocked, cost, _ = dijkstra(self.graph, 3805, 1986, self.costs)
        self.assertTrue(blocked)
        self.assertGreater(cost, normal_cost)
        self.assertNotIn(edge_id, road_sequence(blocked, self.network))
        for direction in road_edge_costs(self.graph, self.network, self.costs)[edge_id]['directions']:
            self.assertIsNone(direction['total'])
            self.assertGreater(direction['base'], 0)
        self.costs.update({'traffic_counts': {str(lane): 4 for lane in members}})
        traffic, _, _ = dijkstra(self.graph, 3805, 1986, self.costs)
        self.assertNotIn(edge_id, road_sequence(traffic, self.network))
        self.assertTrue(set(members) <= self.costs.congested())
        values = road_edge_costs(self.graph, self.network, self.costs)[edge_id]
        self.assertTrue(all(d['congestion'] > 0 for d in values['directions']))

    def test_markers_nodes_dashes_status_priority_and_clear(self):
        from builtin_interfaces.msg import Time
        from dynamic_routing.lanelet_graph import dijkstra
        from dynamic_routing.road_network import best_road_alternative, road_sequence
        from dynamic_routing.visualization import graph_markers, alternative_markers, route_markers, BLOCKED
        stamp = Time()
        path, _, _ = dijkstra(self.graph, 3805, 1986, self.costs)
        alternative, _ = best_road_alternative(self.graph, self.network, path, [], self.costs)
        markers = graph_markers(self.graph, self.costs, stamp, self.network).markers
        self.assertEqual(len([m for m in markers if m.ns == 'road_edges']), len(self.network['edges']))
        self.assertEqual(len([m for m in markers if m.ns == 'road_nodes']), len(self.network['nodes']))
        dashed = alternative_markers(self.graph, alternative, stamp, self.network, path).markers
        roads = [m for m in dashed if m.ns == 'alternative_roads']
        self.assertTrue(all(m.id not in road_sequence(path, self.network) for m in roads))
        self.assertTrue(all(m.type == m.LINE_LIST for m in roads))
        self.assertEqual(len(alternative_markers(self.graph, [], stamp, self.network).markers), 1)
        lane = path[0]
        self.costs.update({'blocked_lanelets': [lane]})
        chosen = route_markers(self.graph, self.costs, path, None, None, stamp, self.network).markers
        blocked = next(m for m in chosen if m.id == self.network['lane_to_edge'][lane] and m.ns == 'optimal_road')
        self.assertAlmostEqual(blocked.color.r, BLOCKED[0])
        self.assertEqual(chosen[0].action, chosen[0].DELETEALL)

    def test_display_contraction_ring_witnesses_and_cost_341(self):
        from collections import Counter
        from builtin_interfaces.msg import Time
        from dynamic_routing.lanelet_graph import dijkstra_via
        from dynamic_routing.road_network import display_route_sections, road_edge_costs, audit_connectivity
        from dynamic_routing.visualization import graph_markers, NODE
        v = self.view
        self.assertLess(len(v['nodes']), len(self.network['nodes']))
        self.assertEqual(len(v['ports']), 4)
        self.assertEqual(len(v['sectors']), 4)
        for edge in v['sectors']:
            data = v['edges'][edge]
            self.assertEqual(len(data['line']), 3)
            self.assertGreater(min(math.dist(p[:2], v['center']) for p in data['line']), 12)
            for source, target in zip(data['witness_lanelets'], data['witness_lanelets'][1:]):
                self.assertIn(target, self.graph.edges[source])
        self.assertTrue(any(not v['edges'][edge]['approach_exit_available'] for edge in v['sectors']))
        p, amount, _ = dijkstra_via(self.graph, 1048, 3022, [2369], self.costs)
        parts = display_route_sections(self.graph, v, p, self.costs)
        self.assertAlmostEqual(amount, 341.597451684805)
        self.assertEqual(Counter(lane for part in parts for lane in part['lanelets']), Counter(p))
        self.assertAlmostEqual(sum(item['total'] for item in parts), amount)
        for item in parts:
            self.assertAlmostEqual(item['total'], item['base'] + item['transition'] +
                                   item['congestion'] + item['obstacle'])
        # Display IDs depend on the selected map. Identify the same physical
        # road by its unchanged Lanelet witness, retaining exact cost checks.
        edge6 = next(item for item in parts if 2390 in item['lanelets'])
        self.assertAlmostEqual(edge6['base'], 70.39094169067191)
        self.assertAlmostEqual(edge6['transition'], 31.656720812842536)
        values = road_edge_costs(self.graph, v, self.costs)
        self.assertEqual(set(values), set(v['edges']))
        self.assertTrue(all(item['directions'] for item in values.values()))
        audit = audit_connectivity(self.graph, self.network, v)
        self.assertFalse(audit['directed_following_links_lost'])
        gap = next(item for item in audit['near_but_not_connected'] if item['from_lanelet'] == 7622)
        self.assertEqual(gap['to_lanelet'], 1013)
        self.assertEqual(gap['classification'], 'A_MAP_TOPOLOGY_GAP')
        markers = graph_markers(self.graph, self.costs, Time(), v).markers
        nodes = [m for m in markers if m.ns == 'road_nodes']
        self.assertTrue(all(abs(m.color.r-NODE[0]) < .001 for m in nodes))
        self.assertGreaterEqual(len([m for m in markers if m.ns == 'directions']), 4)

    def test_alternative_can_keep_original_roads_and_insert_a_detour(self):
        from types import SimpleNamespace
        from dynamic_routing.road_network import best_road_alternative
        g = SimpleNamespace(lanelets={i: None for i in range(1,7)}, lengths={i: 1 for i in range(1,7)},
            edges={1:[2],2:[3,5],3:[4],4:[],5:[6],6:[3]})
        n = {'lane_to_edge': {1:10,2:20,3:30,4:30,5:40,6:40}}
        report = {}
        path, amount = best_road_alternative(g,n,[1,2,3,4],[],self.costs,diagnostics=report)
        self.assertEqual(path,[1,2,5,6,3,4])
        self.assertEqual(amount,6)
        self.assertTrue(report['search_complete'])

    def test_no_alternative_reason_and_display_labels(self):
        from builtin_interfaces.msg import Time
        from dynamic_routing.road_network import best_road_alternative, display_route_sections, road_edge_costs
        from dynamic_routing.lanelet_graph import dijkstra_via
        from dynamic_routing.visualization import road_cost_markers, cost_label_markers
        p, amount, _ = dijkstra_via(self.graph,1048,3022,[2369],self.costs)
        report = {}
        alternate, _ = best_road_alternative(self.graph,self.network,p,[2369],self.costs,
            {(2346,11640)},self.view,report)
        self.assertFalse(alternate)
        self.assertTrue(report['search_complete'])
        self.assertEqual(report['examined_paths'],3)
        parts = display_route_sections(self.graph,self.view,p,self.costs)
        values = road_edge_costs(self.graph,self.view,self.costs)
        labels = road_cost_markers(self.view,values,Time(),parts).markers
        road_id = next(item['edge'] for item in parts if 2390 in item['lanelets'])
        chosen = next(marker for marker in labels if marker.id==road_id and marker.ns=='road_costs')
        expected = sum(d['total'] for d in values[road_id]['directions']) / len(values[road_id]['directions'])
        self.assertEqual(f'Road {road_id}\nAvg: {expected:.1f}', chosen.text)
        waiting = cost_label_markers(self.view,math.inf,math.inf,Time(),False,'WAITING FOR START AND GOAL')
        # Totals/status moved to the existing Qt panel; this topic clears the
        # former Ogre text instead of duplicating the panel's Korean labels.
        self.assertEqual(len(waiting.markers),1)
        self.assertEqual(waiting.markers[0].action,waiting.markers[0].DELETEALL)

    def test_merged_route_is_clipped_at_start_and_goal(self):
        from builtin_interfaces.msg import Time
        from dynamic_routing.lanelet_graph import dijkstra_via
        from dynamic_routing.visualization import route_markers
        p,_,_ = dijkstra_via(self.graph,1048,3022,[2369],self.costs)
        start = self.graph.lines[1048][0][:2]
        goal = self.graph.lines[3022][-1][:2]
        markers = route_markers(self.graph,self.costs,p,start,goal,Time(),self.view).markers
        first = next(m for m in markers if m.ns=='optimal_road' and m.id==self.view['lane_to_edge'][1048])
        last = next(m for m in markers if m.ns=='optimal_road' and m.id==self.view['lane_to_edge'][3022])
        self.assertLessEqual(max(point.x for point in first.points),start[0]+2)
        self.assertLess(math.dist((first.points[0].x,first.points[0].y),start),4)
        self.assertLess(math.dist((last.points[-1].x,last.points[-1].y),goal),4)

    def test_no_route_when_start_road_is_blocked(self):
        from dynamic_routing.lanelet_graph import dijkstra
        edge_id = self.network['lane_to_edge'][3805]
        self.costs.update({'blocked_lanelets': self.network['edges'][edge_id]['lanelets']})
        path, cost, _ = dijkstra(self.graph, 3805, 1986, self.costs)
        self.assertEqual(path, [])
        self.assertTrue(math.isinf(cost))

    def test_only_verified_general_junction_turns_are_hidden(self):
        from dynamic_routing.road_network import simplify_display, audit_connectivity
        # Reproduce the previous display without the independent junction vote.
        labels = {lane: {**info, 'display_junction': None if not info['trusted']
                         else info['junction']} for lane, info in self.metadata.items()}
        before = simplify_display(self.graph, self.network, labels)
        # Two verified junction contractions each remove one node/two edges;
        # unrelated map additions must not change this semantic contract.
        self.assertEqual(len(before['nodes'])-len(self.view['nodes']), 2)
        self.assertEqual(len(before['edges'])-len(self.view['edges']), 4)
        expected = {frozenset({10042, 10099}), frozenset({5606, 5665})}
        self.assertEqual({frozenset(d['lanelets']) for d in self.view['junctions'].values()}, expected)
        for data in self.view['junctions'].values():
            members = set(data['lanelets'])
            for lane in members:
                self.assertTrue(self.graph.routing.previous(self.graph.lanelets[lane]))
                self.assertTrue(self.graph.routing.following(self.graph.lanelets[lane]))
                self.assertEqual(self.metadata[lane]['display_junction'], data['junction_id'])
                self.assertNotIn(lane, self.view['lane_to_edge'])
        # The protected polygon, ports, witnesses and costs use identical data.
        self.assertEqual(before['ports'], self.view['ports'])
        for sector in before['sectors']:
            self.assertEqual(before['edges'][sector], self.view['edges'][sector])
        for edge in self.view['edges'].values():
            if not edge.get('ring_sector'):
                self.assertEqual(tuple(edge['line'][0]), self.view['nodes'][edge['nodes'][0]])
                self.assertEqual(tuple(edge['line'][-1]), self.view['nodes'][edge['nodes'][1]])
        self.assertEqual(audit_connectivity(self.graph,self.network,before)['near_but_not_connected'],
                         audit_connectivity(self.graph,self.network,self.view)['near_but_not_connected'])

    def test_hidden_turn_cost_and_block_state_are_preserved(self):
        from collections import Counter
        from builtin_interfaces.msg import Time
        from dynamic_routing.lanelet_graph import dijkstra
        from dynamic_routing.road_network import display_route_sections, cost_parts
        from dynamic_routing.visualization import graph_markers, BLOCKED, CONGESTED
        for start, goal, turn in ((1598,3805,10042), (2516,4789,5606)):
            node = next(key for key,data in self.view['junctions'].items() if turn in data['lanelets'])
            path, amount, _ = dijkstra(self.graph,start,goal,self.costs)
            self.assertIn(turn,path)
            parts = display_route_sections(self.graph,self.view,path,self.costs)
            self.assertEqual(Counter(lane for p in parts for lane in p['lanelets']),Counter(path))
            actual = cost_parts(self.graph,path,self.costs,self.network['transition_lanes'])
            for field in ('base','transition','congestion','obstacle','total'):
                self.assertAlmostEqual(sum(p[field] for p in parts),actual[field])
            self.assertAlmostEqual(actual['total'],amount)
            for override, rgb in (({'blocked_lanelets':[turn]},BLOCKED),
                                  ({'traffic_counts':{str(turn):4}},CONGESTED)):
                self.costs.update(override)
                marker = next(m for m in graph_markers(self.graph,self.costs,Time(),self.view).markers
                              if m.ns=='road_nodes' and m.id==node)
                self.assertAlmostEqual(marker.color.r,rgb[0])
                self.assertAlmostEqual(marker.color.g,rgb[1])
            self.costs.update({})


@unittest.skipUnless(MAP.exists() and TOWN03_XODR and find_spec('lanelet2') and find_spec('rclpy'),
                     'Town03/ROS Lanelet2 integration environment required')
class Town03GapRepairTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import yaml
        import tempfile
        from dynamic_routing.lanelet_graph import LaneletGraph
        from dynamic_routing.map_repairs import prepare_town03_map, sha256
        from dynamic_routing.road_network import load_road_metadata, build_road_network, simplify_display
        cls.original = LaneletGraph(str(MAP))
        cls.source_sha = sha256(MAP)
        # Never write generated test maps or metadata into an operating session.
        scratch = tempfile.TemporaryDirectory(prefix='dynamic-map-repair-test-')
        cls.addClassCleanup(scratch.cleanup)
        with offline_carla():
            path, cls.report = prepare_town03_map(MAP, scratch.name, cls.original)
            cls.graph = LaneletGraph(path)
            metadata = load_road_metadata(cls.graph,path,
                str(Path(scratch.name) / 'repaired-metadata.json'))
        cls.before_network = build_road_network(cls.original,
            {lane:info for lane,info in metadata.items() if lane in cls.original.lanelets})
        cls.network = build_road_network(cls.graph,metadata,cls.before_network)
        cls.before_view = simplify_display(cls.original,cls.before_network,metadata)
        cls.view = simplify_display(cls.graph,cls.network,metadata)
        cls.config = yaml.safe_load((Path(__file__).resolve().parents[2] /
                                     'config/dynamic_routing.yaml').read_text())['dynamic_routing']

    def setUp(self):
        from dynamic_routing.cost_model import CostModel
        self.costs = CostModel(self.config)

    def test_source_road30_to_display57_shared_renderer_result(self):
        from types import SimpleNamespace
        from dynamic_routing.lanelet_graph import dijkstra, route_cost
        from dynamic_routing.road_network import second_road_path, road_path_signature, display_route_sections
        from dynamic_routing.visualization import route_edges
        # CARLA Road30 is display Edge37. The old integrated tooltip mixed
        # those namespaces; independent visualization uses display edge IDs.
        # IDs below are 3 lower than first recorded (numbering follows the map);
        # former edge 58 is an internal junction turn the display now folds.
        self.assertEqual(self.view['edges'][37]['road_id'], 30)
        graph = SimpleNamespace(lanelets=self.original.lanelets, lengths=self.original.lengths,
            edges={a:[b for b in targets if [a,b] not in self.config.get('excluded_transitions', [])]
                   for a,targets in self.original.edges.items()})
        primary, cost, _ = dijkstra(graph, 2432, 5444, self.costs)
        report = {}
        alternate, alt_cost = second_road_path(graph, self.network, primary, self.costs,
            display_view=self.view, diagnostics=report)
        self.assertEqual(road_path_signature(primary, self.network, self.view), (37,54))
        self.assertEqual(road_path_signature(alternate, self.network, self.view),
                         (37,53,55,72,16,10,13,14,15,54))
        self.assertTrue(report['search_complete'])
        for path, amount in ((primary,cost), (alternate,alt_cost)):
            independent = route_edges(self.graph, self.view, path, self.costs)
            integrated = {r['edge'] for r in display_route_sections(self.graph,self.view,path,self.costs)}
            self.assertEqual(independent, integrated)
            self.assertAlmostEqual(route_cost(graph,path,self.costs), amount)

    def test_whitelist_geometry_original_file_and_one_way(self):
        from dynamic_routing.map_repairs import validate_repaired_graph,sha256
        added = validate_repaired_graph(self.original,self.graph,self.report)
        self.assertEqual(len(added),157)
        self.assertEqual(len(self.report["lane_changes"]),90)
        self.assertFalse(self.report["unverified_joins"])
        self.assertEqual(sha256(MAP),self.source_sha)
        self.assertEqual((len(self.graph.lanelets),sum(map(len,self.graph.edges.values()))),(409,599))
        connector = self.report['connector_lanelet']
        self.assertAlmostEqual(self.graph.lengths[connector],.4630656234836652)
        self.assertEqual(self.graph.edges[connector],[3008])
        self.assertNotIn(connector,self.graph.edges[3008])
        for record in self.report['joins']:
            self.assertTrue(record['carla_sequence'])

    def test_five_visible_gaps_have_real_routes(self):
        from dynamic_routing.lanelet_graph import dijkstra
        from dynamic_routing.road_network import display_route_sections
        for start,goal in ((2638,1013),(2707,1703),(5182,1675),(2467,2849),(2812,3008)):
            before,_,_ = dijkstra(self.original,start,goal,self.costs)
            after,amount,_ = dijkstra(self.graph,start,goal,self.costs)
            self.assertFalse(before)
            self.assertTrue(after)
            for a,b in zip(after,after[1:]):
                self.assertIn(b,self.graph.edges[a])
            parts = display_route_sections(self.graph,self.view,after,self.costs)
            self.assertAlmostEqual(sum(p['total'] for p in parts),amount)

    def test_display_has_no_disconnected_terminals_and_ring_is_unchanged(self):
        from collections import Counter
        from dynamic_routing.road_network import road_edge_costs
        degree = Counter(node for edge in self.view['edges'].values() for node in set(edge['nodes']))
        self.assertFalse([node for node,d in degree.items() if d==1])
        # simplify_display now folds four self-loop edges (48 -> 44) on purpose.
        self.assertEqual(len(self.view['folded_self_loops']),4)
        self.assertEqual((len(self.view['nodes']),len(self.view['edges'])),(27,44))
        self.assertEqual(self.before_view['sectors'],self.view['sectors'])
        for sector in self.view['sectors']:
            old,new=self.before_view['edges'][sector],self.view['edges'][sector]
            self.assertEqual(old['nodes'],new['nodes'])
            self.assertGreater(new['span'],0)
            self.assertLess(max(math.dist(a,b) for a,b in zip(old['line'],new['line'])),2)
            self.assertTrue(all(b in self.graph.edges[a] for a,b in zip(new['witness_lanelets'],new['witness_lanelets'][1:])))
        for key,edge in self.before_network['edges'].items():
            if key in self.network['edges']:
                self.assertEqual(edge['lanelets'],self.network['edges'][key]['lanelets'])
            else:
                # The restored short road-35 pieces join its existing sections.
                self.assertEqual(edge['road_id'],35)
                self.assertTrue(all(lane in self.network['lane_to_edge'] for lane in edge['lanelets']))
        values = road_edge_costs(self.graph,self.view,self.costs)
        self.assertTrue(all(value['directions'] for value in values.values()))
        self.assertTrue(all(d['total'] is not None for value in values.values() for d in value['directions']))
        loop = self.view['edges'][61]
        self.assertEqual(loop['nodes'][0],loop['nodes'][1])
        self.assertIn(self.report['connector_lanelet'],loop['lanelets'])
        self.assertGreater(sum(math.dist(a[:2],b[:2]) for a,b in zip(loop['line'],loop['line'][1:])),10)

    def test_existing_route_costs_block_and_congestion(self):
        from dynamic_routing.lanelet_graph import dijkstra_via,dijkstra
        from dynamic_routing.road_network import best_road_alternative
        for start,goal,via in ((1048,3022,[2369]),(3805,1986,[])):
            old,old_cost,_ = dijkstra_via(self.original,start,goal,via,self.costs)
            new,new_cost,_ = dijkstra_via(self.graph,start,goal,via,self.costs)
            self.assertLessEqual(new_cost,old_cost)
            self.assertTrue(all(b in self.graph.edges[a] for a,b in zip(new,new[1:])))
            from dynamic_routing.lanelet_graph import route_cost
            self.assertAlmostEqual(route_cost(self.graph,old,self.costs),old_cost)
        normal,normal_cost,_ = dijkstra(self.graph,3805,1986,self.costs)
        alternative,amount = best_road_alternative(self.graph,self.network,normal,[],self.costs,
            {(2346,11640)},self.view)
        self.assertTrue(alternative)
        self.assertGreater(amount,normal_cost)
        members = self.view['edges'][54].get('state_lanelets',self.view['edges'][54]['lanelets'])
        for override in ({'blocked_lanelets':members},
                         {'traffic_counts':{str(lane):4 for lane in members}}):
            self.costs.update(override)
            changed,_,_ = dijkstra(self.graph,3805,1986,self.costs)
            self.assertTrue(changed)
            self.assertFalse(set(changed)&set(members))

    def test_alternative_return_direction_and_curved_dashes(self):
        from builtin_interfaces.msg import Time
        from dynamic_routing.lanelet_graph import dijkstra_via, route_cost
        from dynamic_routing.road_network import best_road_alternative, display_route_sections
        from dynamic_routing.visualization import alternative_markers, dashed_line, ALTERNATIVE
        normal, cost, _ = dijkstra_via(self.graph,1048,3022,[2369],self.costs)
        alternative, amount = best_road_alternative(self.graph,self.network,normal,[2369],
                                                   self.costs,{(2346,11640)},self.view)
        self.assertAlmostEqual(cost,331.4873709319307)
        self.assertGreater(amount,cost)
        self.assertAlmostEqual(route_cost(self.graph,alternative,self.costs),amount)
        self.assertTrue(all(b in self.graph.edges[a] for a,b in zip(alternative,alternative[1:])))
        parts = display_route_sections(self.graph,self.view,alternative,self.costs)
        markers = alternative_markers(self.graph,alternative,Time(),self.view,normal,self.costs).markers
        returning = [m for m in markers if m.ns=='alternative_directions' and parts[m.id]['edge']==47]
        self.assertFalse(returning)  # Verified shorter route replaces the old return trip.
        # A dash spanning a corner must follow both segments, never cut across it.
        bent = dashed_line([(0,0,0),(3,0,0),(3,4,0)])
        self.assertEqual(bent,[(0.,0.,0.),(3.,0.,0.),(3.,0.,0.),(3.,2.5,0.)])
        self.costs.update({'traffic_counts':{'1414':4}})
        congested = alternative_markers(self.graph,alternative,Time(),self.view,normal,self.costs).markers
        road = next(m for m in congested if m.ns=='alternative_roads' and m.id==5)
        self.assertAlmostEqual(road.color.g,ALTERNATIVE[1])  # Yellow detour over orange solid state.

    def test_start_goal_second_road_route_with_independent_enumeration(self):
        import copy, heapq
        from dynamic_routing.lanelet_graph import dijkstra
        from dynamic_routing.road_network import best_road_alternative, display_route_sections
        from dynamic_routing.visualization import road_hover_info
        from dynamic_routing.road_network import road_edge_costs
        from dynamic_routing.autoware_reroute import candidate_error
        graph = copy.copy(self.graph)
        graph.edges = {a:[b for b in targets if (a,b)!=(2346,11640)]
                       for a,targets in graph.edges.items()}
        def signature(path):
            result=[]
            for lane in path:
                edge=self.view['lane_to_edge'].get(lane)
                if edge is not None and (not result or edge!=result[-1]): result.append(edge)
            return tuple(result)
        optimal,cost,_=dijkstra(graph,1048,3022,self.costs)
        alternate,amount=best_road_alternative(graph,self.network,optimal,[],self.costs,
                                              display_view=self.view)
        # Enumerate real simple lanelet paths in cost order, independently of Yen.
        queue=[(graph.lengths[1048],(1048,))]
        found=None
        for _ in range(10000):
            value,path=heapq.heappop(queue)
            if path[-1]==3022:
                if signature(path)!=signature(optimal):
                    found=(list(path),value); break
                continue
            for lane in graph.edges[path[-1]]:
                if lane not in path:
                    heapq.heappush(queue,(value+graph.lengths[lane],path+(lane,)))
        self.assertEqual(found[0],alternate)
        self.assertAlmostEqual(found[1],amount)
        self.assertAlmostEqual(cost,320.1363683132007)
        parts=display_route_sections(graph,self.view,optimal,self.costs)
        values=road_edge_costs(graph,self.view,self.costs)
        info=road_hover_info(self.view,values,parts)
        self.assertTrue(all(set(item)=={'id','line','total'} for item in info['roads']))
        self.assertAlmostEqual(sum(p['total'] for p in parts),cost)
        self.assertIsNone(candidate_error(self.original,optimal,set()))
        self.assertEqual(candidate_error(self.original,[1675,7293],set()),
                         'CONNECTION ABSENT FROM AUTOWARE MAP')

    def test_true_second_shortest_allows_shared_roads_and_matches_enumeration(self):
        import copy, heapq
        from builtin_interfaces.msg import Time
        from dynamic_routing.lanelet_graph import dijkstra, route_cost
        from dynamic_routing.road_network import second_shortest_path, display_route_sections
        from dynamic_routing.visualization import alternative_markers
        graph = copy.copy(self.graph)
        graph.edges = {a:[b for b in targets if (a,b)!=(2346,11640)]
                       for a,targets in graph.edges.items()}
        unchanged = {lane:tuple(targets) for lane,targets in graph.edges.items()}
        for overrides in ({}, {'blocked_lanelets':[2362]}, {'traffic_counts':{'2362':4}}):
            with self.subTest(overrides=overrides):
                self.costs.update(overrides)
                first, cost, _ = dijkstra(graph,1048,3022,self.costs)
                report = {}
                second, amount = second_shortest_path(graph,first,self.costs,diagnostics=report)
                # Independent uniform-cost enumeration of complete simple paths.
                reachable={3022}
                while True:
                    previous=set(reachable)
                    reachable.update(a for a,targets in graph.edges.items()
                                     if a not in self.costs.blocked and set(targets)&reachable)
                    if previous==reachable: break
                queue=[(graph.lengths[1048]+self.costs.penalty(1048),(1048,))]
                reference=[]
                for _ in range(10000):
                    if not queue: break
                    value,path=heapq.heappop(queue)
                    if path[-1]==3022:
                        reference.append((value,list(path)))
                        if len(reference)==2: break
                        continue
                    # Prune dead ends that could reach the goal only by revisiting
                    # this prefix. This preserves EVERY possible simple path.
                    allowed=set(graph.lanelets)-set(path[:-1])-self.costs.blocked
                    pending=[path[-1]]; reached=set(pending)
                    while pending:
                        for target in graph.edges[pending.pop()]:
                            if target in allowed and target not in reached:
                                reached.add(target); pending.append(target)
                    if 3022 not in reached: continue
                    for target in graph.edges[path[-1]]:
                        if target not in path and target in reachable and target not in self.costs.blocked:
                            heapq.heappush(queue,(value+graph.lengths[target]+self.costs.penalty(target),
                                                  path+(target,)))
                self.assertTrue(len(reference)==2 or not queue, 'Independent search limit')
                self.assertEqual(reference[0][1],first)
                self.assertAlmostEqual(reference[0][0],cost)
                if len(reference)==2:
                    self.assertEqual(reference[1][1],second)
                    self.assertAlmostEqual(reference[1][0],amount)
                else:
                    self.assertFalse(second)
                    self.assertTrue(math.isinf(amount))
                self.assertTrue(report['search_complete'])
                self.assertLessEqual(cost,amount)
                for path,value in ((first,cost),(second,amount)):
                    if not path: continue
                    self.assertEqual(len(path),len(set(path)))
                    self.assertEqual((path[0],path[-1]),(1048,3022))
                    self.assertTrue(all(b in graph.edges[a] for a,b in zip(path,path[1:])))
                    self.assertAlmostEqual(route_cost(graph,path,self.costs),value)
                    self.assertAlmostEqual(sum(p['total'] for p in
                        display_route_sections(graph,self.view,path,self.costs)),value)
                if not overrides:
                    self.assertEqual(second,[1048,7791,2390,10961,10968,2369,12194,2355,11677,11740,3022])
                    self.assertAlmostEqual(amount,331.4873709319307)
                    markers=alternative_markers(graph,second,Time(),self.view,first,self.costs).markers
                    dashed={m.id for m in markers if m.ns=='alternative_roads'}
                    self.assertFalse(dashed)          # Lane variations are ONE displayed route.
                    self.assertNotIn(2,dashed)        # Identical start portion remains green.
                    self.assertNotIn(47,dashed)       # Former large opposite-direction detour gone.
                else:
                    self.assertEqual(first,[1048,7791,2390,10961,10968,2369,12194,2355,11677,11740,3022])
        self.assertEqual(unchanged,{lane:tuple(targets) for lane,targets in graph.edges.items()})

    def test_distinct_road_routes_current_goal_and_block_traffic(self):
        import copy
        from dynamic_routing.lanelet_graph import dijkstra,route_cost
        from dynamic_routing.road_network import second_road_path,road_path_signature
        graph=copy.copy(self.graph)
        graph.edges={a:[b for b in targets if (a,b)!=(2346,11640)] for a,targets in graph.edges.items()}
        first,_,_=dijkstra(graph,1048,3022,self.costs)
        report={}
        second,_=second_road_path(graph,self.network,first,self.costs,
                                 display_view=self.view,diagnostics=report)
        self.assertTrue(second)
        self.assertTrue(report['search_complete'])
        self.assertEqual(road_path_signature(second,self.network,self.view),(2,5,8,45,11))
        self.assertTrue(all(b in graph.edges[a] for a,b in zip(second,second[1:])))
        self.assertLess(report['examined_states'],1000)
        edge=self.view['edges'][51]
        members=edge.get('state_lanelets',edge['lanelets'])
        for overrides in ({},{'blocked_lanelets':members},
                          {'traffic_counts':{str(lane):4 for lane in members}}):
            self.costs.update(overrides)
            first,cost,_=dijkstra(graph,3805,1986,self.costs)
            report={}
            second,value=second_road_path(graph,self.network,first,self.costs,
                                         display_view=self.view,diagnostics=report)
            self.assertTrue(second)
            self.assertTrue(report['search_complete'])
            a,b=road_path_signature(first,self.network,self.view),road_path_signature(second,self.network,self.view)
            self.assertNotEqual(a,b)
            self.assertEqual(len(b),len(set(b)))
            self.assertLessEqual(cost,value)
            self.assertAlmostEqual(value,route_cost(graph,second,self.costs))
            self.assertTrue(all(v in graph.edges[u] for u,v in zip(second,second[1:])))

    def test_reroute_trajectory_gate_uses_installed_geometry(self):
        from types import SimpleNamespace as S
        from dynamic_routing.autoware_reroute import AutowareReroute
        controller=AutowareReroute.__new__(AutowareReroute)
        controller.graph=self.original
        controller.settings=self.config['reroute']
        # trajectory_ready now also rejects a trajectory stamped before the route.
        def header(sec):return S(stamp=S(sec=sec,nanosec=0))
        controller.route=S(header=header(10),segments=[S(primitives=[S(id=1048)])])
        controller.route_time,controller.trajectory_time=1.,2.
        def point(xyz):return S(pose=S(position=S(x=xyz[0],y=xyz[1])),longitudinal_velocity_mps=0.)
        first,last=self.original.lines[1048][0],self.original.lines[1048][-1]
        controller.odom=S(pose=S(pose=point(first).pose))
        controller.trajectory=S(header=header(11),points=[point(first),point(last)])
        self.assertTrue(controller.trajectory_ready())
        controller.trajectory.header=header(9)
        self.assertFalse(controller.trajectory_ready())
        controller.trajectory.header=header(11)
        controller.trajectory_time=.5
        self.assertFalse(controller.trajectory_ready())
        controller.trajectory_time=2.
        controller.trajectory.points[-1]=point((10000,10000,0))
        self.assertFalse(controller.trajectory_ready())


if __name__ == '__main__':
    unittest.main()
