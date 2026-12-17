import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

from runtime_map import runtime_map

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'src'), str(ROOT / 'scripts/maps'), str(ROOT / 'scripts/run')]
from preemptive_lane_change import (
    early_adjacent_lane_waypoint,
    legal_same_goal_lane_change_waypoint,
    lane_change_space_assessment,
    route_topology_fallback_reason,
    same_goal_route_preview,
    same_goal_fallback_trigger,
    goal_lanelet_disambiguation_waypoint,
)


class PreemptiveLaneChangeWaypointTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            from dynamic_routing.lanelet_graph import LaneletGraph
            from select_town03_corrected_v2 import join_7473_to_1027
            from select_town03_corrected_v4 import join_roundabout_entry, join_outer_road_continuation
            from town03_v4_markings import apply_overrides
        except ImportError:
            raise unittest.SkipTest('Native Lanelet2 bindings unavailable')
        source = (ROOT / 'maps/Town03_corrected_v4/source/lanelet2_map.osm').read_bytes()
        plan = json.loads((ROOT / 'config/maps/town03_v4_markings.json').read_text())
        runtime = apply_overrides(join_7473_to_1027(source), plan)
        runtime = join_outer_road_continuation(join_roundabout_entry(runtime))
        cls.temp = tempfile.TemporaryDirectory()
        cls.map_path = Path(cls.temp.name) / 'runtime.osm'
        cls.map_path.write_bytes(runtime)
        cls.graph = LaneletGraph(str(cls.map_path))

    @classmethod
    def tearDownClass(cls):
        if hasattr(cls, 'temp'):
            cls.temp.cleanup()

    def test_terminal_lane_change_can_be_moved_to_legal_early_adjacent_lane(self):
        graph = self.graph
        hint = early_adjacent_lane_waypoint(
            graph.routing, graph.lanelets[1414], graph.lanelets[1563], backoff_m=5.0
        )
        self.assertIsNotNone(hint)
        self.assertEqual(hint['lanelet_id'], 8049)
        self.assertEqual(hint['prefix_lanelets'], [1414, 1535, 930000006, 8049])
        self.assertEqual(hint['suffix_lanelets'], [1535, 930000006, 8049, 1563])
        self.assertEqual(hint['original_lanelets'], [1414, 930000013, 8010, 1556, 1563])
        self.assertGreater(hint['via_length_m'], 5.0)

    def test_no_hint_when_default_route_has_no_terminal_lane_change(self):
        graph = self.graph
        diagnostics = []
        self.assertIsNone(early_adjacent_lane_waypoint(
            graph.routing, graph.lanelets[1535], graph.lanelets[1563],
            diagnostics=diagnostics))
        self.assertEqual(diagnostics[-1]["reason"], "NO_TERMINAL_LANE_CHANGE")

    def test_existing_left_right_success_lane_pair_remains_native_legal(self):
        # LC0033/LC0034 drove this pair in both directions (the drive records are
        # not released). This locks the Lanelet routing permission itself.
        graph = self.graph
        source, target = graph.lanelets.get(2362), graph.lanelets.get(2369)
        if source is None or target is None:
            self.skipTest("successful LC0033/LC0034 lane pair is absent from this map revision")
        neighbors = {int(lane.id) for lane in
                     (graph.routing.left(source), graph.routing.right(source))
                     if lane is not None}
        self.assertIn(2369, neighbors)
        reverse = {int(lane.id) for lane in
                   (graph.routing.left(target), graph.routing.right(target))
                   if lane is not None}
        self.assertIn(2362, reverse)



class EarlierRouteLaneChangeTest(unittest.TestCase):
    def test_fallback_is_gated_by_diagnosed_route_topology_only(self):
        diagnosed = [{"reason": "NO_EARLIER_LEGAL_TRANSITION_ON_SELECTED_ROUTE"}]
        self.assertIsNotNone(route_topology_fallback_reason(diagnosed))
        confirmed_short = {"status": "INSUFFICIENT",
                           "reason": "GOAL_COMPLETION_SPACE_BELOW_BPP_LOWER_BOUND"}
        self.assertIsNotNone(same_goal_fallback_trigger(diagnosed, confirmed_short))
        self.assertIsNone(same_goal_fallback_trigger(diagnosed, confirmed_short,
                                                     enabled=False))
        for reason in ("SEARCH_BUDGET_EXCEEDED", "ROUTE_UNAVAILABLE",
                       "NO_TERMINAL_LANE_CHANGE", "PLANNER_SAFE_FALSE",
                       "TEMPORARY_OBSTACLE", "UNKNOWN"):
            item = [{"reason": reason}]
            self.assertIsNone(route_topology_fallback_reason(item))
            self.assertIsNone(same_goal_fallback_trigger(item, confirmed_short))
        for assessment in (None, {"status": "UNKNOWN"},
                           {"status": "SUFFICIENT_LOWER_BOUND_ONLY"},
                           {"status": "INSUFFICIENT", "reason": "PREPARE_SPACE_BELOW_BPP_MINIMUM"}):
            self.assertIsNone(same_goal_fallback_trigger(diagnosed, assessment))

    def test_completion_space_shortage_is_required_and_measured(self):
        class Lane:
            def __init__(self, lane_id, y, length):
                self.id = lane_id
                self.centerline = [NS(x=0.0, y=y), NS(x=length, y=y)]
                self.leftBound = [NS(x=0.0, y=y + 1.75), NS(x=length, y=y + 1.75)]
                self.rightBound = [NS(x=0.0, y=y - 1.75), NS(x=length, y=y - 1.75)]
        source, target = Lane(1, 0.0, 43.0), Lane(2, 3.5, 43.0)
        profile = {"min_velocity_mps": 2.78,
                   "max_lateral_accel_mps2": 0.65,
                   "max_lateral_jerk_mps3": 0.5,
                   "finish_buffer_m": 2.0,
                   "min_prepare_duration_s": 2.0}
        short = lane_change_space_assessment(
            {1: source, 2: target}, source, target, "right", [2], [1],
            (6.0, 3.5), (0.0, 0.0), profile)
        self.assertEqual(short["status"], "INSUFFICIENT")
        self.assertEqual(short["reason"], "GOAL_COMPLETION_SPACE_BELOW_BPP_LOWER_BOUND")
        self.assertLess(short["available_completion_space_m"],
                        short["required_completion_space_lower_bound_m"])

        target.centerline = [NS(x=0.0, y=3.5), NS(x=43.0, y=3.5)]
        target.rightBound = [NS(x=0.0, y=5.25), NS(x=43.0, y=5.25)]
        target.leftBound = [NS(x=0.0, y=1.75), NS(x=43.0, y=1.75)]
        enough = lane_change_space_assessment(
            {1: source, 2: target}, source, target, "right", [2], [1],
            (21.0, 3.5), (0.0, 0.0), profile)
        self.assertEqual(enough["status"], "SUFFICIENT_LOWER_BOUND_ONLY")

    def test_normal_selected_route_does_not_trigger_supplement(self):
        diagnosed = [{"reason": "NO_EARLIER_LEGAL_TRANSITION_ON_SELECTED_ROUTE"}]
        enough_room = {"status": "SUFFICIENT_LOWER_BOUND_ONLY",
                      "reason": "PLANNER_VALIDATION_STILL_REQUIRED"}
        self.assertIsNone(same_goal_fallback_trigger(diagnosed, enough_room))
        self.assertIsNone(same_goal_fallback_trigger(diagnosed, {
            "status": "INSUFFICIENT", "reason": "PREPARE_SPACE_BELOW_BPP_MINIMUM"}))

    def test_goal13_route_1020_to_1027_does_not_infer_shortage_from_lower_bound(self):
        # Captured preflight for attempt iteration-2-goal-13. The small
        # positive margin is only a lower-bound estimate, not proof that BPP
        # can build a safe candidate; it must not trigger a detour fallback.
        diagnosed = [{"reason": "NO_EARLIER_LEGAL_TRANSITION_ON_SELECTED_ROUTE"}]
        assessment = {
            "status": "SUFFICIENT_LOWER_BOUND_ONLY",
            "reason": "PLANNER_VALIDATION_STILL_REQUIRED",
            "available_change_section_m": 43.36749640762327,
            "available_completion_space_m": 19.514100918734506,
            "required_completion_space_lower_bound_m": 19.006382497517407,
            "available_prepare_space_m": 258.4346764703799,
            "required_prepare_space_m": 5.56,
        }
        self.assertAlmostEqual(
            assessment["available_completion_space_m"] -
            assessment["required_completion_space_lower_bound_m"],
            0.507718421107099, places=8)
        self.assertIsNone(same_goal_fallback_trigger(diagnosed, assessment))

    def test_detour_preview_uses_comparable_distance_and_proof_reason(self):
        shortage = {"status": "INSUFFICIENT",
                    "reason": "GOAL_COMPLETION_SPACE_BELOW_BPP_LOWER_BOUND",
                    "available_completion_space_m": 6.6,
                    "required_completion_space_lower_bound_m": 20.2}
        preview = same_goal_route_preview(256.0, 1449.7, shortage, 3791, 3798)
        self.assertEqual(preview["selected_route_distance_m"], 256.0)
        self.assertAlmostEqual(preview["detour_distance_m"], 1193.7)
        self.assertEqual(preview["distance_basis"],
                         "full Lanelet2 centerline length sum; same method for both routes")
        self.assertIn("완료 공간", preview["reason"])
        self.assertIsNone(same_goal_route_preview(256.0, 1449.7, {
            "status": "UNKNOWN", "reason": "BPP_PROFILE_UNAVAILABLE"}, 3791, 3798))

    def test_finds_legal_transition_after_route_start(self):
        class Lane:
            def __init__(self, lane_id):
                self.id = lane_id
                self.centerline = [NS(x=0.0, y=float(lane_id)),
                                   NS(x=20.0, y=float(lane_id))]

        class Routing:
            def __init__(self):
                self.lanes = {i: Lane(i) for i in
                              (1, 2, 3, 4, 11, 12, 13, 33, 34)}
                self.edges = {1: {2}, 2: {3}, 3: set(), 4: set(),
                              11: {12}, 12: {13}, 13: {4},
                              33: {34}, 34: {13}}
                self.adjacent = {(1, 'right'): 11, (3, 'right'): 33,
                                 (3, 'left'): 4}

            def following(self, lane):
                return [self.lanes[i] for i in self.edges[lane.id]]

            def right(self, lane):
                lane_id = self.adjacent.get((lane.id, 'right'))
                return self.lanes.get(lane_id)

            def left(self, lane):
                lane_id = self.adjacent.get((lane.id, 'left'))
                return self.lanes.get(lane_id)

            def shortestPath(self, start, goal, *_args):
                start_id, goal_id = int(start.id), int(goal.id)
                paths = {
                    (1, 4): [1, 2, 3, 4],
                    (11, 4): [11, 12, 13, 4],
                    (33, 4): [33, 34, 13, 4],
                    (1, 13): [1, 2, 3, 33, 34, 13],
                    (4, 4): [4],
                }
                ids = paths.get((start_id, goal_id))
                return [self.lanes[i] for i in ids] if ids else None

        routing = Routing()
        hint = early_adjacent_lane_waypoint(
            routing, routing.lanes[1], routing.lanes[4], backoff_m=5.0
        )
        self.assertIsNotNone(hint)
        self.assertEqual((hint['lane_change_from_lanelet'],
                          hint['lane_change_to_lanelet']), (3, 33))
        self.assertEqual(hint['lanelet_id'], 13)
        self.assertEqual(hint['prefix_lanelets'], [1, 2, 3, 33, 34, 13])
        self.assertEqual(hint['suffix_lanelets'], [33, 34, 13, 4])

    def test_search_budget_exhaustion_discards_candidate(self):
        class SlowRouting:
            def shortestPath(self, *_args):
                import time
                time.sleep(0.002)
                return None

        diagnostics = []
        self.assertIsNone(early_adjacent_lane_waypoint(
            SlowRouting(), NS(id=1), NS(id=2), max_elapsed_s=0.0,
            diagnostics=diagnostics,
        ))
        self.assertEqual(diagnostics[0]['reason'], 'SEARCH_BUDGET_EXCEEDED')

    def test_fallback_same_goal_route_uses_one_explicitly_permitted_change(self):
        class Lane:
            def __init__(self, lane_id, y=0.0, tags=None):
                self.id = lane_id
                self.centerline = [NS(x=0.0, y=y), NS(x=20.0, y=y)]
                self.leftBound = NS(attributes={"lane_change:left": "yes"})
                self.rightBound = NS(attributes={"lane_change:right": "yes"})

        lanes = {i: Lane(i, float(i)) for i in (1, 2, 3, 4, 5)}
        class Routing:
            edges = {1: [2], 2: [3], 3: [5], 4: [5], 5: []}
            adjacent = {(3, "right"): 4}
            def following(self, lane):
                return [lanes[i] for i in self.edges[lane.id]]
            def previous(self, lane):
                return [lanes[i] for i, targets in self.edges.items()
                        if lane.id in targets]
            def right(self, lane):
                target = self.adjacent.get((lane.id, "right"))
                return lanes.get(target)
            def left(self, lane):
                return None

        result = legal_same_goal_lane_change_waypoint(
            Routing(), lanes[1], lanes[5], roundabout_lanelets=())
        self.assertIsNotNone(result)
        self.assertEqual((result["lane_change_from_lanelet"],
                          result["lane_change_to_lanelet"]), (3, 4))
        self.assertEqual(result["suffix_lanelets"], [4, 5])
        self.assertEqual(result["planner_validation"], "PENDING_AUTOWARE")

    def test_fallback_requires_explicit_boundary_permission(self):
        class Lane:
            def __init__(self, lane_id):
                self.id = lane_id
                self.centerline = [NS(x=0.0, y=0.0), NS(x=20.0, y=0.0)]
                self.rightBound = NS(attributes={"lane_change:right": "no"})
                self.leftBound = NS(attributes={"lane_change:left": "no"})
        lanes = {i: Lane(i) for i in (1, 2, 3)}
        class Routing:
            def following(self, lane):
                return [lanes[2]] if lane.id == 1 else ([lanes[3]] if lane.id == 2 else [])
            def previous(self, lane):
                return [lanes[1]] if lane.id == 2 else ([lanes[2]] if lane.id == 3 else [])
            def right(self, lane):
                return lanes[2] if lane.id == 1 else None
            def left(self, lane):
                return None
        diagnostics = []
        self.assertIsNone(legal_same_goal_lane_change_waypoint(
            Routing(), lanes[1], lanes[3], diagnostics=diagnostics))
        self.assertEqual(diagnostics[-1]["reason"],
                         "NO_LEGAL_CONNECTED_SAME_GOAL_ALTERNATIVE")

    def test_fallback_never_changes_lane_inside_roundabout(self):
        class Lane:
            def __init__(self, lane_id):
                self.id = lane_id
                self.centerline = [NS(x=0.0, y=0.0), NS(x=20.0, y=0.0)]
                self.rightBound = NS(attributes={"lane_change:right": "yes"})
                self.leftBound = NS(attributes={"lane_change:left": "yes"})
        lanes = {i: Lane(i) for i in (1, 2, 3)}
        class Routing:
            def following(self, lane):
                return [lanes[2]] if lane.id == 1 else ([lanes[3]] if lane.id == 2 else [])
            def previous(self, lane):
                return [lanes[1]] if lane.id == 2 else ([lanes[2]] if lane.id == 3 else [])
            def right(self, lane):
                return lanes[2] if lane.id == 1 else None
            def left(self, lane):
                return None
        self.assertIsNone(legal_same_goal_lane_change_waypoint(
            Routing(), lanes[1], lanes[3], roundabout_lanelets={1}))
class GoalLaneletDisambiguationRegressionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            import lanelet2
        except ImportError:
            raise unittest.SkipTest("Native Lanelet2 bindings unavailable")
        import autoware_lanelet2_extension_python.regulatory_elements  # noqa: F401
        cls.osm = lanelet2.io.load(
            str(runtime_map()),
            lanelet2.projection.LocalCartesianProjector(lanelet2.io.Origin(0, 0)),
        )
        cls.rules = lanelet2.traffic_rules.create(
            lanelet2.traffic_rules.Locations.Germany,
            lanelet2.traffic_rules.Participants.Vehicle,
        )
        cls.routing = lanelet2.routing.RoutingGraph(cls.osm, cls.rules)

    @staticmethod
    def pose(x, y, yaw, z=0.0):
        return NS(
            position=NS(x=x, y=y, z=z),
            orientation=NS(x=0.0, y=0.0, z=math.sin(yaw / 2.0),
                           w=math.cos(yaw / 2.0)),
        )

    def test_previous_arrived_goal_does_not_gain_a_waypoint(self):
        result = goal_lanelet_disambiguation_waypoint(
            self.osm, self.routing, self.rules, 1563, 12448,
            self.pose(-10.3087720871, -41.7458610535, -1.6257423635),
        )
        self.assertEqual(result["status"], "NOT_APPLICABLE")
        self.assertEqual(result["reason"],
                         "NO_MULTIPLE_DIRECTION_VALID_NATIVE_GOAL_CANDIDATES")


if __name__ == '__main__':
    unittest.main()


class TerminalCorridorReentryRegression(unittest.TestCase):
    recorded_route = [8049,1563,8524,2721,12965,2146,12910,3029,8573,1542,1549,7971,1293,7889,2397,10795,1831,8296,1556]

    def test_recorded_fallback_is_not_a_representable_ordered_corridor(self):
        from preemptive_lane_change import terminal_corridor_reentry
        result = terminal_corridor_reentry(self.recorded_route, {1556,1563})
        self.assertEqual(result["reason"], "AUTOWARE_TERMINAL_CORRIDOR_REENTRY")
        self.assertEqual(result["reentry_lanelet"], 1556)

    def test_normal_lane_change_and_forward_arrival_are_unchanged(self):
        from preemptive_lane_change import terminal_corridor_reentry
        for route, corridor in [([2362,2369],{2362,2369}),
                                 ([2369,2362],{2362,2369}),
                                 ([8049,1563],{1556,1563}),
                                 ([1,2,3,4],{3,4})]:
            self.assertIsNone(terminal_corridor_reentry(route,corridor))

    def test_current_failure_with_native_goal_neighbors(self):
        try:
            import lanelet2
            import autoware_lanelet2_extension_python.regulatory_elements  # noqa: F401
        except ImportError:
            self.skipTest("Native Lanelet2 bindings unavailable")
        from preemptive_lane_change import terminal_corridor_reentry
        osm = lanelet2.io.load(str(runtime_map()), lanelet2.projection.LocalCartesianProjector(lanelet2.io.Origin(0,0)))
        graph = lanelet2.routing.RoutingGraph(osm, lanelet2.traffic_rules.create(
            lanelet2.traffic_rules.Locations.Germany, lanelet2.traffic_rules.Participants.Vehicle))
        goal = osm.laneletLayer[1556]
        ids, queue = {int(goal.id)}, [goal]
        for lane in queue:
            for name in ("left","right","adjacentLeft","adjacentRight"):
                neighbor = getattr(graph,name)(lane)
                if neighbor is not None and int(neighbor.id) not in ids:
                    ids.add(int(neighbor.id)); queue.append(neighbor)
        self.assertIn(1563,ids)
        self.assertIsNotNone(terminal_corridor_reentry(self.recorded_route,ids))
        self.assertIsNone(terminal_corridor_reentry([8049,1563,1556],ids))
        diagnostics = []
        candidate = legal_same_goal_lane_change_waypoint(
            graph, osm.laneletLayer[8049], goal, diagnostics=diagnostics)
        self.assertIsNone(candidate)
        self.assertTrue(diagnostics[-1]["rejected_routes"])
        self.assertEqual(diagnostics[-1]["rejected_routes"][0]["reason"],
                         "AUTOWARE_TERMINAL_CORRIDOR_REENTRY")


class ActiveIntermediateLaneChangeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            from dynamic_routing.lanelet_graph import LaneletGraph
        except ImportError:
            raise unittest.SkipTest('Native Lanelet2 bindings unavailable')
        cls.graph = LaneletGraph(str(runtime_map()))
        cls.profile = dict(min_velocity_mps=2.78, max_lateral_accel_mps2=.65,
                           max_lateral_jerk_mps3=.5, min_prepare_duration_s=2., finish_buffer_m=2.)

    def assess(self, source, target, before, after):
        g = self.graph
        return lane_change_space_assessment(g.lanelets, g.lanelets[source], g.lanelets[target],
            'left', after, before, g.lines[12045][-1], (-115.7603, -136.5638),
            self.profile, routing=g.routing)

    def test_short_change_after_corner_remains_rejected(self):
        result = self.assess(4796, 4789, [2323, 6630, 2337, 5930, 2467, 9176,
                            2495, 2523, 5547, 4796], [4789, 13144, 5055, 6681, 2246, 12045])
        self.assertEqual(result['reason'], 'LEGAL_CHANGE_SECTION_BELOW_BPP_LOWER_BOUND')
        self.assertLess(result['available_change_section_m'], 13.)

    def test_early_waypoint_uses_continuous_legal_interval(self):
        g = self.graph
        original = {k: list(v) for k, v in g.edges.items()}
        def accept(candidate):
            source = candidate['lane_change_from_lanelet']
            prefix = candidate['prefix_lanelets']
            result = self.assess(source, candidate['lane_change_to_lanelet'],
                prefix[:prefix.index(source)+1], candidate['suffix_lanelets'])
            return result['status'] == 'SUFFICIENT_LOWER_BOUND_ONLY'
        candidate = early_adjacent_lane_waypoint(g.routing, g.lanelets[2323], g.lanelets[12045],
            include_intermediate=True, candidate_filter=accept)
        self.assertIsNotNone(candidate)
        # The map now closes the short 2467->2460 change on purpose
        # (close_short_lane_change), so the next long enough section is used.
        self.assertNotIn(2460, g.edges[2467])
        self.assertEqual((candidate['lane_change_from_lanelet'],
                          candidate['lane_change_to_lanelet']), (5140, 5055))
        self.assertNotIn(5547, candidate['prefix_lanelets'] + candidate['suffix_lanelets'])
        self.assertEqual(g.edges, original)
