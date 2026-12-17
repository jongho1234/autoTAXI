"""Recorded real corrected_v2 graph; no CARLA, map repair or driving required."""
import json
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
import yaml
from dynamic_routing.lanelet_graph import dijkstra, route_cost
from dynamic_routing.road_network import second_road_path, road_path_signature
from dynamic_routing.cost_model import CostModel

ROOT=Path(__file__).resolve().parents[2]
POLICY=yaml.safe_load((ROOT/'config/dynamic_routing.yaml').read_text())['dynamic_routing']['alternative_quality_filter']


class RecordedTown03Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        f=json.loads((ROOT/'tests/fixtures/town03_alternative_quality_graph.json').read_text())
        cls.graph=SimpleNamespace(lanelets={int(k):None for k in f['lengths']},
            lengths={int(k):v for k,v in f['lengths'].items()},
            edges={int(k):v for k,v in f['edges'].items()})
        cls.network={'lane_to_edge':{int(k):v for k,v in f['lane_to_edge'].items()}}
        cls.source_roads=f['source_road_ids']

    def results(self,start,goal):
        cfg=yaml.safe_load((ROOT/'config/dynamic_routing.yaml').read_text())['dynamic_routing']
        costs=CostModel(cfg);p,amount,_=dijkstra(self.graph,start,goal,costs)
        raw,raw_amount=second_road_path(self.graph,self.network,p,costs)
        report={}
        a,ac=second_road_path(self.graph,self.network,p,costs,
            quality_policy=POLICY,diagnostics=report)
        self.assertAlmostEqual(route_cost(self.graph,p,costs),amount)
        self.assertEqual(dijkstra(self.graph,start,goal,costs)[:2],(p,amount))
        return p,amount,raw,raw_amount,a,ac,report

    def test_source_road30_to_display57_excessive_only_alternative_is_absent(self):
        self.assertEqual(self.source_roads['40'],30)
        p,pc,raw,rc,a,ac,r=self.results(2432,5444)
        self.assertEqual(road_path_signature(p,self.network),(40,57))
        self.assertAlmostEqual(pc,287.6278748610224)
        self.assertAlmostEqual(rc,886.4767245837429)
        self.assertEqual(road_path_signature(raw,self.network),
            (40,56,58,61,75,19,13,16,17,18,57))
        self.assertFalse(a);self.assertTrue(math.isinf(ac))
        self.assertTrue(r['search_complete'])
        self.assertEqual(r['reason'],'NO ALTERNATIVE WITHIN QUALITY POLICY')
        self.assertGreater(r['quality_rejected_candidates'],0)
        self.assertAlmostEqual(r['quality_rejected_examples'][0]['distance_ratio'],3.082026472615269)

    def test_meaningful_actual_alternative_is_unchanged(self):
        p,pc,raw,rc,a,ac,r=self.results(3805,1986)
        self.assertEqual(a,raw);self.assertEqual(ac,rc)
        self.assertAlmostEqual(pc,852.9987113038844)
        self.assertAlmostEqual(ac,858.7624414523456)
        self.assertEqual(r['quality_rejected_candidates'],0)
        self.assertAlmostEqual(r['selected_quality_metrics']['distance_ratio'],1.0067570209334207)

    def test_no_alternative_and_empty_marker_clear_previous_result(self):
        from dynamic_routing.visualization import alternative_markers,cost_label_markers
        from dynamic_routing.road_network import display_route_sections
        from builtin_interfaces.msg import Time
        p,pc,raw,rc,a,ac,r=self.results(5444,2812)
        self.assertFalse(raw);self.assertFalse(a);self.assertTrue(math.isinf(ac))
        self.assertTrue(r['search_complete'])
        markers=alternative_markers(self.graph,a,Time())
        self.assertTrue(markers.markers)
        self.assertTrue(all(m.action==m.DELETEALL for m in markers.markers))
        labels=cost_label_markers({},pc,ac,Time(),True,'AVAILABLE','NO ALTERNATIVE ROUTE')
        self.assertTrue(all(m.action==m.DELETEALL for m in labels.markers))
        self.assertEqual(display_route_sections(self.graph,{'region_lanes':[]},a,None),[])


class PolicySelectionTests(unittest.TestCase):
    def choose(self,lengths,edges,penalties=None,policy=POLICY):
        g=SimpleNamespace(lanelets=dict.fromkeys(lengths),lengths=lengths,edges=edges)
        c=SimpleNamespace(blocked=set(),penalty=lambda lane:(penalties or {}).get(lane,0.))
        n={'lane_to_edge':{i:i for i in lengths}}
        p,pc,_=dijkstra(g,1,9,c);r={}
        a,ac=second_road_path(g,n,p,c,quality_policy=policy,diagnostics=r)
        return p,pc,a,ac,r

    def test_rejected_cheapest_does_not_hide_later_shorter_qualifying_route(self):
        # Primary distance/cost10. Cheapest alternate distance/cost30 fails;
        # next alternate distance15/cost35 qualifies despite its higher Cost.
        p,pc,a,ac,r=self.choose({1:1.,2:8.,3:28.,4:13.,9:1.},
            {1:[2,3,4],2:[9],3:[9],4:[9],9:[]},{4:20.})
        self.assertEqual(p,[1,2,9]);self.assertEqual(a,[1,4,9])
        self.assertEqual(ac,35.);self.assertEqual(r['quality_rejected_candidates'],1)

    def test_longer_route_with_cost_advantage_is_retained(self):
        _,_,a,_,_=self.choose({1:1.,2:8.,3:28.,9:1.},
            {1:[2,3],2:[9],3:[9],9:[]},{2:15.})
        self.assertEqual(a,[1,3,9]) # 3x distance, only1.2x Cost

    def test_exact_ratio_limit_is_allowed(self):
        _,_,a,_,_=self.choose({1:1.,2:8.,3:18.,9:1.},
            {1:[2,3],2:[9],3:[9],9:[]})
        self.assertEqual(a,[1,3,9])

    def test_many_short_roads_are_not_rejected_by_count(self):
        lengths={1:1.,2:8.,9:1.,**{i:.6 for i in range(10,31)}}
        edges={1:[2,10],2:[9],9:[],**{i:[i+1] for i in range(10,30)},30:[9]}
        p,pc,a,ac,_=self.choose(lengths,edges)
        self.assertEqual(p,[1,2,9])
        self.assertEqual(a,[1,*range(10,31),9])
        self.assertLess(ac,pc*2)

    def test_invalid_policy_fails_explicitly(self):
        for value in (float('nan'),float('inf'),.5):
            with self.subTest(value=value),self.assertRaises(ValueError):
                self.choose({1:1.,2:8.,9:1.},{1:[2],2:[9],9:[]},
                    policy=dict(enabled=True,max_distance_ratio=value,max_cost_ratio=2.))
