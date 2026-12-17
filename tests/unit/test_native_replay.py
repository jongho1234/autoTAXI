import unittest
from pull_over.native_replay import selected_endpoint_reached


class NativeTerminalTest(unittest.TestCase):
    def test_goal_and_uuid_both_required(self):
        p={'x':1.,'y':2.};u={'uuid':[1]*16};s={'pose':{'position':p},'uuid':u}
        self.assertTrue(selected_endpoint_reached(p,p,s,u))
        self.assertFalse(selected_endpoint_reached(p,p,s,{'uuid':[2]*16}))
        self.assertFalse(selected_endpoint_reached({'x':1.,'y':3.},p,s,u))
        self.assertFalse(selected_endpoint_reached(p,{'x':1.,'y':3.},s,u))
        self.assertFalse(selected_endpoint_reached(p,p,None,u))

class NativeArcLegTest(unittest.TestCase):
    def fixture(self):
        from pull_over.native_replay import selected_arc_stop_index
        goal={'x':5.,'y':2.};turn={'x':1.,'y':0.};u={'uuid':[4]*16}
        evidence={'modified_goal':{'uuid':u,'pose':{'position':goal}},
          'info':{'markers':[{'ns':'planner_type','text':'ARC_BACKWARD 0/2','pose':{'position':goal}}]},
          'debug':{'markers':[{'ns':'partial_path_1','type':0,'action':0,'id':255,'pose':{'position':turn}}]}}
        def pt(x,v):return {'point':{'pose':{'position':{'x':x,'y':0.}},'longitudinal_velocity_mps':v}}
        return selected_arc_stop_index,{'points':[pt(0.,1.),pt(1.,0.),pt(2.,0.)]},evidence,u

    def test_native_stop_before_path_extension(self):
        f,p,e,u=self.fixture();self.assertEqual(f(p,e,u),1)
        self.assertIsNone(f(p,e,{'uuid':[5]*16}))
        p['points'][1]['point']['longitudinal_velocity_mps']=1.
        self.assertIsNone(f(p,e,u))

    def test_missing_or_unrelated_stage_cannot_start_replay(self):
        f,p,e,u=self.fixture();e['info']['markers'][0]['text']='SHIFT 0/0'
        self.assertIsNone(f(p,e,u))
        e['info']['markers'][0]['text']='ARC_BACKWARD 0/2'
        e['info']['markers'][0]['pose']={'position':{'x':99.,'y':99.}}
        self.assertIsNone(f(p,e,u))
        f,p,e,u=self.fixture();e['debug']['markers'][0]['action']=2
        self.assertIsNone(f(p,e,u))

class ArcTerminalSamplingTests(unittest.TestCase):
    def test_reaches_native_terminal_before_stationary_stage_switch(self):
        from pull_over.native_replay import arc_terminal_query_index
        points=[{'x':x,'y':0.}for x in (0.,5.75,6.4)]
        self.assertEqual(arc_terminal_query_index(points,1,2,1.),2)
        self.assertEqual(arc_terminal_query_index(points,0,2,1.),0)
        self.assertEqual(arc_terminal_query_index(points,1,None,1.),1)
        self.assertEqual(arc_terminal_query_index(points,1,2,float('nan')),1)
        self.assertEqual(arc_terminal_query_index(points,1,2,.65),1)
