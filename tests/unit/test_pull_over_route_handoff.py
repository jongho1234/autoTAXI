import unittest
from pull_over.route_handoff import prepare_route_handoff,bind_route_response

class HandoffTests(unittest.TestCase):
    def prepared(self,pose=(1.,2.,0.,0.),candidate='SH-10204921'):
        return prepare_route_handoff({'result':'CANDIDATE_PREPARED','execution_authorized':False,
            'candidate_id':candidate,'goal_map':{'x':192.24,'y':9.16,'yaw':3.127}},
            request_id='request',map_sha256='map',vehicle_sha256='vehicle',current_pose=pose,observation_token='fresh-observation',goal_z=0.)
    def test_explicit_goal_modification_and_disabled_execution(self):
        h=self.prepared();self.assertTrue(h['route_request']['allow_modification'])
        self.assertFalse(h['execution_authorized']);self.assertEqual(h['completion'],'NOT_COMPLETED')
    def test_changed_start_or_candidate_changes_uuid(self):
        h=self.prepared()
        self.assertNotEqual(h['route_request']['uuid'],self.prepared((2.,2.,0.,0.))['route_request']['uuid'])
        self.assertNotEqual(h['route_request']['uuid'],self.prepared(candidate='SH-10205097')['route_request']['uuid'])
    def test_stale_route_rejected(self):
        self.assertEqual(bind_route_response(self.prepared(),{}, {},current_context_token='old')['reason'],'STALE_ROUTE_CONTEXT')
    def test_native_route_failure_remains_failed(self):
        h=self.prepared()
        r=bind_route_response(h,{'status':{'success':False,'message':'The planned route is empty.'}}, {},current_context_token=h['context_token'])
        self.assertEqual(r['reason'],'ROUTE_UNAVAILABLE');self.assertFalse(r['execution_authorized'])
    def test_successful_route_never_means_completed(self):
        h=self.prepared();route={'uuid':h['route_request']['uuid'],'allow_modification':True,'segments':[{}]}
        r=bind_route_response(h,{'status':{'success':True}},route,current_context_token=h['context_token'])
        self.assertEqual(r['state'],'PLANNER_VALIDATION_PENDING');self.assertFalse(r['execution_authorized'])
        self.assertEqual(r['completion'],'NOT_COMPLETED')
