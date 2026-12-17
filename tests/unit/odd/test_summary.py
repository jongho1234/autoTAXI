import importlib.util
from pathlib import Path
import unittest
ROOT=Path(__file__).resolve().parents[3]
spec=importlib.util.spec_from_file_location('odd_summary',ROOT/'scripts/run/summarize_odd.py')
module=importlib.util.module_from_spec(spec); spec.loader.exec_module(module)

def row(t,confirmed=False):
    return dict(event='odd_status',session_id='a',state='STOP_CONFIRMED' if confirmed else 'STOP_REQUIRED',
                stop_required=True,stop_confirmed=confirmed,reasons=[],elapsed_wall_s=t,
                carla_sim_time=1000+t,stop_actuation_enabled=False)

class SummaryTests(unittest.TestCase):
    def test_request_is_not_confirmation(self):
        result=module.summarize([row(0),dict(event='odd_stop_request')])
        self.assertEqual(result['stop_requests_logged'],1)
        self.assertFalse(result['physical_standstill_confirmed_observed'])
    def test_ack_is_not_confirmation(self):
        result=module.summarize([row(0),dict(event='odd_stop_response',success=True)])
        self.assertFalse(result['physical_standstill_confirmed_observed'])
    def test_confirmation_keeps_time_domains_separate(self):
        result=module.summarize([row(1),row(3,True)])
        self.assertEqual(result['requirement_to_standstill_carla_sim_s'],2)
    def test_sessions_may_not_be_mixed(self):
        other=row(3);other['session_id']='b'
        with self.assertRaises(ValueError): module.summarize([row(0),other])
    def test_empty_log_rejected(self):
        with self.assertRaises(ValueError): module.summarize([])
