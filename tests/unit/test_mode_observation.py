import sys,unittest
from pathlib import Path
from types import SimpleNamespace as S
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts/run'))
from mode_observation import mode_confirmed

class ObservationTests(unittest.TestCase):
    def test_latched_mode_and_periodic_native_debug_support_two_second_hold(self):
        for i in range(31):
            now=100+i/10
            self.assertTrue(mode_confirmed(1,False,S(status='STOP',in_transition=False),now,now))
    def test_missing_stale_or_conflicting_native_state_fails_closed(self):
        for debug,stamp in [(None,100),(S(status='STOP',in_transition=False),98),
                            (S(status='AUTONOMOUS',in_transition=False),100),
                            (S(status='STOP',in_transition=True),100)]:
            self.assertFalse(mode_confirmed(1,False,debug,stamp,100))
    def test_api_transition_and_disagreement_are_not_confirmed(self):
        self.assertFalse(mode_confirmed(1,True,S(status='STOP',in_transition=False),100,100))
        self.assertFalse(mode_confirmed(2,False,S(status='STOP',in_transition=False),100,100))
