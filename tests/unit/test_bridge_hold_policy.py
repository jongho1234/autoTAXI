import unittest
from bridge_hold_policy import HoldRelease, LaunchThrottle


class LaunchTests(unittest.TestCase):
    def test_slew_and_no_extra_throttle(self):
        p=LaunchThrottle()
        values=[p.filter(i*.05,.4,0,0,True) for i in range(100)]
        self.assertEqual(values[0],0.)
        self.assertLessEqual(max(values),.4)
        self.assertGreater(values[-1],.10)
        self.assertTrue(all(b-a<=.00250001 for a,b in zip(values,values[1:])))

    def test_brake_and_stop_are_immediate(self):
        p=LaunchThrottle()
        for i in range(20):p.filter(i*.05,.3,0,.3,True)
        self.assertEqual(p.filter(1.,.3,.1,.3,True),0.)
        self.assertEqual(p.filter(1.05,.3,0,.3,False),0.)
        self.assertEqual(p.filter(2.,.3,0,0,True),0.)

    def test_native_reduction_and_exit_without_jump(self):
        p=LaunchThrottle()
        for i in range(70):v=p.filter(i*.05,.08,0,.6,True)
        self.assertTrue(p.complete)
        self.assertEqual(v,.08)
        self.assertEqual(p.filter(3.5,0,0,.6,True),0.)

    def test_bad_clock_rejected(self):
        p=LaunchThrottle();p.filter(1,.1,0,0,True)
        with self.assertRaises(ValueError):p.filter(2,.1,0,0,True)


class HoldTests(unittest.TestCase):
    def setUp(self):
        self.p = HoldRelease()
        self.j = {'epoch': 4, 'state': 'DRIVING', 'pending': {}}

    def call(self, t, **kw):
        args = dict(journal=self.j, permit=True, autonomous=True,
                    debug_fresh=True, control_at=t)
        args.update(kw)
        return self.p.allow(t, **args)

    def test_startup_and_pending_hold(self):
        self.assertFalse(self.call(1, journal={}))
        self.assertFalse(self.call(2, journal={**self.j, 'state':'DRIVE_PENDING'}))

    def test_only_new_native_command_releases(self):
        self.assertFalse(self.call(1))
        self.assertFalse(self.call(1.1, control_at=.9))
        self.assertTrue(self.call(1.2))

    def test_stop_and_late_response_hold(self):
        self.call(1)
        self.assertTrue(self.call(1.1))
        self.assertFalse(self.call(1.2, journal={**self.j,'state':'STOPPING'}))
        self.assertFalse(self.call(1.3, autonomous=False))

    def test_missing_permit_stale_command_and_status(self):
        self.call(1)
        self.assertFalse(self.call(2, control_at=1.1))
        self.assertFalse(self.call(3, debug_fresh=False))
        self.assertFalse(self.call(4, permit=False))

    def test_new_epoch_requires_new_command(self):
        self.call(1)
        self.assertTrue(self.call(1.1))
        self.j['epoch'] = 5
        self.assertFalse(self.call(2, control_at=1.9))
        self.assertTrue(self.call(2.1))
