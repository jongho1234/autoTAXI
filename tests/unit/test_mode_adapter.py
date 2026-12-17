import sys,unittest,tempfile
from pathlib import Path
from unittest.mock import Mock
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts/run'))
from mode_command import GuardedClient,Coordinator
from rclpy.task import Future
from autoware_adapi_v1_msgs.srv import ChangeOperationMode
class AdapterTests(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup);self.c=Coordinator(self.tmp.name);self.c.confirm_hold(True)
 def response(self):
  r=ChangeOperationMode.Response();r.status.success=True;return r
 def test_old_server_response_fenced_through_real_adapter(self):
  raw=Mock();drive_native=Future();raw.call_async.return_value=drive_native
  d=GuardedClient(raw,self.c,'drive',True,self.c.ticket()).call_async(ChangeOperationMode.Request())
  raw_stop=Mock();stop_native=Future();raw_stop.call_async.return_value=stop_native
  s=GuardedClient(raw_stop,self.c,'stop').call_async(ChangeOperationMode.Request())
  stop_native.set_result(self.response());self.assertTrue(s.done());self.assertFalse(self.c.confirm_hold(True))
  drive_native.set_result(self.response());self.assertTrue(d.done());self.assertFalse(d.result().status.success);self.assertEqual(self.c.snapshot()['state'],'STOPPING');self.assertFalse(self.c.confirm_hold(True))
 def test_rain_uses_same_admission(self):
  raw=Mock();f=GuardedClient(raw,self.c,'drive').call_async(ChangeOperationMode.Request());raw.call_async.assert_not_called();self.assertFalse(f.result().status.success)
 def test_transport_unknown_retained(self):
  raw=Mock();raw.call_async.side_effect=RuntimeError('transport outcome unknown')
  f=GuardedClient(raw,self.c,'drive',True,self.c.ticket()).call_async(ChangeOperationMode.Request());self.assertFalse(f.result().status.success);self.assertTrue(self.c.snapshot()['pending'])
 def test_undiscovered_stop_blocks_drive_without_phantom_submission(self):
  raw=Mock();raw.service_is_ready.return_value=False
  f=GuardedClient(raw,self.c,'stop').call_async(ChangeOperationMode.Request())
  raw.call_async.assert_not_called();self.assertFalse(f.result().status.success)
  self.assertFalse(self.c.snapshot()['pending']);self.assertEqual(self.c.snapshot()['state'],'ERROR')
 def test_native_rejection_preserves_diagnostic(self):
  raw=Mock();native=Future();raw.call_async.return_value=native
  f=GuardedClient(raw,self.c,'drive',True,self.c.ticket()).call_async(ChangeOperationMode.Request())
  r=ChangeOperationMode.Response();r.status.success=False;r.status.message='target mode unavailable: duplicated node'
  native.set_result(r);self.assertEqual(f.result().status.message,r.status.message);self.assertFalse(self.c.snapshot()['pending'])
