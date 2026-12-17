import importlib.util,pathlib,tempfile,unittest,threading,time
spec=importlib.util.spec_from_file_location('coordinator',pathlib.Path(__file__).resolve().parents[2]/'scripts/run/drive_stop_coordinator.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
class Tests(unittest.TestCase):
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup);self.c=m.Coordinator(self.tmp.name);self.c.confirm_hold(True)
 def drive(self):return self.c.submit('drive',lambda:object(),self.c.ticket(),True)[0]
 def stop(self):return self.c.submit('stop',lambda:object())[0]
 def test_retry_after_stop(self):
  t=self.c.ticket();self.stop()
  with self.assertRaises(RuntimeError):self.c.submit('drive',lambda:self.fail('sent'),t,True)
 def test_delayed_server_application(self):
  server={'mode':'STOP'};d=self.c.submit('drive',lambda:None,self.c.ticket(),True)[0];s=self.stop();self.c.complete(s,True)
  self.assertFalse(self.c.confirm_hold(True));server['mode']='AUTO';self.c.complete(d,True)
  self.assertFalse(self.c.confirm_hold(True));s=self.c.submit('stop',lambda:server.update(mode='STOP'))[0];self.c.complete(s,True)
  self.assertTrue(self.c.confirm_hold(server['mode']=='STOP'));self.assertEqual(self.c.snapshot()['state'],'HOLD')
 def test_new_route_pending_rejected(self):
  self.drive()
  with self.assertRaises(RuntimeError):self.c.invalidate()
 def test_route_invalidates_old_ticket(self):
  t=self.c.ticket();self.c.invalidate();self.c.confirm_hold(True)
  with self.assertRaises(RuntimeError):self.c.submit('drive',lambda:None,t,True)
 def test_rain_cannot_restart_hold(self):
  with self.assertRaises(RuntimeError):self.c.submit('drive',lambda:self.fail('resume sent'),self.c.ticket(),False)
 def test_repeated_stop_and_new_explicit_drive(self):
  for _ in range(4):
   d=self.drive();s=self.stop();self.c.complete(d,True);self.c.complete(s,True);self.assertFalse(self.c.confirm_hold(True));s=self.stop();self.c.complete(s,True);self.assertTrue(self.c.confirm_hold(True))
  d=self.drive();self.assertTrue(self.c.complete(d,True))
 def test_unknown_survives_client_death(self):
  self.drive();other=m.Coordinator(self.tmp.name);self.assertTrue(other.snapshot()['pending']);self.assertFalse(other.confirm_hold(True))
 def test_admission_send_serialized_with_stop(self):
  entered=threading.Event();release=threading.Event();order=[]
  def send():entered.set();release.wait(2);order.append('drive sent')
  a=threading.Thread(target=lambda:self.c.submit('drive',send,self.c.ticket(),True));a.start();self.assertTrue(entered.wait(1))
  other=m.Coordinator(self.tmp.name);b=threading.Thread(target=lambda:other.submit('stop',lambda:order.append('stop sent')));b.start();time.sleep(.02);release.set();a.join();b.join();self.assertEqual(order,['drive sent','stop sent'])
 def test_process_boundary(self):
  import multiprocessing
  ctx=multiprocessing.get_context('fork');entered=ctx.Event();release=ctx.Event();events=ctx.Queue()
  def driver():
   c=m.Coordinator(self.tmp.name)
   def send():entered.set();release.wait(2);events.put('drive')
   c.submit('drive',send,c.ticket(),True)
  def stopper():m.Coordinator(self.tmp.name).submit('stop',lambda:events.put('stop'))
  a=ctx.Process(target=driver);a.start();self.assertTrue(entered.wait(1));b=ctx.Process(target=stopper);b.start();time.sleep(.05);release.set();a.join(3);b.join(3)
  self.assertEqual((a.exitcode,b.exitcode),(0,0));self.assertEqual([events.get(timeout=1),events.get(timeout=1)],['drive','stop'])
  self.assertEqual(self.c.snapshot()['state'],'STOPPING')
if __name__=='__main__':unittest.main()
