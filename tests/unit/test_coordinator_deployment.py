import json,sys,tempfile,time,unittest,os
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts/run'))
import coordinator_deployment as d
from prepare_interactive_rviz_config import remove_direct_mode_panels

class DeploymentTests(unittest.TestCase):
    def test_rviz_remaps_cover_late_clients(self):
        args=['rviz2']+['/api/operation_mode/'+s+':=/interactive/disabled_rviz_mode/'+s for s in d.MODE_SERVICES]
        self.assertTrue(d.rviz_mode_calls_disabled(args))
        self.assertFalse(d.rviz_mode_calls_disabled(args[:-1]))
        self.assertFalse(d.rviz_mode_calls_disabled(['rviz2','-d','panels-removed.rviz']))
    def test_empty_marker_never_enables_drive(self):
        with tempfile.TemporaryDirectory()as t:
            (Path(t)/'mode-coordinator.enabled').touch();self.assertFalse(d.verify_permit(t))
    def fixture(self,t):
        r={'init':{'pid':1,'start_ticks':10}};a={'process':{'pid':123,'start_ticks':20}}
        p={'init':r['init'],'manager':a['process'],'hashes':d.hashes(),'created':time.monotonic(),'epoch':4,'checks_passed':True}
        d.atomic(Path(t)/'mode-coordinator.enabled',p);return r,a,p
    def test_session_epoch_and_expiration_are_bound(self):
        with tempfile.TemporaryDirectory()as t:
            r,a,p=self.fixture(t)
            with patch.object(d,'session_verified',return_value=(r,a)):
                self.assertTrue(d.verify_permit(t,4));self.assertFalse(d.verify_permit(t,5))
                p['created']-=601;d.atomic(Path(t)/'mode-coordinator.enabled',p)
                self.assertFalse(d.verify_permit(t,4))
    def test_source_change_revokes_permission(self):
        with tempfile.TemporaryDirectory()as t:
            r,a,p=self.fixture(t);p['hashes']={};d.atomic(Path(t)/'mode-coordinator.enabled',p)
            with patch.object(d,'session_verified',return_value=(r,a)):self.assertFalse(d.verify_permit(t,4))
    def test_process_change_revokes_permission(self):
        with tempfile.TemporaryDirectory()as t:
            r,a,p=self.fixture(t);a['process']={'pid':123,'start_ticks':99}
            with patch.object(d,'session_verified',return_value=(r,a)):self.assertFalse(d.verify_permit(t))
    def test_shutdown_identity_survives_source_update_but_drive_attestation_does_not(self):
        with tempfile.TemporaryDirectory() as t:
            init=d.identity(1);manager=d.identity(os.getpid())
            d.atomic(Path(t)/'mode-session.json',{'init':init})
            d.atomic(Path(t)/'mode-manager-loaded.json',{
                'process':manager,'hashes':{'interactive_pose_manager.py':'loaded-before-edit'},
                'gui_hashes':{}})
            session,receipt=d.shutdown_session_verified(t)
            self.assertEqual(session['init'],init);self.assertEqual(receipt['process'],manager)
            with self.assertRaisesRegex(RuntimeError,'manager code/process not current'):
                d.session_verified(t)
    def test_shutdown_identity_rejects_replaced_session(self):
        with tempfile.TemporaryDirectory() as t:
            manager=d.identity(os.getpid())
            d.atomic(Path(t)/'mode-session.json',{'init':{'pid':-1,'start_ticks':1}})
            d.atomic(Path(t)/'mode-manager-loaded.json',{
                'process':manager,'hashes':{'interactive_pose_manager.py':'old'},'gui_hashes':{}})
            with self.assertRaisesRegex(RuntimeError,'session identity changed'):
                d.shutdown_session_verified(t)
    def test_rviz_state_panel_preserved_with_mode_remaps(self):
        raw='Panels:\n  - Class: rviz_common/Displays\n    Name: map\n  - Class: rviz_plugins::AutowareStatePanel\n    Name: mode\n  - Class: rviz_plugins/ControlModeDisplay\n    Name: control\n  - Class: rviz_interactive_control/InteractiveControlPanel\n    Name: project\nVisualization Manager:\n  keep: unchanged\n'
        s=remove_direct_mode_panels(raw);self.assertIn('Class: rviz_plugins::AutowareStatePanel\n    Name: mode',s);self.assertNotIn('ControlModeDisplay',s)
        self.assertIn('InteractiveControlPanel',s);self.assertIn('keep: unchanged',s);self.assertEqual(remove_direct_mode_panels(s),s)
