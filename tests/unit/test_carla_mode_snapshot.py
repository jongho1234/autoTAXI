import sys,unittest
from pathlib import Path
from unittest.mock import Mock
from types import SimpleNamespace as S
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'scripts/run'))
from mode_observation import carla_ego_snapshot

class SnapshotTests(unittest.TestCase):
    def fixture(self):
        world=Mock();frame=Mock(frame=12);world.wait_for_tick.return_value=frame
        world.get_actors.return_value.filter.return_value=[S(id=119,attributes={'role_name':'ego_vehicle'})]
        actor=frame.find.return_value;actor.get_velocity.return_value.length.return_value=2.0
        actor.get_transform.return_value.location=S(x=1,y=2,z=3)
        return world,frame
    def test_speed_and_position_use_same_received_frame(self):
        world,frame=self.fixture();r=carla_ego_snapshot(world,11)
        self.assertEqual(r['speed'],2.);self.assertEqual(r['position'].x,1)
        frame.find.assert_called_once_with(119);world.wait_for_tick.assert_called_once_with(2.)
        world.tick.assert_not_called()
    def test_no_frame_cannot_confirm_hold(self):
        world,_=self.fixture();world.wait_for_tick.return_value=None
        self.assertIsNone(carla_ego_snapshot(world));world.get_actors.assert_not_called()
    def test_replayed_frame_cannot_confirm_hold(self):
        world,_=self.fixture();self.assertIsNone(carla_ego_snapshot(world,12))
    def test_missing_ego_snapshot_cannot_confirm_hold(self):
        world,frame=self.fixture();frame.find.return_value=None
        self.assertIsNone(carla_ego_snapshot(world))
    def test_ambiguous_ego_cannot_confirm_hold(self):
        world,_=self.fixture();world.get_actors.return_value.filter.return_value*=2
        self.assertIsNone(carla_ego_snapshot(world))
    def test_tick_timeout_cannot_confirm_hold(self):
        world,_=self.fixture();world.wait_for_tick.side_effect=RuntimeError('timeout')
        self.assertIsNone(carla_ego_snapshot(world))
