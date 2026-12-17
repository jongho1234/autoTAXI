import contextlib
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from route_ownership import RouteOwnership, _digest, _plain


class RosValue:
    def __init__(self, **fields):
        self.__dict__.update(fields)

    def get_fields_and_field_types(self):
        return {key: 'value' for key in self.__dict__}


def pose(x, y=0.0):
    return RosValue(position=RosValue(x=x, y=y, z=0.0),
                    orientation=RosValue(x=0.0, y=0.0, z=0.0, w=1.0))


def route(goal, *, route_uuid=None, stamp=(12, 34), segment_id=930000018):
    route_uuid = route_uuid or [1] * 16
    primitive = RosValue(id=segment_id, primitive_type='lane')
    section = RosValue(preferred_primitive=primitive, primitives=[primitive])
    return RosValue(uuid=RosValue(uuid=route_uuid),
        header=RosValue(frame_id='map', stamp=RosValue(sec=stamp[0], nanosec=stamp[1])),
        goal_pose=goal, segments=[section])


class FakeCoordinator:
    def __init__(self, directory, state):
        self.directory = Path(directory)
        self.state = state

    @contextlib.contextmanager
    def locked(self):
        yield self.state

    def write(self, state):
        self.state = json.loads(json.dumps(state))

    def snapshot(self):
        return json.loads(json.dumps(self.state))


class ModifiedGoalOwnershipTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.directory = Path(self.tmp.name)
        self.config = dict(enabled=True, schema_version=1, session_id='test-session',
                           map_sha256='a' * 64, vehicle_sha256='b' * 64)
        (self.directory / 'route-ownership-config.json').write_text(json.dumps(self.config))
        initial = route(pose(0.0))
        sections = [dict(preferred=930000018, primitives=[930000018])]
        from route_ownership import _digest as digest
        state = dict(epoch=4, state='DRIVING', confirmed=False,
            route_ownership=dict(config=digest(self.config), session_id='test-session',
                revision=1, pending=None, history=[], route_uuid=[1] * 16,
                lease=dict(family='passenger', mission_id='mission-1', generation=2,
                           epoch=4, revision=1, phase='ACTIVE', goal_fingerprint=digest(_plain(initial.goal_pose))),
                pickup=dict(phase='ACTIVE', request_id='mission-1', generation=2, epoch=4,
                    active_uuid=[1] * 16, native_goal=_plain(initial.goal_pose),
                    native_segments=sections, point_goal_modification_allowed=True,
                    route_publisher_gid_sha256='d' * 64)))
        self.coordinator = FakeCoordinator(self.directory, state)
        self.guard = RouteOwnership(self.coordinator)
        self.source = dict(topic='/planning/scenario_planning/modified_goal',
            node_name='behavior_path_planner',
            node_namespace='/planning/scenario_planning/lane_driving/behavior_planning',
            publisher_gid_sha256='c' * 64)
        self.route_gid = 'd' * 64
        self.modified = RosValue(uuid=RosValue(uuid=[1] * 16),
            header=RosValue(frame_id='map', stamp=RosValue(sec=12, nanosec=34)),
            pose=pose(1.0))

    def tearDown(self):
        self.tmp.cleanup()

    def test_verified_goal_before_route_update_preserves_pickup_lease(self):
        self.assertEqual(self.guard.observe_modified_goal(self.modified, self.source), 'STORED')
        self.guard.observe_route(route(pose(1.0)), self.route_gid)
        state = self.coordinator.snapshot()['route_ownership']
        self.assertEqual(state['lease']['phase'], 'ACTIVE')
        self.assertEqual(state['pickup']['native_goal']['position']['x'], 1.0)
        self.assertTrue(state['pickup']['last_modified_goal_adoption']['segments_unchanged'])

    def test_route_first_is_adopted_only_after_matching_planner_evidence(self):
        self.guard.observe_route(route(pose(1.0)), self.route_gid)
        self.assertEqual(self.coordinator.snapshot()['route_ownership']['lease']['phase'], 'ACTIVE')
        self.assertIn('pending_goal_change', self.coordinator.snapshot()['route_ownership']['pickup'])
        self.assertEqual(self.guard.observe_modified_goal(self.modified, self.source),
                         'ADOPTED_PENDING_ROUTE_GOAL')
        state = self.coordinator.snapshot()['route_ownership']
        self.assertEqual(state['lease']['phase'], 'ACTIVE')
        self.assertNotIn('pending_goal_change', state['pickup'])
        self.assertEqual(state['pickup']['native_goal']['position']['x'], 1.0)

    def test_unverified_goal_change_expires_and_revokes(self):
        untrusted = dict(self.source, node_name='unexpected_publisher')
        self.assertEqual(self.guard.observe_modified_goal(self.modified, untrusted), 'UNTRUSTED_PUBLISHER')
        self.guard.observe_route(route(pose(1.0)), self.route_gid)
        state = self.coordinator.snapshot()
        state['route_ownership']['pickup']['pending_goal_change']['observed_monotonic'] = 0.0
        self.coordinator.write(state)
        self.assertEqual(self.guard.expire_pending_pickup_goal_change(now=10.0),
                         'REVOKED_UNVERIFIED_GOAL_CHANGE')
        self.assertEqual(self.coordinator.snapshot()['route_ownership']['lease']['phase'], 'REVOKED')

    def test_segment_change_still_revokes_even_with_matching_goal(self):
        self.guard.observe_modified_goal(self.modified, self.source)
        self.guard.observe_route(route(pose(1.0), segment_id=930000019), self.route_gid)
        state = self.coordinator.snapshot()['route_ownership']
        self.assertEqual(state['lease']['phase'], 'REVOKED')
        self.assertEqual(state['lease']['first_revoke_reason'], 'ACTIVE_PICKUP_ROUTE_CONTENT_CHANGED')

    def test_external_route_uuid_still_revokes(self):
        self.guard.observe_route(route(pose(1.0), route_uuid=[2] * 16), self.route_gid)
        state = self.coordinator.snapshot()['route_ownership']
        self.assertEqual(state['lease']['phase'], 'REVOKED')
        self.assertEqual(state['lease']['first_revoke_reason'], 'UNAPPROVED_PICKUP_ROUTE')

    def test_goal_from_different_route_writer_revokes_despite_bpp_evidence(self):
        self.guard.observe_modified_goal(self.modified, self.source)
        self.guard.observe_route(route(pose(1.0)), 'e' * 64)
        state = self.coordinator.snapshot()['route_ownership']
        self.assertEqual(state['lease']['phase'], 'REVOKED')
        self.assertEqual(state['lease']['first_revoke_reason'], 'ACTIVE_PICKUP_ROUTE_CONTENT_CHANGED')

    def test_unchanged_route_keeps_legacy_pickup_ownership(self):
        self.guard.observe_route(route(pose(0.0)), self.route_gid)
        state = self.coordinator.snapshot()['route_ownership']
        self.assertEqual(state['lease']['phase'], 'ACTIVE')
        self.assertNotIn('pending_goal_change', state['pickup'])


if __name__ == '__main__':
    unittest.main()
