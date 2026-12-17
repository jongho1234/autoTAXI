"""Read-only inspector regression tests without requiring a ROS runtime."""
import contextlib
import importlib.util
import io
import json
import sys
import types
import unittest
from pathlib import Path
from unittest.mock import patch


class FakeByte:
    def __init__(self, value):
        self.value = value

    def __int__(self):
        return self.value


class FakeNode:
    def __init__(self):
        self.subscriptions = []

    def create_subscription(self, msg_cls, topic, callback, qos):
        item = (topic, callback, qos)
        self.subscriptions.append(item)
        return item

    def destroy_subscription(self, sub):
        pass

    def destroy_node(self):
        pass


def pose(x, y):
    return types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=y))


def message_stamp(seconds):
    return types.SimpleNamespace(stamp=types.SimpleNamespace(sec=seconds, nanosec=0))


class InspectorQosTests(unittest.TestCase):
    def test_latched_modified_goal_and_uuid_safe_summary(self):
        node = FakeNode()
        modules = {}
        rclpy = types.ModuleType('rclpy')
        rclpy.init = lambda: None
        rclpy.shutdown = lambda: None
        rclpy.create_node = lambda name: node
        delivered = set()
        durability = types.SimpleNamespace(TRANSIENT_LOCAL='transient_local')
        qos_mod = types.ModuleType('rclpy.qos')
        qos_mod.DurabilityPolicy = durability
        qos_mod.QoSProfile = lambda **kwargs: types.SimpleNamespace(**kwargs)
        qos_mod.qos_profile_sensor_data = object()
        def spin_once(node, timeout_sec=0):
            for topic, callback, _ in node.subscriptions:
                if topic in delivered:
                    continue
                delivered.add(topic)
                route_uuid = [FakeByte(n) for n in range(16)]
                if topic.endswith('/modified_goal'):
                    callback(types.SimpleNamespace(uuid=types.SimpleNamespace(uuid=route_uuid),
                                                   pose=pose(-114.0, -138.0)))
                elif topic.endswith('/route'):
                    callback(types.SimpleNamespace(uuid=types.SimpleNamespace(uuid=route_uuid),
                                                   goal_pose=pose(-114.0, -140.0),
                                                   segments=[1, 2], header=message_stamp(101)))
                elif topic.endswith('/path_with_lane_id'):
                    def point(x, y):
                        return types.SimpleNamespace(point=types.SimpleNamespace(pose=pose(x, y)))
                    callback(types.SimpleNamespace(points=[point(-149.0, -106.0), point(-114.0, -138.0)],
                                                   header=message_stamp(102)))
        rclpy.spin_once = spin_once
        modules['rclpy'] = rclpy
        modules['rclpy.qos'] = qos_mod
        fake_msgs = [
            ('autoware_planning_msgs', 'LaneletRoute', 'PoseWithUuidStamped'),
            ('autoware_internal_planning_msgs', 'PathWithLaneId'),
        ]
        for parent_name, *cls_names in fake_msgs:
            parent = types.ModuleType(parent_name)
            msg_module = types.ModuleType(parent_name+'.msg')
            for cls in cls_names:
                setattr(msg_module, cls, type(cls, (), {}))
            parent.msg = msg_module
            modules[parent_name] = parent
            modules[parent_name+'.msg'] = msg_module
        path = Path(__file__).resolve().parents[2] / 'scripts/run/inspect_native_route_path.py'
        with patch.dict(sys.modules, modules), io.StringIO() as stdout, contextlib.redirect_stdout(stdout):
            spec = importlib.util.spec_from_file_location('inspect_native_route_path_test', path)
            inspector = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(inspector)
            inspector.run(seconds=0.02)
            record = json.loads(stdout.getvalue())
        goal_sub = next(qos for topic, _, qos in node.subscriptions if topic.endswith('/modified_goal'))
        self.assertEqual(goal_sub.durability, 'transient_local')
        self.assertEqual(record['observed_topics'], ['modified_goal', 'path', 'route'])
        self.assertEqual(record['modified_goal_uuid_matches_route'], True)
        self.assertEqual(record['modified_goal_to_route_goal_m'], 2.0)
        self.assertEqual(record['path_end_to_modified_goal_m'], 0.0)
        self.assertEqual(record['route']['uuid'], list(range(16)))


if __name__ == '__main__':
    unittest.main()
