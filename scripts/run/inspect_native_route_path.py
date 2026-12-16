#!/usr/bin/env python3
"""Read-only Route/Path/modified-goal snapshot; publishes and calls nothing."""
import json
import math
import os
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from autoware_planning_msgs.msg import LaneletRoute, PoseWithUuidStamped
from autoware_internal_planning_msgs.msg import PathWithLaneId


def position(pose):
    return [round(float(pose.position.x), 4), round(float(pose.position.y), 4)]


def stamp(header):
    return round(header.stamp.sec + header.stamp.nanosec * 1e-9, 3)


def run(seconds=6.0):
    rclpy.init()
    node = rclpy.create_node('inspect_native_route_path_readonly')
    result = {}
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subs = []
    for key, topic, msg_cls, qos in (
        ('route', '/planning/mission_planning/route', LaneletRoute, latched),
        ('path', '/planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id', PathWithLaneId, qos_profile_sensor_data),
        ('modified_goal', '/behavior_path_planner/output/modified_goal', PoseWithUuidStamped, latched),
    ):
        subs.append(node.create_subscription(msg_cls, topic,
                    lambda msg, key=key: result.update({key: (msg, time.monotonic())}), qos))
    until = time.monotonic() + seconds
    try:
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.2)
        record = {'ros_domain_id': os.environ.get('ROS_DOMAIN_ID', '(default)'),
                  'observed_topics': sorted(result),
                  'observation_note': ('modified_goal uses TRANSIENT_LOCAL subscriber QoS; '
                                       'missing data or a UUID mismatch does not prove BPP is disabled.')}
        route = result.get('route', (None,))[0]
        path = result.get('path', (None,))[0]
        mod = result.get('modified_goal', (None,))[0]
        if route is not None:
            record['route'] = {'uuid': [int(v) for v in route.uuid.uuid],
                               'goal': position(route.goal_pose),
                               'segment_count': len(route.segments),
                               'stamp': stamp(route.header)}
        if path is not None:
            last = path.points[-1].point.pose if path.points else None
            first = path.points[0].point.pose if path.points else None
            record['path'] = {'points': len(path.points),
                              'first': position(first) if first else None,
                              'last': position(last) if last else None,
                              'stamp': stamp(path.header)}
            if route and last:
                record['path_end_to_route_goal_m'] = round(math.dist(
                    position(last), position(route.goal_pose)), 4)
        if mod is not None:
            modified_position = position(mod.pose)
            record['modified_goal'] = {'uuid': [int(v) for v in mod.uuid.uuid],
                                       'pose': modified_position}
            if route:
                record['modified_goal_uuid_matches_route'] = ([int(v) for v in mod.uuid.uuid]
                                                              == [int(v) for v in route.uuid.uuid])
                if record['modified_goal_uuid_matches_route']:
                    record['modified_goal_to_route_goal_m'] = round(
                        math.dist(modified_position, position(route.goal_pose)), 4)
                    if path is not None and path.points:
                        record['path_end_to_modified_goal_m'] = round(
                            math.dist(position(path.points[-1].point.pose), modified_position), 4)
        print(json.dumps(record, ensure_ascii=False, indent=2))
    finally:
        for sub in subs:
            node.destroy_subscription(sub)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    run()
