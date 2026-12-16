#!/usr/bin/env python3
"""Read-only audit of actual PredictedObjects messages at policy input."""
import argparse
import json
import math
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from autoware_perception_msgs.msg import PredictedObjects


class Audit(Node):
    def __init__(self):
        super().__init__('front_vehicle_policy_message_audit')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.ros_now = 0.0
        self.received = []
        self.create_subscription(Clock, '/clock', self.clock_cb, 10)
        self.create_subscription(PredictedObjects, '/perception/object_recognition/objects', self.objects_cb,
                                 qos_profile_sensor_data)

    def clock_cb(self, msg):
        self.ros_now = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9

    def objects_cb(self, msg):
        from front_vehicle_response.policy import normalize_predicted_objects
        frame = msg.header.frame_id
        normalized = normalize_predicted_objects(
            msg, {'frame_id': frame, 'x': 0.0, 'y': 0.0, 'yaw_rad': 0.0},
            now_ros_sec=self.ros_now, max_age_s=0.5)
        labels, ids, speeds, paths = [], [], [], []
        for obj in msg.objects:
            labels.extend(int(item.label) for item in obj.classification)
            ids.append(bytes(obj.object_id.uuid).hex())
            twist = obj.kinematics.initial_twist_with_covariance.twist.linear
            speeds.append(math.hypot(twist.x, twist.y))
            paths.append(len(obj.kinematics.predicted_paths))
        self.received.append({
            'wall_monotonic': time.monotonic(), 'stamp': self.ros_now,
            'frame_id': frame, 'objects': len(msg.objects),
            'labels': labels, 'track_ids': ids, 'speed_mps': speeds,
            'predicted_path_counts': paths, 'policy_normalization_valid': normalized['valid'],
            'policy_normalized_count': len(normalized['objects']),
            'policy_vehicle_count': sum(bool(item['vehicle']) for item in normalized['objects']),
            'policy_unknown_count': sum(not item['classification_known'] for item in normalized['objects']),
        })


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--duration', type=float, default=18.0)
    p.add_argument('--output', required=True)
    args = p.parse_args()
    rclpy.init()
    node = Audit()
    end = time.monotonic() + args.duration
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        samples = node.received
        all_ids = [ident for sample in samples for ident in sample['track_ids']]
        car_label = 1  # autoware_perception_msgs ObjectClassification::CAR
        result = {
            'schema': 'front_vehicle_policy_input_replay_audit/v1',
            'samples': len(samples),
            'nonempty_samples': sum(sample['objects'] > 0 for sample in samples),
            'policy_valid_samples': sum(sample['policy_normalization_valid'] for sample in samples),
            'car_classified_samples': sum(car_label in sample['labels'] for sample in samples),
            'unique_track_ids': sorted(set(all_ids)),
            'stable_single_track_fraction': (max((all_ids.count(i) for i in set(all_ids)), default=0) / len(all_ids)) if all_ids else 0.0,
            'mean_speed_mps': (sum(v for s in samples for v in s['speed_mps']) / sum(len(s['speed_mps']) for s in samples)) if any(s['speed_mps'] for s in samples) else None,
            'predicted_path_samples': sum(any(n > 0 for n in s['predicted_path_counts']) for s in samples),
            'message_samples': samples,
        }
        Path(args.output).write_text(json.dumps(result, indent=2, sort_keys=True) + '\n')
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps({k: v for k, v in result.items() if k != 'message_samples'}, sort_keys=True))
    if not samples:
        raise SystemExit('no /perception/object_recognition/objects messages received')
    if not result['car_classified_samples']:
        raise SystemExit('no CAR classification reached the policy-input topic')
    if not result['predicted_path_samples']:
        raise SystemExit('prediction path absent at policy-input topic')


if __name__ == '__main__':
    main()
