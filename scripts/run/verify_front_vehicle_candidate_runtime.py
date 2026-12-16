#!/usr/bin/env python3
"""Fail-closed read-only verification for the opt-in CenterPoint V4 launch."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys


def sha(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def cli(args, timeout=8):
    result = subprocess.run(args, text=True, capture_output=True, timeout=timeout)
    if result.returncode:
        raise RuntimeError(f"command failed ({' '.join(args)}): {result.stderr.strip()}")
    return result.stdout.strip()


def topic(topic_name):
    output = cli(['ros2', 'topic', 'info', topic_name, '--verbose'])
    info = {'topic': topic_name, 'raw': output}
    for line in output.splitlines():
        if line.strip().startswith('Type:'):
            info['type'] = line.split(':', 1)[1].strip()
        elif line.strip().startswith('Publisher count:'):
            info['publishers'] = int(line.split(':', 1)[1].strip())
        elif line.strip().startswith('Subscription count:'):
            info['subscribers'] = int(line.split(':', 1)[1].strip())
    return info


def run(manifest_path):
    manifest = json.loads(Path(manifest_path).read_text())
    if manifest.get('status') != 'CANDIDATE_VALIDATED_NOT_ACTIVE':
        raise RuntimeError('candidate preflight manifest is not valid')
    if manifest.get('front_vehicle_behavior_enabled') or manifest.get('bpp_lane_change_enabled'):
        raise RuntimeError('front vehicle behavior must remain disabled')
    model_dir = Path(manifest['model_container_mount'])
    model_checks = {}
    for name, expected in manifest['model_files'].items():
        actual = model_dir / name
        if not actual.is_file() or sha(actual) != expected['sha256']:
            raise RuntimeError(f'model asset missing/hash mismatch: {actual}')
        model_checks[name] = {'sha256': sha(actual), 'bytes': actual.stat().st_size}
    bpp_path = Path(manifest['bpp_mount_target'])
    if not bpp_path.is_file() or sha(bpp_path) != manifest['bpp_candidate_sha256']:
        raise RuntimeError('mounted BPP candidate file hash does not match preflight')

    nodes = cli(['ros2', 'node', 'list']).splitlines()
    detector_nodes = [n for n in nodes if 'lidar_centerpoint' in n]
    if not detector_nodes:
        raise RuntimeError('CenterPoint lidar_centerpoint node not present')
    detector = detector_nodes[0]
    model_paths = {
        'encoder_engine_path': model_dir / 'pts_voxel_encoder_centerpoint_tiny.engine',
        'encoder_onnx_path': model_dir / 'pts_voxel_encoder_centerpoint_tiny.onnx',
        'head_engine_path': model_dir / 'pts_backbone_neck_head_centerpoint_tiny.engine',
        'head_onnx_path': model_dir / 'pts_backbone_neck_head_centerpoint_tiny.onnx',
    }
    loaded_model_paths = {}
    for parameter, expected_path in model_paths.items():
        actual = cli(['ros2', 'param', 'get', detector, parameter]).rsplit(':', 1)[-1].strip()
        if Path(actual) != expected_path:
            raise RuntimeError(f'CenterPoint loaded model path mismatch {parameter}: {actual}')
        loaded_model_paths[parameter] = actual
    classes = cli(['ros2', 'param', 'get', detector, 'model_params.class_names'])
    if not all(name in classes for name in ('CAR', 'TRUCK', 'BUS')):
        raise RuntimeError(f'CenterPoint model class configuration mismatch: {classes}')
    planner = '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner'
    expected_params = {
        'lane_change.target_object.unknown': 'True',
        'lane_change.collision_check.use_all_predicted_paths': 'True',
        'lane_change.collision_check.check_current_lanes': 'True',
        'refine_goal_search_radius_range': '0.0',
    }
    params = {}
    for key, expected in expected_params.items():
        actual = cli(['ros2', 'param', 'get', planner, key])
        value = actual.rsplit(':', 1)[-1].strip()
        if value.lower() != expected.lower():
            raise RuntimeError(f'live BPP parameter mismatch {key}: expected {expected}, got {actual}')
        params[key] = actual

    ground_truth = os.environ.get('INTERACTIVE_CARLA_GROUND_TRUTH_OBJECTS') == '1'
    centerpoint_topic = '/perception/object_recognition/detection/centerpoint/objects'
    expected_topics = {
        '/sensing/lidar/concatenated/pointcloud': ('sensor_msgs/msg/PointCloud2', 0, 1),
        centerpoint_topic: ('autoware_perception_msgs/msg/DetectedObjects', 1, 0 if ground_truth else 1),
        '/perception/object_recognition/tracking/objects': ('autoware_perception_msgs/msg/TrackedObjects', 1, 1),
        '/perception/object_recognition/objects': ('autoware_perception_msgs/msg/PredictedObjects', 1, 1),
    }
    if ground_truth:
        ground_truth_topic = '/perception/object_recognition/detection/carla_ground_truth/objects'
        expected_topics[ground_truth_topic] = ('autoware_perception_msgs/msg/DetectedObjects', 1, 1)
        tracker = '/perception/object_recognition/tracking/multi_object_tracker'
        detected_type = ': autoware_perception_msgs/msg/DetectedObjects'
        inputs = [
            line.strip().removesuffix(detected_type)
            for line in cli(['ros2', 'node', 'info', tracker]).splitlines()
            if line.strip().endswith(detected_type)
        ]
        if inputs != [ground_truth_topic]:
            raise RuntimeError(f'Ground truth Tracker must have exactly one detection input: {inputs}')
    topics = {}
    for name, (msg_type, min_pub, min_sub) in expected_topics.items():
        observed = topic(name)
        if observed.get('type') != msg_type:
            raise RuntimeError(f'{name} type mismatch: {observed.get("type")}')
        if observed.get('publishers', 0) < min_pub or observed.get('subscribers', 0) < min_sub:
            raise RuntimeError(f'{name} publisher/subscriber graph incomplete')
        topics[name] = {k: v for k, v in observed.items() if k != 'raw'}
    return {
        'schema': 'front_vehicle_centerpoint_runtime_verification/v1',
        'result': 'PASS',
        'candidate': manifest['candidate_model'],
        'behavior_enabled': False,
        'tracker_detection_source': 'carla_ground_truth' if ground_truth else 'centerpoint',
        'model_mount': str(model_dir),
        'model_assets_verified': model_checks,
        'loaded_model_paths': loaded_model_paths,
        'loaded_model_classes': classes,
        'bpp_mount': str(bpp_path),
        'bpp_sha256': sha(bpp_path),
        'bpp_live_parameters': params,
        'detector_nodes': detector_nodes,
        'topics': topics,
        'note': 'Policy code remains OFF; predicted-object publication is verified, not a maneuver request.'
    }


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--manifest', required=True)
    p.add_argument('--output', required=True)
    args = p.parse_args()
    result = run(args.manifest)
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_suffix(out.suffix + '.tmp')
    tmp.write_text(json.dumps(result, indent=2, sort_keys=True) + '\n')
    tmp.replace(out)
    print(json.dumps({'result': result['result'], 'candidate': result['candidate'],
                      'detector_nodes': result['detector_nodes'],
                      'topics_verified': len(result['topics']), 'behavior_enabled': False}))


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        print(f'candidate runtime verification failed: {type(exc).__name__}: {exc}', file=sys.stderr)
        raise SystemExit(2)
