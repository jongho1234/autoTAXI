"""Explicit render/sensor profiles. No vehicle control or safety thresholds."""
import argparse
import copy
import json
import os
from pathlib import Path

MODES = ('gui', 'no-rendering', 'offscreen')


def render_mode():
    mode = os.environ.get('CARLA_RENDER_MODE', 'gui')
    if mode not in MODES:
        raise ValueError('CARLA_RENDER_MODE must be gui, no-rendering or offscreen')
    return mode


def camera_required():
    return render_mode() != 'no-rendering'


def sensor_mapping(source, mode, *, ego_model='', calibration=None):
    if mode not in MODES:
        raise ValueError('invalid rendering profile')
    result = copy.deepcopy(source)
    if ego_model == 'vehicle.ford.crown':
        # The loader spawns ray_cast at the calibration entry itself. That is
        # the mounting frame, not the VLP housing's offset scan frame in URDF.
        # Label the actual measurement origin; do not shift points or invent
        # an extrinsic correction from a particular road/height measurement.
        mounts = (calibration or {}).get('sensor_kit_base_link', {})
        for name in result['enabled_sensors']:
            sensor = result['sensor_mappings'][name]
            if sensor['carla_type'] != 'sensor.lidar.ray_cast':
                continue
            if name not in mounts:
                raise ValueError('Crown raycast mounting frame missing from active calibration')
            frame = sensor.get('ros_config', {}).get('frame_id')
            if frame != name:
                if not name.endswith('_base_link') or frame != name.removesuffix('_base_link'):
                    raise ValueError('Unconfirmed Crown raycast frame relationship')
                sensor['ros_config']['frame_id'] = name
    if mode == 'no-rendering':
        removed = {k for k, v in result['sensor_mappings'].items()
                   if v['carla_type'].startswith('sensor.camera.')}
        result['enabled_sensors'] = [k for k in result['enabled_sensors'] if k not in removed]
        for name in removed:
            del result['sensor_mappings'][name]
        types = {result['sensor_mappings'][k]['carla_type'] for k in result['enabled_sensors']}
        if types != {'sensor.lidar.ray_cast', 'sensor.other.imu', 'sensor.other.gnss'}:
            raise ValueError('unreviewed no-rendering sensor set')
    return result


if __name__ == '__main__':
    import yaml
    parser = argparse.ArgumentParser()
    parser.add_argument('source')
    parser.add_argument('output')
    parser.add_argument('--ego-model', default='')
    parser.add_argument('--calibration-file')
    args = parser.parse_args()
    mode = render_mode()
    source = yaml.safe_load(Path(args.source).read_text())
    calibration = yaml.safe_load(Path(args.calibration_file).read_text()) if args.calibration_file else None
    result = sensor_mapping(source, mode, ego_model=args.ego_model, calibration=calibration)
    Path(args.output).write_text(yaml.safe_dump(result, sort_keys=False))
    print(json.dumps({'render_mode': mode, 'camera_required': camera_required(),
                      'enabled_sensors': result['enabled_sensors'],
                      'source': args.source, 'output': args.output,
                      'lidar_frames': {k:v.get('ros_config',{}).get('frame_id')
                          for k,v in result['sensor_mappings'].items()
                          if v['carla_type']=='sensor.lidar.ray_cast'}}))
