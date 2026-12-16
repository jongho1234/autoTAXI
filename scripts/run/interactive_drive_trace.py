#!/usr/bin/env python3
"""Passive, time-aligned recorder for one persistent GUI Drive attempt.

This process only subscribes to ROS topics and reads CARLA/coordinator state.
It never sends a route, mode, control, tick, or vehicle command.
"""
import argparse
import json
import math
import re
import signal
import time
from pathlib import Path


def _open_ndt_capture(uri, topic_types):
    """Optional raw evidence from this observer, not another ROS node."""
    import rosbag2_py
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for index, (topic, type_name) in enumerate(topic_types.items()):
        writer.create_topic(rosbag2_py.TopicMetadata(id=index, name=topic,
            type=type_name, serialization_format='cdr'))
    return writer


def _stamp(value):
    return float(value.sec) + float(value.nanosec) * 1e-9


def _vector3_values(value):
    """Read either a geometry Vector3/Point or a fixed three-value sequence."""
    if value is None:
        return None
    if all(hasattr(value, axis) for axis in ('x', 'y', 'z')):
        values = (value.x, value.y, value.z)
    else:
        try:
            values = tuple(value)
        except TypeError:
            return None
        if len(values) != 3:
            return None
    try:
        result = [float(component) for component in values]
    except (TypeError, ValueError, OverflowError):
        return None
    return result if all(math.isfinite(component) for component in result) else None


def _control(msg):
    if msg is None:
        return None
    return {
        'stamp': _stamp(msg.stamp),
        'target_speed_mps': msg.longitudinal.velocity,
        'target_acceleration_mps2': msg.longitudinal.acceleration,
        'steering_tire_angle_rad': msg.lateral.steering_tire_angle,
    }


def _yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _trajectory_profile(msg, ego_position=None):
    """Return the full read-only velocity profile, indexed by arc distance."""
    if msg is None or not msg.points:
        return None
    rows = []
    distance = 0.0
    previous = None
    nearest_index = None
    nearest_distance = math.inf
    for index, point in enumerate(msg.points):
        pose = point.pose
        position = pose.position
        if previous is not None:
            distance += math.hypot(position.x - previous[0],
                                   position.y - previous[1])
        previous = (position.x, position.y)
        if ego_position is not None:
            candidate_distance = math.hypot(position.x - ego_position[0],
                                            position.y - ego_position[1])
            if candidate_distance < nearest_distance:
                nearest_distance = candidate_distance
                nearest_index = index
        rows.append([index, round(distance, 3), round(position.x, 3),
                     round(position.y, 3),
                     round(_yaw_from_quaternion(pose.orientation), 5),
                     round(point.longitudinal_velocity_mps, 4),
                     round(point.acceleration_mps2, 4)])
    first_stop_index = None
    if nearest_index is not None:
        first_stop_index = next((index for index in range(nearest_index, len(rows))
                                 if rows[index][5] <= 0.05), None)
    first_stop_s = (rows[first_stop_index][1]
                    if first_stop_index is not None else None)
    nearest_s = rows[nearest_index][1] if nearest_index is not None else None
    return {'stamp': _stamp(msg.header.stamp), 'frame_id': msg.header.frame_id,
            'point_fields': ['index', 's_from_start_m', 'x', 'y', 'yaw_rad',
                             'velocity_mps', 'acceleration_mps2'],
            'points': rows, 'nearest_index': nearest_index,
            'nearest_distance_m': (round(nearest_distance, 3)
                                   if nearest_index is not None else None),
            'first_stop_index': first_stop_index,
            'first_stop_s_from_start_m': first_stop_s,
            'first_stop_distance_from_ego_m': (
                round(first_stop_s - nearest_s, 3)
                if first_stop_s is not None and nearest_s is not None else None)}


def _path_with_lane_id_profile(msg):
    """Preserve BPP path geometry and its Lanelet labels at the trace timestamp."""
    if msg is None or not msg.points:
        return None
    rows = []
    distance = 0.0
    previous = None
    for index, item in enumerate(msg.points):
        point = item.point
        pose = point.pose
        x, y = pose.position.x, pose.position.y
        if previous is not None:
            distance += math.hypot(x - previous[0], y - previous[1])
        previous = (x, y)
        rows.append([index, round(distance, 3), round(x, 3), round(y, 3),
                     round(_yaw_from_quaternion(pose.orientation), 5),
                     round(point.longitudinal_velocity_mps, 4),
                     [int(lane_id) for lane_id in item.lane_ids]])
    return {'stamp': _stamp(msg.header.stamp), 'frame_id': msg.header.frame_id,
            'point_fields': ['index', 's_from_start_m', 'x', 'y', 'yaw_rad',
                             'velocity_mps', 'lanelet_ids'],
            'points': rows}


def _candidate_path_profile(msg):
    """Capture a candidate Path separately from BPP's selected output."""
    if msg is None or not msg.points:
        return None
    rows = []
    distance = 0.0
    previous = None
    for index, item in enumerate(msg.points):
        pose = item.pose
        x, y = pose.position.x, pose.position.y
        if previous is not None:
            distance += math.hypot(x - previous[0], y - previous[1])
        previous = (x, y)
        rows.append([index, round(distance, 3), round(x, 3), round(y, 3),
                     round(_yaw_from_quaternion(pose.orientation), 5),
                     round(item.longitudinal_velocity_mps, 4)])
    return {'stamp': _stamp(msg.header.stamp), 'frame_id': msg.header.frame_id,
            'point_fields': ['index', 's_from_start_m', 'x', 'y', 'yaw_rad',
                             'velocity_mps'], 'points': rows}


def _pointcloud_summary(msg):
    """Record sensor/segmentation availability without copying point payloads."""
    if msg is None:
        return None
    return {'stamp': _stamp(msg.header.stamp), 'frame_id': msg.header.frame_id,
            'width': int(msg.width), 'height': int(msg.height),
            'point_count': int(msg.width) * int(msg.height),
            'fields': [{'name': field.name, 'offset': int(field.offset),
                        'datatype': int(field.datatype), 'count': int(field.count)}
                       for field in msg.fields]}


def _header_summary(msg):
    return {'stamp': _stamp(msg.header.stamp), 'frame_id': msg.header.frame_id}


def _object_array_summary(msg, *, frame_geometry=False):
    """Keep timestamped classification/track geometry, not whole ROS messages."""
    if msg is None:
        return None
    rows = []
    for frame_index, wrapped in enumerate(msg.objects):
        obj = getattr(wrapped, 'object', wrapped)
        kinematics = getattr(obj, 'kinematics', None)
        pose = None
        twist = None
        if kinematics is not None:
            for field in ('initial_pose_with_covariance', 'pose_with_covariance'):
                if hasattr(kinematics, field):
                    value = getattr(kinematics, field)
                    pose = getattr(value, 'pose', value)
                    break
            if pose is None:
                pose = getattr(kinematics, 'pose', None)
            for field in ('initial_twist_with_covariance', 'twist_with_covariance'):
                if hasattr(kinematics, field):
                    value = getattr(kinematics, field)
                    twist = getattr(value, 'twist', value)
                    break
            if twist is None:
                twist = getattr(kinematics, 'twist', None)
        position = getattr(pose, 'position', None)
        linear = getattr(twist, 'linear', None)
        shape = getattr(obj, 'shape', None)
        dimensions = getattr(shape, 'dimensions', None)
        classes = [{'label': int(item.label),
                    'probability': float(item.probability)}
                   for item in getattr(obj, 'classification', [])]
        ident = getattr(obj, 'object_id', getattr(obj, 'id', None))
        uuid = getattr(ident, 'uuid', None)
        row = {
            'track_id': bytes(uuid).hex() if uuid is not None else None,
            'classification': classes,
            'existence_probability': float(getattr(obj, 'existence_probability', 0.0)),
            'position': _vector3_values(position),
            'linear_velocity': _vector3_values(linear),
            'dimensions': _vector3_values(dimensions),
        }
        if frame_geometry:
            orientation = getattr(pose, 'orientation', None)
            row.update(
                frame_index=frame_index,
                yaw_rad=_yaw_from_quaternion(orientation) if orientation is not None else None,
                orientation_availability=getattr(kinematics, 'orientation_availability', None),
                shape_type=getattr(shape, 'type', None),
            )
        rows.append(row)
    return {**_header_summary(msg), 'count': len(rows), 'objects': rows}


def _lane_change_debug_summary(msg):
    if msg is None:
        return None
    rows = []
    for marker in msg.markers:
        if marker.action != marker.ADD:
            continue
        # Keep candidate geometry and module state, not unrelated RViz markers.
        if ('lane_change_valid_paths' not in marker.ns and
                marker.ns != 'execution_info' and not marker.text.strip()):
            continue
        points = [[round(point.x, 3), round(point.y, 3)]
                  for point in marker.points]
        rows.append({'ns': marker.ns, 'id': marker.id, 'text': marker.text,
                     'pose': [marker.pose.position.x, marker.pose.position.y],
                     'points': points})
    return rows


def _carla_bounding_box(actor):
    """Capture actor-local box geometry for later body-to-body clearance checks."""
    box = actor.bounding_box
    return {
        'center_offset': [box.location.x, box.location.y, box.location.z],
        'rotation_deg': [box.rotation.pitch, box.rotation.yaw, box.rotation.roll],
        'extent': [box.extent.x, box.extent.y, box.extent.z],
    }


def _marker_summary(msg):
    return [{
        'ns': m.ns, 'id': m.id, 'action': m.action, 'type': m.type,
        'text': m.text,
        'position': [m.pose.position.x, m.pose.position.y, m.pose.position.z],
    } for m in msg.markers if m.action == m.ADD]


def _bpp_log_event(msg):
    """Keep BPP/lane-change ROS log records, including their source location."""
    name = str(getattr(msg, 'name', ''))
    message = str(getattr(msg, 'msg', ''))
    source = (name + ' ' + message).lower()
    if not any(token in source for token in (
            'behavior_path_planner', 'lane_change', 'lane change')):
        return None
    stamp = getattr(msg, 'stamp', None)
    return {
        'log_time_unix': _stamp(stamp) if stamp is not None else None,
        'level': int(getattr(msg, 'level', 0)),
        'name': name,
        'message': message,
        'file': str(getattr(msg, 'file', '')),
        'function': str(getattr(msg, 'function', '')),
        'line': int(getattr(msg, 'line', 0)),
    }


def _parse_bpp_console_line(line, byte_offset=None):
    """Parse the targeted C++ logger output written by the component process."""
    match = re.match(
        r'^\[(DEBUG|INFO|WARN|ERROR|FATAL)\]\s+\[([0-9.]+)\]\s+'
        r'\[([^\]]+)\]:\s?(.*)$', line.strip())
    if not match:
        return None
    level, stamp, name, message = match.groups()
    if name not in ('lane_change.NORMAL', 'lane_change.utils') and not name.startswith(
            ('lane_change.NORMAL.', 'lane_change.utils.')):
        return None
    try:
        ros_stamp = float(stamp)
    except ValueError:
        ros_stamp = None
    return {'source': 'autoware_component_stdout', 'log_time_unix': ros_stamp,
            'level': level, 'name': name, 'message': message,
            'byte_offset': byte_offset}


def _read_bpp_console_events(path, state):
    """Read only newly appended, complete BPP logger lines since last poll."""
    try:
        stat = path.stat()
    except OSError:
        return []
    if state.get('inode') != stat.st_ino or stat.st_size < state.get('offset', 0):
        state.update(inode=stat.st_ino, offset=0, pending=b'')
    try:
        with path.open('rb') as stream:
            read_offset = state.get('offset', 0)
            stream.seek(read_offset)
            data = stream.read()
            state['offset'] = stream.tell()
    except OSError:
        return []
    pending = state.get('pending', b'')
    line_offset = state.get('pending_offset', read_offset) if pending else read_offset
    lines = (pending + data).splitlines(keepends=True)
    if lines and not lines[-1].endswith((b'\n', b'\r')):
        state['pending'] = lines.pop()
        state['pending_offset'] = line_offset
    else:
        state['pending'] = b''
        state['pending_offset'] = state['offset']
    events = []
    for line in lines:
        event = _parse_bpp_console_line(line.decode('utf-8', errors='replace'), line_offset)
        if event is not None:
            events.append(event)
        line_offset += len(line)
    return events


def _signal_summary(msg):
    if msg is None:
        return None
    return {
        'stamp': _stamp(msg.stamp),
        'groups': [[group.traffic_light_group_id,
                    [[e.color, e.shape, e.status] for e in group.elements]]
                   for group in msg.traffic_light_groups],
    }


def _factor_summary(msg):
    if msg is None:
        return None
    data = _message_dict(msg)
    rows = []
    for factor in data.get('factors', []):
        row = {key: factor[key] for key in
               ('module', 'behavior', 'detail', 'distance', 'status',
                'is_driving_forward') if key in factor}
        if 'control_points' in factor:
            row['control_points'] = [({key: point[key] for key in
                ('pose', 'velocity', 'distance') if key in point}
                if isinstance(point, dict) else point)
                for point in factor['control_points']]
        if 'safety_factors' in factor:
            row['safety_factors'] = [({key: item[key] for key in
                ('behavior', 'detail', 'distance', 'pose') if key in item}
                if isinstance(item, dict) else item)
                for item in factor['safety_factors']]
        rows.append(row)
    return {'stamp': _stamp(msg.header.stamp), 'factors': rows}


def _diagnostics_summary(msg, include_names=()):
    if msg is None:
        return None
    data = _message_dict(msg)
    rows = []
    relevant = re.compile(r'lane.?change|behavior.path|planning.validator|trajectory|mrm|vehicle.cmd|controller', re.I)
    for status in data.get('status', []):
        name = str(status.get('name', ''))
        message = str(status.get('message', ''))
        level, raw_level = _diagnostic_level(status.get('level', 0))
        if level is None or level != 0 or name in include_names or relevant.search(name + ' ' + message):
            row = {'name': name, 'level': level, 'message': message,
                   'hardware_id': status.get('hardware_id', ''),
                   'values': status.get('values', [])}
            if raw_level is not None:
                row['level_raw'] = raw_level
            rows.append(row)
    header = data.get('header', {})
    stamp = header.get('stamp', {})
    return {'stamp': float(stamp.get('sec', 0)) +
            float(stamp.get('nanosec', 0)) * 1e-9, 'status': rows}


def _diagnostic_level(value):
    """Normalize ROS uint8 levels, including rosidl's NUL-char conversion.

    Some ROS message-to-dict versions represent uint8 zero as ``'\\x00'``
    instead of integer 0. Keep unusual source values in the trace rather than
    allowing a diagnostics sample to terminate the passive recorder.
    """
    if isinstance(value, bool):
        return int(value), None
    if isinstance(value, int):
        return value, None
    if isinstance(value, bytes):
        if len(value) == 1 and value[0] <= 3:
            return value[0], repr(value)
        try:
            value = value.decode('ascii')
        except UnicodeDecodeError:
            return None, repr(value)
    if isinstance(value, str):
        if value and all(character == '\x00' for character in value):
            return 0, repr(value)
        try:
            return int(value.strip(), 10), None
        except (TypeError, ValueError):
            if len(value) == 1 and ord(value) <= 3:
                return ord(value), repr(value)
    return None, repr(value)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', required=True)
    p.add_argument('--events', required=True,
                   help='append-only host GUI lifecycle event file')
    p.add_argument('--coordinator-dir', default='/interactive_logs')
    p.add_argument('--duration', type=float, default=360.0)
    p.add_argument('--hz', type=float, default=5.0)
    p.add_argument('--ndt-capture', action='store_true',
                   help='save NDT input, initial estimates, TF and clock as a raw rosbag')
    p.add_argument('--carla-host', default='127.0.0.1')
    p.add_argument('--carla-port', type=int, default=2000)
    p.add_argument('--autoware-log', default='/tmp/interactive-persistent-autoware.log',
                   help='append-only launch output containing lane_change.NORMAL DEBUG')
    a = p.parse_args()
    if not (0 < a.hz <= 20 and 1 <= a.duration <= 900):
        p.error('hz must be <=20 and duration must be 1..900 seconds')

    import carla
    import rclpy
    from rclpy.qos import (QoSProfile, DurabilityPolicy,
                           qos_profile_sensor_data)
    from rosgraph_msgs.msg import Clock
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
    from autoware_adapi_v1_msgs.msg import (
        DynamicObjectArray, OperationModeState, RouteState, VelocityFactorArray)
    from autoware_perception_msgs.msg import DetectedObjects, TrackedObjects, PredictedObjects
    from sensor_msgs.msg import PointCloud2
    from autoware_perception_msgs.msg import TrafficLightGroupArray
    from autoware_planning_msgs.msg import Trajectory, PoseWithUuidStamped
    from autoware_control_msgs.msg import Control
    from tier4_system_msgs.msg import EmergencyHoldingState, MrmBehaviorStatus, OperationModeAvailability
    from tier4_vehicle_msgs.msg import VehicleEmergencyStamped
    from tier4_control_msgs.msg import IsPaused, IsStopped, IsStartRequested
    from autoware_vehicle_cmd_gate.msg import IsFilterActivated
    from tier4_rtc_msgs.msg import CooperateStatusArray, AutoModeStatus
    from autoware_planning_validator.msg import PlanningValidatorStatus
    from diagnostic_msgs.msg import DiagnosticArray
    from rcl_interfaces.msg import Log as RosLog
    from autoware_internal_planning_msgs.msg import PlanningFactorArray
    from autoware_internal_planning_msgs.msg import PathWithLaneId
    # Keep the pathlib.Path name used for output files below. Importing the
    # ROS message as Path here shadows that file-path constructor throughout
    # main(), causing the recorder to exit before creating its trace file.
    from autoware_planning_msgs.msg import Path as AutowarePath
    from autoware_planning_msgs.msg import LaneletRoute
    from autoware_internal_debug_msgs.msg import StringStamped
    from visualization_msgs.msg import MarkerArray
    from autoware_operation_mode_transition_manager.msg import OperationModeTransitionManagerDebug

    rclpy.init()
    node = rclpy.create_node('interactive_drive_readonly_trace')
    # The standalone observer stays on wall/monotonic time even when the
    # vehicle's simulated clock pauses.
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    # BPP publishes AutoModeStatus with volatile durability. A transient-local
    # reader is incompatible with that publisher and silently misses updates.
    volatile = QoSProfile(depth=1)
    latest = {}
    subscriptions = []
    bpp_log_events = []
    diagnostic_events = []
    input_frame_events = []
    diagnostic_previous = {}
    signal_previous = {}
    capture_writer = None
    capture_topics = {}

    def subscribe(key, topic, msg_type, qos=qos_profile_sensor_data, *, frame_kind=None):
        def receive(msg):
            received_wall, received_monotonic = time.time(), time.monotonic()
            latest[key] = {'message': msg, 'received_wall': received_wall,
                           'received_monotonic': received_monotonic}
            if frame_kind is not None:
                # Preserve each observed frame, including empty arrays between periodic samples.
                observed_clock = latest.get('clock')
                summary = (_object_array_summary(msg, frame_geometry=True)
                           if frame_kind == 'perception_frame' else _header_summary(msg))
                input_frame_events.append({
                    'kind': frame_kind, 'topic': topic, **summary,
                    'received_wall': received_wall, 'received_monotonic': received_monotonic,
                    'ros_clock_at_receipt_s': (_stamp(observed_clock['message'].clock)
                                               if observed_clock is not None else None),
                })
            if capture_writer is not None and topic in capture_topics:
                from rclpy.serialization import serialize_message
                clock = latest.get('clock')
                if clock is not None:
                    capture_writer.write(topic, serialize_message(msg),
                        int(_stamp(clock['message'].clock)*1e9))
            if key == 'diagnostics':
                # Multiple nodes publish separate arrays on /diagnostics.
                # A 5 Hz latest-array sample can lose the first fault when an
                # unrelated OK publisher overwrites it before the next sample.
                summary = _diagnostics_summary(msg, diagnostic_previous)
                for status in summary['status']:
                    name = status['name']
                    previous = diagnostic_previous.get(name)
                    if status['level'] != 0 or (previous and previous['level'] != 0):
                        if status != previous:
                            diagnostic_events.append({'kind': 'diagnostic_transition',
                                'stamp': summary['stamp'], 'status': status,
                                'previous': previous, 'received_wall': time.time()})
                    diagnostic_previous[name] = status
            if key in ('operation_availability', 'mrm_status', 'mrm_state'):
                value = msg.autonomous if key == 'operation_availability' else msg.state
                if key not in signal_previous or signal_previous[key] != value:
                    diagnostic_events.append({'kind': key + '_transition',
                        'topic': topic,
                        'message': _message_dict(msg),
                        'previous': signal_previous.get(key), 'received_wall': time.time()})
                signal_previous[key] = value
        subscriptions.append(node.create_subscription(msg_type, topic, receive, qos))

    subscribe('clock', '/clock', Clock)
    subscribe('odom', '/localization/kinematic_state', Odometry)
    subscribe('lidar_top_before_sync', '/sensing/lidar/top/pointcloud_before_sync',
              PointCloud2)
    subscribe('lidar_concatenated', '/sensing/lidar/concatenated/pointcloud',
              PointCloud2)
    subscribe('obstacle_segmentation_cloud',
              '/perception/obstacle_segmentation/single_frame/pointcloud', PointCloud2)
    subscribe('cluster_detected_objects',
              '/perception/object_recognition/detection/clustering/objects', DetectedObjects)
    subscribe('centerpoint_detected_objects',
              '/perception/object_recognition/detection/centerpoint/objects', DetectedObjects,
              frame_kind='perception_frame')
    subscribe('tracked_objects', '/perception/object_recognition/tracking/objects', TrackedObjects,
              frame_kind='perception_frame')
    subscribe('predicted_objects', '/perception/object_recognition/objects', PredictedObjects,
              frame_kind='perception_frame')
    subscribe('adapi_objects', '/api/perception/objects', DynamicObjectArray)
    subscribe('ekf_pose_input', '/localization/pose_estimator/pose_with_covariance',
              PoseWithCovarianceStamped, frame_kind='ekf_input_frame')
    subscribe('ekf_twist_input', '/localization/twist_estimator/twist_with_covariance',
              TwistWithCovarianceStamped, frame_kind='ekf_input_frame')
    subscribe('trajectory', '/planning/trajectory', Trajectory)
    # The installed planning launch feeds these stages into the final validator.
    planning_stage_topics = {
        'path_optimizer': '/planning/scenario_planning/lane_driving/motion_planning/path_optimizer/trajectory',
        'motion_velocity_planner': '/planning/scenario_planning/lane_driving/trajectory',
        'scenario_selector': '/planning/scenario_planning/scenario_selector/trajectory',
        'velocity_smoother': '/planning/scenario_planning/velocity_smoother/trajectory',
    }
    for key, topic in planning_stage_topics.items():
        subscribe(key, topic, Trajectory)
    subscribe('behavior_path',
              '/planning/scenario_planning/lane_driving/behavior_planning/path_with_lane_id',
              PathWithLaneId)
    # A missing shoulder path must be distinguishable from a generated path
    # rejected later. Keep the Native Goal Planner's candidate, state markers,
    # and selected modified goal beside the existing BPP path/route trace.
    subscribe('goal_planner_candidate', '/planning/path_candidate/goal_planner',
              AutowarePath)
    subscribe('goal_planner_info',
              '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/info/goal_planner',
              MarkerArray)
    subscribe('goal_planner_debug',
              '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/debug/goal_planner',
              MarkerArray)
    subscribe('goal_planner_modified_goal',
              '/planning/scenario_planning/modified_goal',
              PoseWithUuidStamped)
    subscribe('lane_change_candidate', '/planning/path_candidate/lane_change', AutowarePath)
    subscribe('lane_change_left_candidate',
              '/planning/path_candidate/lane_change_left', AutowarePath)
    subscribe('lane_change_right_candidate',
              '/planning/path_candidate/lane_change_right', AutowarePath)
    subscribe('bpp_internal_state',
              '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/debug/internal_state',
              StringStamped)
    subscribe('lane_change_right_debug',
              '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/debug/lane_change_right',
              MarkerArray)
    subscribe('lane_change_left_debug',
              '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/debug/lane_change_left',
              MarkerArray)
    subscribe('rtc_lane_change_left',
              '/planning/cooperate_status/lane_change_left', CooperateStatusArray)
    subscribe('rtc_lane_change_right',
              '/planning/cooperate_status/lane_change_right', CooperateStatusArray)
    subscribe('rtc_static_avoidance_left',
              '/planning/cooperate_status/static_obstacle_avoidance_left', CooperateStatusArray)
    subscribe('rtc_static_avoidance_right',
              '/planning/cooperate_status/static_obstacle_avoidance_right', CooperateStatusArray)
    subscribe('static_avoidance_candidate',
              '/planning/path_candidate/static_obstacle_avoidance', AutowarePath)
    subscribe('auto_mode_lane_change_left',
              '/planning/auto_mode_status/lane_change_left', AutoModeStatus, volatile)
    subscribe('auto_mode_lane_change_right',
              '/planning/auto_mode_status/lane_change_right', AutoModeStatus, volatile)
    subscribe('lane_change_right_info',
              '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/info/lane_change_right',
              MarkerArray)
    subscribe('lane_change_left_info',
              '/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/info/lane_change_left',
              MarkerArray)
    subscribe('route', '/planning/mission_planning/route', LaneletRoute, latched)
    subscribe('controller_reference',
              '/control/trajectory_follower/controller_node_exe/debug/resampled_reference_trajectory',
              Trajectory)
    subscribe('longitudinal_diagnostic',
              '/control/trajectory_follower/longitudinal/diagnostic',
              __import__('autoware_internal_debug_msgs.msg',
                         fromlist=['Float32MultiArrayStamped']).Float32MultiArrayStamped)
    subscribe('longitudinal_slope',
              '/control/trajectory_follower/longitudinal/slope_angle',
              __import__('autoware_internal_debug_msgs.msg',
                         fromlist=['Float32MultiArrayStamped']).Float32MultiArrayStamped)
    subscribe('controller_debug_markers',
              '/control/trajectory_follower/controller_node_exe/output/debug_marker',
              MarkerArray)
    subscribe('mode', '/api/operation_mode/state', OperationModeState, latched)
    subscribe('mode_debug', '/control/autoware_operation_mode_transition_manager/debug_info',
              OperationModeTransitionManagerDebug)
    subscribe('route_state', '/api/routing/state', RouteState, latched)
    subscribe('traffic_signals', '/perception/traffic_light_recognition/traffic_signals',
              TrafficLightGroupArray)
    subscribe('traffic_light_factor', '/planning/planning_factors/traffic_light',
              PlanningFactorArray)
    subscribe('stop_line_factor', '/planning/planning_factors/stop_line', PlanningFactorArray)
    subscribe('velocity_factors', '/api/planning/velocity_factors', VelocityFactorArray)
    subscribe('follower_control', '/control/trajectory_follower/control_cmd', Control)
    # vehicle_cmd_gate publishes the final Autoware command on this topic.
    subscribe('gate_output', '/control/command/control_cmd', Control)
    subscribe('actuation_output', '/control/command/actuation_cmd',
              __import__('tier4_vehicle_msgs.msg', fromlist=['ActuationCommandStamped']).ActuationCommandStamped)
    subscribe('emergency_holding', '/system/emergency_holding', EmergencyHoldingState)
    subscribe('emergency_cmd', '/control/command/emergency_cmd', VehicleEmergencyStamped)
    subscribe('emergency_control', '/system/emergency/control_cmd', Control)
    subscribe('gate_paused', '/control/vehicle_cmd_gate/is_paused', IsPaused, latched)
    subscribe('gate_stopped', '/control/vehicle_cmd_gate/is_stopped', IsStopped, latched)
    subscribe('gate_start_requested', '/control/vehicle_cmd_gate/is_start_requested', IsStartRequested, latched)
    subscribe('gate_filter', '/control/vehicle_cmd_gate/is_filter_activated', IsFilterActivated, latched)
    subscribe('mrm_status', '/system/mrm/emergency_stop/status', MrmBehaviorStatus)
    subscribe('mrm_state', '/api/fail_safe/mrm_state',
              __import__('autoware_adapi_v1_msgs.msg', fromlist=['MrmState']).MrmState, latched)
    subscribe('planning_validator_status',
              '/planning/planning_validator/validation_status', PlanningValidatorStatus)
    subscribe('planning_validator_processing_time',
              '/planning/planning_validator/debug/processing_time_ms',
              __import__('autoware_internal_debug_msgs.msg',
                         fromlist=['Float64Stamped']).Float64Stamped)
    subscribe('diagnostics', '/diagnostics', DiagnosticArray)
    subscribe('operation_availability', '/system/operation_mode/availability',
              OperationModeAvailability)
    # The candidate/debug topics describe published planner state. Capture
    # ROSout when available; Autoware Universe 0.52.0's lane_change.NORMAL
    # and lane_change.utils loggers write RCLCPP_DEBUG to component stdout
    # instead, so the launch log is tailed separately below.
    def receive_rosout(msg):
        event = _bpp_log_event(msg)
        if event is not None:
            bpp_log_events.append(event)
            if len(bpp_log_events) > 2000:
                del bpp_log_events[:-1000]
    subscriptions.append(node.create_subscription(
        RosLog, '/rosout', receive_rosout, QoSProfile(depth=1000)))
    marker_topics = [
        '/planning/scenario_planning/lane_driving/behavior_planning/behavior_velocity_planner/virtual_wall/traffic_light',
        '/planning/scenario_planning/lane_driving/behavior_planning/behavior_velocity_planner/virtual_wall/stop_line',
        '/planning/planning_validator/virtual_wall',
        '/control/vehicle_cmd_gate/is_filter_activated/marker',
    ]
    for i, topic in enumerate(marker_topics):
        subscribe('wall_' + str(i), topic, MarkerArray)

    client = carla.Client(a.carla_host, a.carla_port)
    client.set_timeout(3.0)
    world = client.get_world()  # read-only RPC; do not tick
    stop = {'requested': False}
    signal.signal(signal.SIGTERM, lambda *_: stop.update(requested=True))
    signal.signal(signal.SIGINT, lambda *_: stop.update(requested=True))
    out = Path(a.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    if a.ndt_capture:
        from rosidl_runtime_py.utilities import get_message
        known = dict(node.get_topic_names_and_types())
        capture_topics = {
            '/clock': 'rosgraph_msgs/msg/Clock',
            '/diagnostics': 'diagnostic_msgs/msg/DiagnosticArray',
            '/localization/kinematic_state': 'nav_msgs/msg/Odometry',
            '/localization/util/downsample/pointcloud': 'sensor_msgs/msg/PointCloud2',
            '/localization/pose_twist_fusion_filter/biased_pose_with_covariance':
                'geometry_msgs/msg/PoseWithCovarianceStamped',
            '/tf': 'tf2_msgs/msg/TFMessage', '/tf_static': 'tf2_msgs/msg/TFMessage',
        }
        for topic, types in known.items():
            if (topic.startswith('/localization/pose_estimator/') and len(types) == 1
                    and not types[0].startswith('visualization_msgs/')):
                capture_topics[topic] = types[0]
        capture_writer = _open_ndt_capture(str(out) + '.ndt-bag', capture_topics)
        already_subscribed = {'/clock', '/diagnostics', '/localization/kinematic_state'}
        for topic, type_name in capture_topics.items():
            if topic not in already_subscribed:
                subscribe('ndt_capture:' + topic, topic, get_message(type_name),
                          latched if topic == '/tf_static' else qos_profile_sensor_data)
        Path(str(out) + '.ndt-topics.json').write_text(json.dumps(
            {'selected': capture_topics, 'discovered': known}, indent=2))
    event_path = Path(a.events)
    event_offset = 0
    autoware_log_path = Path(a.autoware_log)
    try:
        autoware_log_stat = autoware_log_path.stat()
        console_log_state = {'inode': autoware_log_stat.st_ino,
                             'offset': autoware_log_stat.st_size, 'pending': b''}
    except OSError:
        console_log_state = {'inode': None, 'offset': 0, 'pending': b''}
    coordinator_path = Path(a.coordinator_dir) / 'mode-coordinator.json'
    previous_coordinator = None
    previous_mode = None
    auto_observed = False
    first_stationary_in_auto_recorded = False
    first_motion_recorded = False
    stop_after_motion_recorded = False
    sensor_frames_recorded = False
    started = time.monotonic()
    next_sample = started
    sample_period = 1.0 / a.hz
    with out.open('a', buffering=1) as stream:
        def write(row):
            row.setdefault('wall_time_unix', time.time())
            row.setdefault('monotonic', time.monotonic())
            stream.write(json.dumps(row, separators=(',', ':'), default=str) + '\n')

        goal_planner_topic_discovery = [
            {'topic': topic, 'types': types}
            for topic, types in node.get_topic_names_and_types()
            if 'goal_planner' in topic]
        write({'kind': 'trace_started', 'duration_s': a.duration, 'sample_hz': a.hz,
               'carla_map': world.get_map().name,
               'autoware_log': str(autoware_log_path),
               'autoware_log_start_offset': console_log_state['offset'],
               'goal_planner_topic_discovery': goal_planner_topic_discovery})
        while not stop['requested'] and time.monotonic() - started < a.duration:
            rclpy.spin_once(node, timeout_sec=min(.02, sample_period))
            now_mono, now_wall = time.monotonic(), time.time()
            for frame in input_frame_events:
                write(frame)
            input_frame_events.clear()
            while diagnostic_events:
                write(diagnostic_events.pop(0))
            while bpp_log_events:
                write({'kind': 'bpp_log_event', **bpp_log_events.pop(0),
                       'observed_wall': now_wall})
            for event in _read_bpp_console_events(autoware_log_path, console_log_state):
                clock_record = latest.get('clock')
                sim_time = (_stamp(clock_record['message'].clock)
                            if clock_record is not None else None)
                write({'kind': 'bpp_log_event', **event,
                       'observed_wall': now_wall,
                       'ros_clock_at_observation_s': sim_time})
            if now_mono < next_sample:
                continue
            next_sample += sample_period
            try:
                with event_path.open() as events:
                    events.seek(event_offset)
                    for line in events:
                        try:
                            item = json.loads(line)
                            write({'kind': 'gui_event', **item})
                        except (ValueError, TypeError):
                            write({'kind': 'event_parse_error', 'line': line[:300]})
                    event_offset = events.tell()
            except OSError:
                pass
            try:
                coordinator = json.loads(coordinator_path.read_text())
            except (OSError, ValueError):
                coordinator = None
            try:
                coordinator_mtime = coordinator_path.stat().st_mtime
            except OSError:
                coordinator_mtime = None
            if coordinator is not None:
                signature = (coordinator.get('epoch'), coordinator.get('state'),
                             coordinator.get('confirmed'), coordinator.get('final_stop'),
                             tuple(sorted(coordinator.get('pending', {}))))
                if signature != previous_coordinator:
                    write({'kind': 'coordinator_transition', 'state': coordinator,
                           'file_mtime_wall': coordinator_mtime,
                           'observed_wall': now_wall})
                    previous_coordinator = signature

            mode_record = latest.get('mode')
            if mode_record:
                mode = mode_record['message']
                signature = (mode.mode, mode.is_in_transition,
                             mode.is_autoware_control_enabled)
                if signature != previous_mode:
                    write({'kind': 'operation_mode_transition', 'mode': mode.mode,
                           'in_transition': mode.is_in_transition,
                           'autoware_control_enabled': mode.is_autoware_control_enabled,
                           'received_wall': mode_record['received_wall']})
                    previous_mode = signature
                if mode.mode == OperationModeState.AUTONOMOUS and not mode.is_in_transition:
                    if not auto_observed:
                        write({'kind': 'phase_observation', 'event': 'autonomous_mode_observed',
                               'received_wall': mode_record['received_wall']})
                    auto_observed = True

            snap = world.get_snapshot()
            vehicles = list(world.get_actors().filter('vehicle.*'))
            egos = [actor for actor in vehicles
                    if actor.attributes.get('role_name') == 'ego_vehicle']
            scenario_actors = []
            for actor in vehicles:
                if actor.attributes.get('role_name') != 'interactive_scenario_vehicle':
                    continue
                transform, velocity = actor.get_transform(), actor.get_velocity()
                scenario_actors.append({
                    'actor_id': actor.id, 'type_id': actor.type_id,
                    'position': [transform.location.x, transform.location.y,
                                 transform.location.z],
                    'yaw_deg': transform.rotation.yaw,
                    'speed_mps': math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2),
                    'bounding_box': _carla_bounding_box(actor),
                    'extent': [actor.bounding_box.extent.x,
                               actor.bounding_box.extent.y,
                               actor.bounding_box.extent.z],
                })
            carla_state = None
            if len(egos) == 1:
                ego = egos[0]
                actor_snapshot = snap.find(ego.id)
                if actor_snapshot is not None:
                    transform, velocity, control = actor_snapshot.get_transform(), actor_snapshot.get_velocity(), ego.get_control()
                    carla_state = {
                        'actor_id': ego.id, 'type_id': ego.type_id,
                        'kinematics_frame': snap.frame, 'kinematics_source': 'WORLD_SNAPSHOT',
                        'position': [transform.location.x, transform.location.y, transform.location.z],
                        'yaw_deg': transform.rotation.yaw,
                        'pitch_deg': transform.rotation.pitch,
                        'roll_deg': transform.rotation.roll,
                        'velocity_mps': [velocity.x, velocity.y, velocity.z],
                        'signed_speed_mps': velocity.dot(transform.get_forward_vector()),
                        'speed_mps': math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2),
                        'bounding_box': _carla_bounding_box(ego),
                        'throttle': control.throttle, 'brake': control.brake,
                        'hand_brake': control.hand_brake, 'gear': control.gear,
                        'reverse': control.reverse,
                    }
                    if a.ndt_capture and not sensor_frames_recorded:
                        attached = []
                        for sensor in world.get_actors().filter('sensor.*'):
                            if sensor.parent is not None and sensor.parent.id == ego.id:
                                sensor_snapshot = snap.find(sensor.id)
                                if sensor_snapshot is not None:
                                    attached.append({'actor_id': sensor.id,
                                        'type': sensor.type_id, 'attributes': sensor.attributes,
                                        'world_matrix_carla': sensor_snapshot.get_transform().get_matrix()})
                        write({'kind': 'carla_sensor_frames', 'frame': snap.frame,
                               'sim_time_s': snap.timestamp.elapsed_seconds,
                               'ego_world_matrix_carla': transform.get_matrix(),
                               'sensors': attached})
                        sensor_frames_recorded = True
            if auto_observed and carla_state is not None:
                speed = carla_state['speed_mps']
                # 0.1 m/s is the existing physical-stop criterion used by the
                # arrival observer; these are labels only and never gates.
                if speed < .1 and not first_stationary_in_auto_recorded:
                    write({'kind': 'phase_observation', 'event': 'stationary_observed_in_auto',
                           'speed_mps': speed, 'carla_frame': snap.frame})
                    first_stationary_in_auto_recorded = True
                if speed >= .1 and not first_motion_recorded:
                    write({'kind': 'phase_observation', 'event': 'first_motion_observed',
                           'speed_mps': speed, 'carla_frame': snap.frame})
                    first_motion_recorded = True
                if first_motion_recorded and speed < .1 and not stop_after_motion_recorded:
                    write({'kind': 'phase_observation', 'event': 'stop_observed_after_motion',
                           'speed_mps': speed, 'carla_frame': snap.frame})
                    stop_after_motion_recorded = True
            odom_rec = latest.get('odom')
            odom = odom_rec['message'] if odom_rec else None
            traj_rec = latest.get('trajectory')
            target = None
            if odom and traj_rec and traj_rec['message'].points:
                pos = odom.pose.pose.position
                nearest_index, nearest = min(
                    enumerate(traj_rec['message'].points), key=lambda item:
                    math.hypot(item[1].pose.position.x-pos.x,
                               item[1].pose.position.y-pos.y))
                target = {'distance_m': math.hypot(nearest.pose.position.x-pos.x,
                                                    nearest.pose.position.y-pos.y),
                          'index': nearest_index,
                          'x': nearest.pose.position.x,
                          'y': nearest.pose.position.y,
                          'yaw_rad': _yaw_from_quaternion(nearest.pose.orientation),
                          'speed_mps': nearest.longitudinal_velocity_mps,
                          'acceleration_mps2': nearest.acceleration_mps2,
                          'trajectory_stamp': _stamp(traj_rec['message'].header.stamp),
                          'trajectory_points': len(traj_rec['message'].points)}
            def current(key, convert=lambda m: m):
                rec = latest.get(key)
                if rec is None:
                    return None
                return {'age_s': max(0., now_mono-rec['received_monotonic']),
                        'received_wall': rec['received_wall'], 'value': convert(rec['message'])}
            def control_current(key):
                return current(key, _control)
            def raw_current(key):
                return current(key, lambda m: _message_dict(m))
            row = {
                'kind': 'sample', 'wall_time_iso': time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(now_wall)),
                'carla': {'frame': snap.frame, 'sim_time_s': snap.timestamp.elapsed_seconds,
                          'ego_count': len(egos), 'ego': carla_state},
                'ros_clock': current('clock', lambda m: _stamp(m.clock)),
                'odometry': current('odom', lambda m: {
                    'x': m.pose.pose.position.x, 'y': m.pose.pose.position.y,
                    'z': m.pose.pose.position.z,
                    'orientation': _message_dict(m.pose.pose.orientation),
                    'yaw_rad': _yaw_from_quaternion(m.pose.pose.orientation),
                    'speed_mps': math.sqrt(sum(v*v for v in (
                        m.twist.twist.linear.x, m.twist.twist.linear.y,
                        m.twist.twist.linear.z))), 'stamp': _stamp(m.header.stamp)}),
                'trajectory_near_ego': target,
                'perception_pipeline': {
                    'lidar_top_before_sync': current('lidar_top_before_sync',
                                                      _pointcloud_summary),
                    'lidar_concatenated': current('lidar_concatenated',
                                                   _pointcloud_summary),
                    'obstacle_segmentation_cloud': current(
                        'obstacle_segmentation_cloud', _pointcloud_summary),
                    'cluster_detected_objects': current(
                        'cluster_detected_objects', _object_array_summary),
                    'predicted_objects': current('predicted_objects',
                                                  _object_array_summary),
                    'adapi_objects': current('adapi_objects', _object_array_summary),
                },
                'scenario_actors': scenario_actors,
                'trajectory_profile': _trajectory_profile(
                    (latest.get('trajectory') or {}).get('message'),
                    ((odom.pose.pose.position.x, odom.pose.pose.position.y)
                     if odom else None)),
                'planning_trajectory_stages': {
                    key: current(key, lambda msg: _trajectory_profile(
                        msg, (odom.pose.pose.position.x, odom.pose.pose.position.y)
                        if odom else None))
                    for key in planning_stage_topics
                },
                'behavior_path_with_lane_id': current(
                    'behavior_path', _path_with_lane_id_profile),
                'goal_planner': {
                    'candidate_path': current(
                        'goal_planner_candidate', _candidate_path_profile),
                    'info': current('goal_planner_info', _marker_summary),
                    'debug': current('goal_planner_debug', _marker_summary),
                    'modified_goal': current(
                        'goal_planner_modified_goal', _message_dict),
                },
                'lane_change_candidate': current(
                    'lane_change_candidate', _candidate_path_profile),
                'lane_change_left_candidate': current(
                    'lane_change_left_candidate', _candidate_path_profile),
                'static_avoidance_candidate': current(
                    'static_avoidance_candidate', _candidate_path_profile),
                'lane_change_right_candidate': current(
                    'lane_change_right_candidate', _candidate_path_profile),
                'bpp_internal_state': current('bpp_internal_state',
                                              lambda m: m.data),
                'lane_change_right_debug': current(
                    'lane_change_right_debug', _lane_change_debug_summary),
                'lane_change_left_debug': current(
                    'lane_change_left_debug', _lane_change_debug_summary),
                'lane_change_module_info': {
                    key: current(key, _lane_change_debug_summary)
                    for key in ('lane_change_left_info', 'lane_change_right_info')},
                'rtc': {key: raw_current(key) for key in (
                    'rtc_lane_change_left', 'rtc_lane_change_right',
                    'rtc_static_avoidance_left', 'rtc_static_avoidance_right',
                    'auto_mode_lane_change_left', 'auto_mode_lane_change_right')},
                'planning_validator': {
                    'status': raw_current('planning_validator_status'),
                    'processing_time_ms': raw_current('planning_validator_processing_time')},
                'diagnostics': current('diagnostics', _diagnostics_summary),
                'route': current('route', lambda m: {
                    'stamp': _stamp(m.header.stamp),
                    'uuid': list(m.uuid.uuid),
                    'frame_id': m.header.frame_id,
                    'goal_pose': _message_dict(m.goal_pose),
                    'lanelets': [int(segment.preferred_primitive.id)
                                 for segment in m.segments]}),
                'controller_reference_profile': _trajectory_profile(
                    (latest.get('controller_reference') or {}).get('message'),
                    ((odom.pose.pose.position.x, odom.pose.pose.position.y)
                     if odom else None)),
                'longitudinal_diagnostic': raw_current('longitudinal_diagnostic'),
                'longitudinal_slope': raw_current('longitudinal_slope'),
                'controller_debug_markers': current(
                    'controller_debug_markers', _marker_summary),
                'route_state': current('route_state', lambda m: m.state),
                'mode': current('mode', lambda m: {'mode': m.mode,
                    'in_transition': m.is_in_transition,
                    'autoware_control_enabled': m.is_autoware_control_enabled}),
                'mode_debug': raw_current('mode_debug'),
                'traffic_signals': current('traffic_signals', _signal_summary),
                'planning_factors': {key: current(key, _factor_summary) for key in
                    ('traffic_light_factor', 'stop_line_factor')},
                'velocity_factors': raw_current('velocity_factors'),
                'virtual_walls': {key: current(key, _marker_summary) for key in
                    ('wall_0', 'wall_1', 'wall_2')},
                'control': {'trajectory_follower': control_current('follower_control'),
                            'vehicle_cmd_gate_output': control_current('gate_output'),
                            'converter_actuation_output': raw_current('actuation_output'),
                            'emergency_control': control_current('emergency_control'),
                            'emergency_command': raw_current('emergency_cmd')},
                'gate_status': {key: raw_current(key) for key in
                    ('gate_paused', 'gate_stopped', 'gate_start_requested', 'gate_filter',
                     'emergency_holding', 'mrm_status')},
                'mrm_state': raw_current('mrm_state'),
                'coordinator': coordinator,
                'coordinator_file_mtime_wall': coordinator_mtime,
                'gui_route_response': _read_json(Path(a.coordinator_dir) / 'route-response.json'),
                'selected_goal': _read_json(Path(a.coordinator_dir) / 'selected-goal-pose.json'),
                'drive_permit': _read_json(Path(a.coordinator_dir) / 'mode-coordinator.enabled'),
            }
            write(row)
        write({'kind': 'trace_stopped', 'reason': 'signal' if stop['requested'] else 'duration_elapsed'})
    if capture_writer is not None:
        capture_writer.close()
    node.destroy_node()
    rclpy.shutdown()
    return 0


def _message_dict(message):
    from rosidl_runtime_py.convert import message_to_ordereddict
    return message_to_ordereddict(message)


def _read_json(path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None


if __name__ == '__main__':
    raise SystemExit(main())
