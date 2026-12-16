"""Measure actual messages on required bridge outputs using wall time."""
import argparse
import json
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from carla_runtime_profile import camera_required

TOPICS = {
    '/sensing/camera/CAM_FRONT/image_raw': 'sensor_msgs/msg/Image',
    '/sensing/lidar/top/pointcloud_before_sync': 'sensor_msgs/msg/PointCloud2',
    '/sensing/gnss/pose_with_covariance': 'geometry_msgs/msg/PoseWithCovarianceStamped',
    '/sensing/imu/tamagawa/imu_raw': 'sensor_msgs/msg/Imu',
    '/vehicle/status/velocity_status': 'autoware_vehicle_msgs/msg/VelocityReport',
    '/clock': 'rosgraph_msgs/msg/Clock',
}
if not camera_required():
    del TOPICS['/sensing/camera/CAM_FRONT/image_raw']
parser = argparse.ArgumentParser()
parser.add_argument('--fast', action='store_true', help='Finish after fresh streams are proven (startup or interactive Apply)')
args = parser.parse_args()
rclpy.init()
node = rclpy.create_node('bridge_message_verifier')
records = {topic: dict(count=0, first=None, last=None, stamps=set(), nonempty=0) for topic in TOPICS}
subs = []
def callback(topic, msg):
    rec = records[topic]
    now = time.monotonic()
    rec['count'] += 1
    rec['first'] = now if rec['first'] is None else rec['first']
    rec['last'] = now
    stamp = msg.clock if hasattr(msg, 'clock') else msg.header.stamp
    rec['stamps'].add((stamp.sec, stamp.nanosec))
    rec['nonempty'] += int(len(msg.data) > 0) if hasattr(msg, 'data') else 1
for topic, typename in TOPICS.items():
    subs.append(node.create_subscription(get_message(typename), topic,
                 lambda msg, topic=topic: callback(topic, msg), qos_profile_sensor_data))
start = time.monotonic()
while time.monotonic() - start < 20:
    rclpy.spin_once(node, timeout_sec=0.2)
    if args.fast and time.monotonic() - start >= 3:
        now = time.monotonic()
        if all(
            rec['count'] >= 10
            and len(rec['stamps']) >= 10
            and rec['nonempty'] == rec['count']
            and rec['last'] is not None
            and now - rec['last'] < 1.0
            for rec in records.values()
        ):
            break
passed = True
for topic, rec in records.items():
    n = rec['count']
    duration = (rec['last'] - rec['first']) if n > 1 else 0
    ok = n >= 10 and len(rec['stamps']) >= 10 and rec['nonempty'] == n
    passed &= ok
    print(json.dumps(dict(topic=topic, count=n, distinct_stamps=len(rec['stamps']),
                          nonempty=rec['nonempty'], hz_wall=(n-1)/duration if duration else 0,
                          result='PASS' if ok else 'FAIL')), flush=True)
node.destroy_node()
rclpy.shutdown()
raise SystemExit(0 if passed else 1)
