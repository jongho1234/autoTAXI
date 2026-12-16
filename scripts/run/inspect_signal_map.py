"""Observe the real Autoware map visualizer output, not a substitute projector."""
import json
import time
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from visualization_msgs.msg import MarkerArray

rclpy.init()
node = rclpy.create_node('inspect_loaded_signal_map')
received = []
sub = node.create_subscription(MarkerArray, '/map/vector_map_marker', received.append,
    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
deadline = time.monotonic()+15
while not received and time.monotonic()<deadline:
    rclpy.spin_once(node, timeout_sec=0.1)
assert received, 'Map visualizer output missing'
for marker in received[-1].markers:
    print(json.dumps(dict(ns=marker.ns, id=marker.id, frame=marker.header.frame_id,
                         points_count=len(marker.points),
                         points=[dict(x=p.x,y=p.y,z=p.z) for p in marker.points]
                         if 'traffic' in marker.ns or 'stop' in marker.ns else [])), flush=True)
node.destroy_node()
rclpy.shutdown()
