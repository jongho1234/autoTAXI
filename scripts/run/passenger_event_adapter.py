#!/usr/bin/env python3
"""TEST_ADAPTER: JSON passenger events over std_msgs/String, with explicit ack.

No drive/route/control clients. A teammate can publish the identical dictionary.
"""
import argparse,json,time
from pathlib import Path
import rclpy
from std_msgs.msg import String
p=argparse.ArgumentParser();p.add_argument('file');p.add_argument('--timeout',type=float,default=8.);a=p.parse_args()
data=json.loads(Path(a.file).read_text());key=data.get('event_id',data.get('request_id'));assert key
rclpy.init();n=rclpy.create_node('passenger_test_event_adapter');acks=[]
n.create_subscription(String,'/project/pull_over/passenger/ack',lambda m:acks.append(json.loads(m.data)),10)
pub=n.create_publisher(String,'/project/pull_over/passenger/events',10);deadline=time.monotonic()+a.timeout;last=0
try:
 while time.monotonic()<deadline:
  rclpy.spin_once(n,timeout_sec=.05)
  if pub.get_subscription_count() and time.monotonic()-last>.5:
   pub.publish(String(data=json.dumps(data)));last=time.monotonic()
  found=next((x for x in acks if x.get('id')==key),None)
  if found:
   print(json.dumps(found));assert found['accepted'],found;break
 else:raise RuntimeError('passenger event acknowledgment timeout')
finally:n.destroy_node();rclpy.shutdown()
