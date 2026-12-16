#!/usr/bin/env python3
"""Pull Over request/status bridge. No teammate executor is enabled by default.

Uses the project's String/JSON event convention. All three executor topics must
be explicitly configured together. This node never publishes control or Drive.
"""
import argparse,json,time
import rclpy
from std_msgs.msg import String
from rclpy.clock import Clock,ClockType
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from drive_stop_coordinator import Coordinator
from dynamic_routing.lanelet_graph import LaneletGraph
from pull_over.rightmost_lane import RightmostLaneDetector
from pull_over.live_validation import yaw
from pull_over.lane_change_adapter import LaneChangeAdapter,REQUEST_TOPIC,STATUS_TOPIC,CANCEL_TOPIC

def main():
 p=argparse.ArgumentParser();p.add_argument('--request-topic',default=REQUEST_TOPIC);p.add_argument('--status-topic',default=STATUS_TOPIC);p.add_argument('--cancel-topic',default=CANCEL_TOPIC);p.add_argument('--executor-request-topic');p.add_argument('--executor-status-topic');p.add_argument('--executor-cancel-topic');p.add_argument('--map',default='/home/aw/autoware_map/Town03/lanelet2_map.osm');p.add_argument('--log-dir',default='/interactive_logs');a=p.parse_args()
 topics=[a.executor_request_topic,a.executor_status_topic,a.executor_cancel_topic]
 if any(topics) and (not all(topics) or len(set(topics+[a.request_topic,a.status_topic,a.cancel_topic]))!=6):raise ValueError('three distinct executor topics required')
 rclpy.init();n=rclpy.create_node('pull_over_lane_change_adapter');n.set_parameters([rclpy.parameter.Parameter('use_sim_time',value=True)])
 co=Coordinator(a.log_dir);detector=RightmostLaneDetector(LaneletGraph(a.map));obs={}
 output=n.create_publisher(String,a.status_topic,10)
 forward=n.create_publisher(String,a.executor_request_topic,10) if all(topics) else None
 cancelpub=n.create_publisher(String,a.executor_cancel_topic,10) if all(topics) else None
 def send(request):
  if not forward.get_subscription_count():raise RuntimeError('TEAM_EXECUTOR_NOT_DISCOVERED')
  forward.publish(String(data=json.dumps(request)))
 adapter=LaneChangeAdapter(send if forward else None)
 def publish(x):output.publish(String(data=json.dumps(x)))
 def cancel(reason):
  result=adapter.cancel(reason)
  if result:
   if cancelpub:cancelpub.publish(String(data=json.dumps(result)))
   publish(result)
 def pose():
  m=obs.get('odom');now=time.monotonic()
  if m is None or not 0<=now-obs['at']<1:raise RuntimeError('ODOMETRY_UNAVAILABLE')
  sim=n.get_clock().now().nanoseconds*1e-9;stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
  if m.header.frame_id!='map' or not 0<=sim-stamp<.3:raise RuntimeError('ODOMETRY_TIMESTAMP_INVALID')
  return (m.pose.pose.position.x,m.pose.pose.position.y,yaw(m.pose.pose)),obs['at']
 def request(m):
  try:
   x=json.loads(m.data);s=co.snapshot();pos,at=pose();d=detector.detect(pos)
   if x['epoch']!=s['epoch'] or s['state']!='DRIVING' or s['pending'] or s.get('drive_inhibit'):raise RuntimeError('COORDINATOR_NOT_SETTLED_DRIVING')
   if x.get('purpose')!='WEATHER' or not d['lane_change_required'] or not d['all_changes_legal'] or x['target_lanelet']!=d['target_lanelet']:raise RuntimeError('INVALID_WEATHER_RIGHTMOST_REQUEST')
   publish(adapter.request(x['request_id'],x['mission_id'],x['target_lanelet'],x['epoch'],time.monotonic(),current_lanelet=d['current_lanelet']))
  except Exception as e:publish(dict(state='REJECTED',reason=str(e),execution_authorized=False))
 def response(m):
  try:
   pos,at=pose();publish(adapter.update(json.loads(m.data),epoch=co.ticket(),now=time.monotonic(),pose=pos,pose_observed_at=at,detector=detector))
  except Exception as e:publish(dict(state='REJECTED_RESPONSE',reason=str(e),execution_authorized=False))
 def tick():
  if adapter.pending:
   s=co.snapshot()
   if s['epoch']!=adapter.pending['epoch'] or s['state']!='DRIVING':cancel('STOP_OR_GENERATION_CHANGED')
   elif time.monotonic()-adapter.pending['requested_at']>=adapter.timeout:cancel('EXECUTOR_TIMEOUT')
 n.create_subscription(Odometry,'/localization/kinematic_state',lambda m:obs.update(odom=m,at=time.monotonic()),qos_profile_sensor_data)
 n.create_subscription(String,a.request_topic,request,10)
 n.create_subscription(String,a.cancel_topic,lambda m:cancel('REQUEST_OWNER_CANCELLED'),10)
 if all(topics):n.create_subscription(String,a.executor_status_topic,response,10)
 n.create_timer(.1,tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
 try:rclpy.spin(n)
 finally:cancel('ADAPTER_SHUTDOWN');n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
