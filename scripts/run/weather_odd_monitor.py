"""Passive CARLA weather ODD publisher. No vehicle/tick/mode/route commands.

Uses exactly config/odd.yaml weather rules, independently of Town01 geographic
policy. NORMAL here describes weather only; executor must verify all motion,
localization, objects, route, physical and command safety conditions separately.
"""
import argparse,hashlib,json,sys,time,uuid
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
import carla,rclpy,yaml
from std_msgs.msg import String
from odd_monitor.weather import weather_reasons
from odd_monitor.carla_observer import CarlaObserver
p=argparse.ArgumentParser();p.add_argument('--config',default='/project/config/odd.yaml');a=p.parse_args()
cfg=yaml.safe_load(Path(a.config).read_text());sha=hashlib.sha256(Path(a.config).read_bytes()).hexdigest()
rclpy.init();n=rclpy.create_node('project_weather_odd_monitor');pub=n.create_publisher(String,'/project/odd/weather/status',10)
observer=CarlaObserver(cfg['carla']);observer.start();seq=0;sample=None;at=0;session=uuid.uuid4().hex;last=None
try:
 while rclpy.ok():
  rclpy.spin_once(n,timeout_sec=cfg['carla']['poll_period_s'])
  try:sample,at=observer.samples.get_nowait()
  except __import__('queue').Empty:pass
  now=time.monotonic();seq+=1
  valid=bool(sample and 'error' not in sample and 0<=now-at<cfg['health']['status_timeout_wall_s'])
  reasons=weather_reasons(sample,cfg['weather']) if valid else []
  state='OUTSIDE' if reasons else ('NORMAL' if valid else 'UNKNOWN')
  msg=dict(schema_version=1,scope='weather_only',session_id=session,sequence=seq,
           config_sha256=sha,state=state,reasons=reasons,received_monotonic=at,
           world_observation=sample,overall_driving_admission=False)
  pub.publish(String(data=json.dumps(msg)))
  if state!=last:print(json.dumps(msg),flush=True);last=state
finally:
 observer.shutdown_event.set();observer.join(timeout=2);n.destroy_node();rclpy.shutdown()
