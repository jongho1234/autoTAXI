"""Load an explicitly selected OSM with native Autoware in an empty ROS domain.

No operating map replacement or drive-capable node is created.
"""
import os,time,subprocess,hashlib,json,fcntl
from pathlib import Path

def load_map(path, output, domain=82):
    # Planner probes use distinct domains, but share the dedicated native map
    # loader domain. Serialize only that short capture; retain its node guard.
    with open('/tmp/self-driving-car-isolated-map-82.lock', 'a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        return _load_map(path, output, domain)


def _load_map(path, output, domain):
    import rclpy
    from rclpy.qos import QoSProfile,DurabilityPolicy
    from rclpy.serialization import serialize_message
    from autoware_map_msgs.msg import LaneletMapBin,MapProjectorInfo
    if domain!=82 or int(os.environ.get('ROS_DOMAIN_ID','37'))==domain:raise ValueError('dedicated map domain required')
    path=Path(path).resolve();output=Path(output);output.mkdir(parents=True,exist_ok=True)
    rclpy.init(domain_id=domain);node=rclpy.create_node('isolated_map_capture');proc=None;log=None
    try:
        end=time.monotonic()+2
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
        if set(node.get_node_names())-{'isolated_map_capture'}:raise RuntimeError('map domain occupied')
        q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        maps=[];subscriptions=[];observed_topics=set()
        pub=node.create_publisher(MapProjectorInfo,'/map/map_projector_info',q)
        info=MapProjectorInfo();info.projector_type='Local';info.vertical_datum='WGS84';info.scale_factor=1.
        cmd=['/opt/autoware/autoware_map_loader/lib/autoware_map_loader/autoware_lanelet2_map_loader','--ros-args','-r','__node:=isolated_map_loader','-r','output/lanelet2_map:=/phase9/vector_map','-p',f'lanelet2_map_path:={path}','-p','allow_unsupported_version:=true','-p','center_line_resolution:=5.0','-p','use_waypoints:=true']
        log=(output/'map-loader.log').open('w');proc=subprocess.Popen(cmd,env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1'),stdout=log,stderr=subprocess.STDOUT)
        pub.publish(info)
        end=time.monotonic()+15
        while not maps and time.monotonic()<end and proc.poll() is None:
            for topic,types in node.get_topic_names_and_types():
                if 'autoware_map_msgs/msg/LaneletMapBin' in types and topic not in observed_topics:
                    subscriptions.append(node.create_subscription(LaneletMapBin,topic,maps.append,q));observed_topics.add(topic)
            rclpy.spin_once(node,timeout_sec=.2)
        if not maps:raise RuntimeError('native isolated map load failed')
        data=serialize_message(maps[-1]);(output/'map-identity.json').write_text(json.dumps({'path':str(path),'file_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'serialized_sha256':hashlib.sha256(data).hexdigest(),'serialized_bytes':len(data),'projector':'Local','domain':domain},indent=2))
        return maps[-1]
    finally:
        if proc:
            proc.terminate()
            try:proc.wait(timeout=3)
            except subprocess.TimeoutExpired:proc.kill();proc.wait()
        if log:log.close()
        node.destroy_node();rclpy.shutdown()
