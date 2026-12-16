"""Publish one candidate pose through the existing interactive pose manager."""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from dynamic_routing.lanelet_graph import LaneletGraph
from dynamic_routing.road_network import sample_line


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('kind', choices=('start', 'goal'))
    parser.add_argument('lanelet', type=int)
    parser.add_argument('--fraction', type=float, required=True)
    args = parser.parse_args()
    graph = LaneletGraph('/home/aw/autoware_map/Town03/lanelet2_map.osm')
    line = graph.lines[args.lanelet]
    p = sample_line(line, args.fraction)
    q = sample_line(line, min(args.fraction + .01, 1.0))
    yaw = math.atan2(q[1]-p[1], q[0]-p[0])
    rclpy.init()
    node = rclpy.create_node('lane_change_validation_pose')
    cls = PoseWithCovarianceStamped if args.kind == 'start' else PoseStamped
    pub = node.create_publisher(cls, '/interactive/' + args.kind + '_pose', 10)
    deadline = time.monotonic() + 10
    while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
    if not pub.get_subscription_count():
        raise RuntimeError('interactive pose manager is not subscribed')
    msg = cls(); msg.header.frame_id = 'map'; msg.header.stamp = node.get_clock().now().to_msg()
    pose = msg.pose.pose if args.kind == 'start' else msg.pose
    pose.position.x, pose.position.y, pose.position.z = p
    pose.orientation.z, pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
    pub.publish(msg)
    print(f'{args.kind} lanelet={args.lanelet} position={p} yaw={yaw}', flush=True)
    time.sleep(.5)
    node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
