"""Sample a directional lane pair against a specified CARLA road continuously.

Nearest-waypoint matching can pick an overlapping junction lane. This audit
reports the nearest point on each specified road/lane as well as CARLA's
directional neighbor, marking, permission and heading at every sample.
"""
import argparse
import json
import math
from pathlib import Path

import carla
from dynamic_routing.lanelet_graph import LaneletGraph
from dynamic_routing.road_network import sample_line


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', required=True);parser.add_argument('--output', required=True)
    args=parser.parse_args()
    graph=LaneletGraph(args.map);client=carla.Client('127.0.0.1',2000);client.set_timeout(10)
    carla_map=client.get_world().get_map()
    if 'Town03' not in carla_map.name:raise ValueError('Town03 required')
    waypoints=carla_map.generate_waypoints(.5)
    lanes={lane:[w for w in waypoints if (w.road_id,w.section_id,w.lane_id)==(1426,0,lane)] for lane in (2,3)}
    if any(not value for value in lanes.values()):raise ValueError('CARLA road 1426 lanes unavailable')
    rows=[]
    for source,target,side,source_lane in ((11187,11194,'right',2),(11194,11187,'left',3)):
        for i in range(41):
            fraction=i/40
            points=[sample_line(graph.lines[lane],fraction) for lane in (source,target)]
            pairs=[]
            for point,lane in zip(points,(source_lane,5-source_lane)):
                location=carla.Location(x=point[0],y=-point[1],z=point[2])
                waypoint=min(lanes[lane],key=lambda w:w.transform.location.distance(location))
                pairs.append((waypoint,waypoint.transform.location.distance(location)))
            (first,error1),(second,error2)=pairs
            neighbor=first.get_right_lane() if side=='right' else first.get_left_lane()
            marking=first.right_lane_marking if side=='right' else first.left_lane_marking
            key=lambda w:[w.road_id,w.section_id,w.lane_id] if w else None
            rows.append(dict(source=source,target=target,direction=side,fraction=fraction,
                source_carla=key(first),target_carla=key(second),neighbor_carla=key(neighbor),
                source_error_m=error1,target_error_m=error2,source_s=first.s,target_s=second.s,
                source_permission=str(first.lane_change),carla_boundary=str(marking.type) if marking else None,
                same_heading=math.cos(math.radians(first.transform.rotation.yaw-second.transform.rotation.yaw))>.9,
                lanelet_boundary_attributes=dict((graph.lanelets[source].rightBound if side=='right' else graph.lanelets[source].leftBound).attributes)))
    Path(args.output).write_text(json.dumps(rows,indent=2)+'\n')
    print(f'{len(rows)} samples written to {args.output}; sampled evidence is not continuous physical proof')


if __name__=='__main__':main()
