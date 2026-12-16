"""Read-only, town-wide CARLA geometry vs authoritative OSM local_x/local_y audit.

Run in the supplied Autoware container. Does not validate NDT accuracy or lamp optics.
"""
import argparse
import hashlib
import json
import math
import xml.etree.ElementTree as ET

import carla
import numpy as np


def audit(path):
    root = ET.parse(path).getroot()
    nodes = {}
    for n in root.findall('node'):
        tags = {t.get('k'): t.get('v') for t in n.findall('tag')}
        nodes[n.get('id')] = np.array([float(tags['local_x']), float(tags['local_y'])])
    ways = {w.get('id'): [nodes[n.get('ref')] for n in w.findall('nd')]
            for w in root.findall('way')}
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(10)
    world = client.get_world()
    world.wait_for_tick(5)
    cmap = world.get_map()
    if not cmap.name.endswith('/Town01'):
        raise RuntimeError('Requires Town01')
    wp = cmap.generate_waypoints(0.5)
    xy = np.array([[p.transform.location.x, -p.transform.location.y] for p in wp])
    angles = np.array([-math.radians(p.transform.rotation.yaw) for p in wp])
    forward = np.column_stack((np.cos(angles), np.sin(angles)))
    results = []
    for relation in root.findall('relation'):
        tags = {t.get('k'): t.get('v') for t in relation.findall('tag')}
        if tags.get('type') != 'lanelet':
            continue
        bounds = {m.get('role'): ways[m.get('ref')] for m in relation.findall('member')
                  if m.get('role') in ('left', 'right')}
        left, right = bounds['left'], bounds['right']
        if len(left) != len(right):
            raise RuntimeError(f'Unequal sampling: lanelet {relation.get("id")}')
        centers = (np.array(left) + np.array(right)) / 2
        distances = []
        for a, b in zip(centers, centers[1:]):
            length = np.linalg.norm(b-a)
            if length < 1e-6:
                continue
            direction = (b-a)/length
            compatible = forward @ direction > math.cos(math.radians(15))
            if not compatible.any():
                raise RuntimeError('No CARLA heading match')
            # Sampling resolution <=2 m; exclude shared endpoints.
            for fraction in np.linspace(0.1, 0.9, max(3, math.ceil(length/2))):
                p = a + fraction*(b-a)
                distances.append(float(np.linalg.norm(xy[compatible]-p, axis=1).min()))
        results.append(dict(lanelet_id=int(relation.get('id')), samples=len(distances),
                            max_center_distance_m=max(distances),
                            p95_center_distance_m=float(np.percentile(distances, 95))))
    return dict(map=cmap.name, world_id=world.id,
                transform='ROS=(CARLA.x,-CARLA.y,CARLA.z); yaw=-CARLA.yaw',
                source_sha256=hashlib.sha256(open(path, 'rb').read()).hexdigest(),
                carla_sampling_m=0.5, heading_tolerance_degrees=15,
                lanelet_count=len(results), sample_count=sum(r['samples'] for r in results),
                max_center_distance_m=max(r['max_center_distance_m'] for r in results),
                local_xy_extent=[np.min(list(nodes.values()),axis=0).tolist(),
                                 np.max(list(nodes.values()),axis=0).tolist()],
                outliers_above_0_5m=[r for r in results if r['max_center_distance_m'] > 0.5],
                lanelets=results,
                limitation='Discrete centerline/heading compatibility; not graph connectivity, bulb geometry, or NDT accuracy')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('map')
    args = parser.parse_args()
    print(json.dumps(audit(args.map), indent=2), flush=True)
