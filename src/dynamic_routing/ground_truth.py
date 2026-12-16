"""EXPERIMENTAL GROUND-TRUTH MODE: passive CARLA vehicle counts only."""

import carla


import math
from time import time


class CarlaVehicleCounts:
    def __init__(self, graph, host="127.0.0.1", port=2000):
        self.graph = graph
        self.client = carla.Client(host, port)
        self.client.set_timeout(2.0)
        self.last_snapshot = None

    def read(self) -> dict[int, int]:
        # Passive observer: no world.tick(), actor spawn, or vehicle controls.
        counts = {}
        assignments = []
        world = self.client.get_world()
        snapshot = world.get_snapshot()
        identity = (world.id, snapshot.frame)
        previous = self.last_snapshot
        self.last_snapshot = identity
        if snapshot.frame <= 0 or identity == previous:
            raise RuntimeError('CARLA snapshot is not progressing; traffic availability unconfirmed')
        if previous is not None and previous[0] != world.id:
            raise RuntimeError('CARLA world changed; previous traffic observation invalidated')
        for actor in world.get_actors().filter("vehicle.*"):
            if actor.attributes.get("role_name") in {"ego_vehicle", "hero"}:
                continue
            transform = actor.get_transform()
            location = transform.location
            lane_id = self.graph.nearest(location.x, -location.y,
                yaw=-math.radians(transform.rotation.yaw), z=location.z)
            if lane_id is not None:
                counts[lane_id] = counts.get(lane_id, 0) + 1
                assignments.append({'actor_id':actor.id,'lanelet':lane_id,
                                    'x':location.x,'y':-location.y,'z':location.z})
        self.last_observation = {'sample_wall':time(),'frame':snapshot.frame,
            'simulation_time':snapshot.timestamp.elapsed_seconds,
            'assignments':assignments,'counts':counts,
            'semantics':'Each non-Ego actor assigned once to a same-direction road lanelet'}
        return counts
