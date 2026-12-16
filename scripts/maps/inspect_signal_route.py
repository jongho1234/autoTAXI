"""Print CARLA stop waypoint neighbors for selecting a safe representative route."""
import argparse
import json
import carla

parser = argparse.ArgumentParser()
parser.add_argument('opendrive_id')
args = parser.parse_args()
client = carla.Client('127.0.0.1', 2000)
client.set_timeout(5)
world = client.get_world()
world.wait_for_tick(5)
lights = [a for a in world.get_actors().filter('traffic.traffic_light')
          if a.get_opendrive_id() == args.opendrive_id]
assert len(lights) == 1
light = lights[0]
rows = []
for stop in light.get_stop_waypoints():
    def point(wp):
        return dict(road=wp.road_id, lane=wp.lane_id, s=wp.s,
                    x=wp.transform.location.x, y=wp.transform.location.y,
                    yaw=wp.transform.rotation.yaw,
                    junction=wp.is_junction)
    rows.append(dict(stop=point(stop), previous=[point(x) for x in stop.previous(20.0)],
                     next=[point(x) for x in stop.next(20.0)]))
print(json.dumps(dict(opendrive_id=args.opendrive_id, actor_id=light.id, rows=rows), indent=2), flush=True)
