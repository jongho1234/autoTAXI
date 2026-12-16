"""Read-only CARLA signal geometry inventory; never changes map or traffic state."""
import json
import time
import carla

def point(p):
    return dict(x=p.x, y=p.y, z=p.z)
def waypoint(p):
    t=p.transform
    return dict(road_id=p.road_id,lane_id=p.lane_id,s=p.s,junction=p.is_junction,
                width=p.lane_width,location=point(t.location),yaw=t.rotation.yaw)
client=carla.Client('127.0.0.1',2000)
client.set_timeout(5)
world=client.get_world()
world.wait_for_tick(5)
assert world.get_map().name.endswith('/Town01')
records=[]
for light in world.get_actors().filter('traffic.traffic_light'):
    records.append(dict(actor_id=light.id,opendrive_id=light.get_opendrive_id(),
                        location=point(light.get_location()),
                        yaw=light.get_transform().rotation.yaw,
                        stop_waypoints=[waypoint(p) for p in light.get_stop_waypoints()],
                        affected_waypoints=[waypoint(p) for p in light.get_affected_lane_waypoints()],
                        light_boxes=[dict(location=point(b.location),extent=point(b.extent),
                                          rotation=dict(roll=b.rotation.roll,pitch=b.rotation.pitch,yaw=b.rotation.yaw))
                                     for b in light.get_light_boxes()]))
print(json.dumps(dict(time=time.time(),world_id=world.id,frame=world.get_snapshot().frame,
                      map=world.get_map().name,coordinate_frame='CARLA left-handed world',
                      signals=records),indent=2),flush=True)
