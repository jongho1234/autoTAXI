"""Simulation ground truth adapter; no ticking or vehicle control.

With --cycle it also runs a two-phase signal plan; otherwise CARLA owns the timing.

Explicitly substitutes perception, not Autoware traffic-light planning. The manifest
binds a stable OpenDRIVE signal ID to a Lanelet2 regulatory-element ID and map hash.
"""
import argparse
import hashlib
import json
import time
import traceback
from pathlib import Path
import xml.etree.ElementTree as ET

import carla
import rclpy
from rosgraph_msgs.msg import Clock
from rclpy.qos import qos_profile_sensor_data
from autoware_perception_msgs.msg import TrafficLightElement as Element
from autoware_perception_msgs.msg import TrafficLightGroup, TrafficLightGroupArray

TOPIC = '/perception/traffic_light_recognition/traffic_signals'


def configured_signals(manifest, map_path):
    """Validate the exact map and OpenDRIVE -> regulatory ID assignments."""
    digest = hashlib.sha256(Path(map_path).read_bytes()).hexdigest()
    if digest != manifest['output_sha256']:
        raise ValueError('Loaded Lanelet2 map hash differs from signal manifest')
    records = manifest.get('signals', [manifest])
    groups = [int(record['regulatory_element_id']) for record in records]
    if not records or len(set(groups)) != len(groups):
        raise ValueError('Regulatory IDs must be unique')
    root = ET.parse(map_path).getroot()
    relations = {int(relation.get('id')): relation for relation in root.findall('relation')}
    for group in groups:
        relation = relations.get(group)
        if relation is None or not any(
            tag.get('k') == 'subtype' and tag.get('v') == 'traffic_light'
            for tag in relation.findall('tag')
        ):
            raise ValueError(f'Missing traffic-light regulatory element {group}')
    return records


def signal_phases(lights):
    """Split each junction into two phases: opposing approaches share a green."""
    phases, seen = {}, set()
    for light in lights:
        if light.id in seen:
            continue
        group = sorted(light.get_group_traffic_lights(), key=lambda actor: actor.id)
        axis = None
        for member in group:
            seen.add(member.id)
            stops = member.get_stop_waypoints()
            yaw = stops[0].transform.rotation.yaw if stops else member.get_transform().rotation.yaw + 90.0
            if axis is None:
                axis = yaw
            # Headings 180 degrees apart are the same road.
            apart = abs((yaw - axis + 90.0) % 180.0 - 90.0)
            phases[member.id] = int(apart > 45.0)
    return phases


def planned_state(elapsed, phase, cycle, yellow=3.0, all_red=1.0):
    """Return the colour of one phase; the two halves never overlap."""
    half = cycle / 2.0
    position = (elapsed - phase * half) % cycle
    if position < half - yellow - all_red:
        return carla.TrafficLightState.Green
    if position < half - all_red:
        return carla.TrafficLightState.Yellow
    return carla.TrafficLightState.Red


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('manifest')
    parser.add_argument('loaded_map')
    parser.add_argument('--cycle', type=float, default=0.0, help='full signal cycle in seconds; 0 keeps CARLA timing')
    args = parser.parse_args()
    if args.cycle and args.cycle < 12:
        parser.error('--cycle must be 0 or at least 12 seconds')
    manifest = json.loads(Path(args.manifest).read_text())
    records = configured_signals(manifest, args.loaded_map)
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(3)
    world = client.get_world()
    world.wait_for_tick(5)
    expected_map = manifest.get('carla_map', 'Town01')
    assert world.get_map().name.endswith('/' + expected_map)
    all_lights = list(world.get_actors().filter('traffic.traffic_light'))
    actors = {}
    for record in records:
        matches = [actor for actor in all_lights
                   if actor.get_opendrive_id() == str(record['opendrive_id'])]
        if len(matches) != 1:
            raise RuntimeError(f"OpenDRIVE signal {record['opendrive_id']} is not unique")
        actors[int(record['regulatory_element_id'])] = matches[0]
    phases, applied = {}, {}
    if args.cycle:
        phases = signal_phases(all_lights)
        world.freeze_all_traffic_lights(True)
    rclpy.init()
    node = rclpy.create_node('carla_ground_truth_traffic_signals')
    publisher = node.create_publisher(TrafficLightGroupArray, TOPIC, 1)
    clock = []
    def receive_clock(msg):
        clock[:] = [msg.clock, time.monotonic()]
    clock_subscription = node.create_subscription(Clock, '/clock', receive_clock, qos_profile_sensor_data)
    colors = {carla.TrafficLightState.Red: Element.RED,
              carla.TrafficLightState.Yellow: Element.AMBER,
              carla.TrafficLightState.Green: Element.GREEN}
    last_frame, last_advance, last_log, previous = -1, time.monotonic(), 0, None
    print(json.dumps(dict(event='start', world_id=world.id,
                          signal_ids=[record['opendrive_id'] for record in records],
                          manifest=manifest, topic=TOPIC)), flush=True)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if not clock:
                continue
            now = time.monotonic()
            snapshot = world.get_snapshot()
            if snapshot.frame != last_frame:
                last_frame, last_advance = snapshot.frame, now
                for light in all_lights if phases else ():
                    wanted = planned_state(snapshot.timestamp.elapsed_seconds, phases[light.id], args.cycle)
                    if applied.get(light.id) != wanted:
                        light.set_state(wanted)
                        applied[light.id] = wanted
            try:
                if now - last_log >= 1 and client.get_world().id != world.id:
                    raise RuntimeError('World changed; restart and revalidate mapping')
            except Exception as exc:
                # Exit, so old green becomes stale; never invent a new green.
                print(json.dumps(dict(event='exception', error=repr(exc), traceback=traceback.format_exc())), flush=True)
                raise
            groups = []
            samples = []
            for group_id, actor in actors.items():
                reason = ('stale_ros_clock' if now - clock[1] > 0.5 else
                          'stale_world_frame' if now - last_advance > 0.5 else
                          'actor_not_alive' if not actor.is_alive else None)
                state = actor.get_state() if reason is None else None
                color = colors.get(state, Element.UNKNOWN)
                element = Element(color=color, shape=Element.CIRCLE,
                                  status=Element.SOLID_ON if color else Element.UNKNOWN,
                                  confidence=1.0 if color else 0.0)
                groups.append(TrafficLightGroup(traffic_light_group_id=group_id,
                                                elements=[element]))
                samples.append(dict(actor_id=actor.id, group_id=group_id,
                                    carla_state=str(state), color=color, reason=reason))
            message = TrafficLightGroupArray(traffic_light_groups=groups)
            # Bridge GameTime rebases on startup; CARLA elapsed_seconds is a different epoch.
            message.stamp = clock[0]
            publisher.publish(message)
            summary = [(sample['group_id'], sample['color'], sample['reason']) for sample in samples]
            if summary != previous or now - last_log >= 1:
                print(json.dumps(dict(event='signal', frame=snapshot.frame,
                                      sim_time=snapshot.timestamp.elapsed_seconds,
                                      ros_time=message.stamp.sec+message.stamp.nanosec/1e9,
                                      signals=samples)), flush=True)
                previous, last_log = summary, now
            time.sleep(0.1)
    finally:
        if phases:
            world.freeze_all_traffic_lights(False)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
