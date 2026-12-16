"""Cars circulating in the outer lane of the Town03 roundabout (scenario 1).

They follow the lane centre kinematically and keep their distance from Ego. Once
Ego circulates in the inner lane, the next car behind it closes up, so that Ego
has to let it pass before changing lanes.
"""
import bisect
import math
import queue
import threading

import carla

OUTER_LANE = (2597, 11394, 1743, 11952, 1757, 12656, 1725, 10478, 940000004,
              2555, 9804, 2569, 2583, 11874)
EGO_FRONT_M, CAR_HALF_LENGTH_M = 2.8, 2.4


class RingLine:
    def __init__(self, graph):
        points = []
        for lane in OUTER_LANE:
            for point in graph.lines[lane]:
                if not points or math.dist(points[-1], point[:2]) > .05:
                    points.append(tuple(point[:2]))
        points.append(points[0])
        self.points, self.stations = points, [0.]
        for a, b in zip(points, points[1:]):
            self.stations.append(self.stations[-1] + math.dist(a, b))
        self.length = self.stations[-1]

    def at(self, station):
        station %= self.length
        i = min(bisect.bisect_right(self.stations, station) - 1, len(self.points) - 2)
        a, b = self.points[i], self.points[i + 1]
        size = self.stations[i + 1] - self.stations[i]
        f = (station - self.stations[i]) / size if size else 0.
        return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]),
                math.atan2(b[1] - a[1], b[0] - a[0]))

    def project(self, x, y):
        best = (math.inf, 0.)
        for a, b, start in zip(self.points, self.points[1:], self.stations):
            dx, dy = b[0] - a[0], b[1] - a[1]
            size = math.hypot(dx, dy)
            if not size:
                continue
            f = max(0., min(1., ((x - a[0]) * dx + (y - a[1]) * dy) / size ** 2))
            best = min(best, (math.hypot(a[0] + f * dx - x, a[1] + f * dy - y), start + f * size))
        return best


class RoundaboutTraffic:
    def __init__(self, settings, on_error):
        from dynamic_routing.lanelet_graph import LaneletGraph
        self.line = RingLine(LaneletGraph(settings['lanelet_map']))
        self.settings, self.on_error = settings, on_error
        self.added = queue.SimpleQueue()
        self.stopping = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def add(self, actor_id):
        self.added.put(actor_id)

    def stop(self):
        self.stopping.set()
        self.thread.join(5.)
        if self.thread.is_alive():
            raise RuntimeError('Roundabout traffic did not stop')

    def run(self):
        try:
            self.circulate()
        except Exception as error:  # reported by the runner; the cars just stay put
            if not self.stopping.is_set():
                self.on_error(str(error))

    def circulate(self):
        client = carla.Client('127.0.0.1', 2000)
        client.set_timeout(5.)
        world = client.get_world()
        world.wait_for_tick()
        road = world.get_map()
        cruise = self.settings['speed_mps']
        cars = []
        others, others_at = [], -math.inf
        ego = next(a for a in world.get_actors().filter('vehicle.*')
                   if a.attributes.get('role_name') == 'ego_vehicle')
        previous = None
        while not self.stopping.is_set():
            try:
                snapshot = world.wait_for_tick(5.)
            except RuntimeError:  # the world pauses while a 2D Pose restarts the bridge
                previous = None
                continue
            now = snapshot.timestamp.elapsed_seconds
            dt, previous = min(.2, now - previous) if previous is not None else 0., now
            while not self.added.empty():
                actor = world.get_actor(self.added.get())
                at = actor.get_transform().location
                actor.set_simulate_physics(False)
                cars.append(dict(actor=actor, s=self.line.project(at.x, -at.y)[1], v=0.))
                others_at = -math.inf
            if not cars:
                continue
            if now - others_at > 1.:
                own = {ego.id, *(car['actor'].id for car in cars)}
                others = [a.id for a in world.get_actors().filter('vehicle.*') if a.id not in own]
                others_at = now
            traffic = []   # other cars standing or driving in this lane
            for found in filter(None, map(snapshot.find, others)):
                at = found.get_transform().location
                if math.hypot(at.x, at.y) < 35.:
                    away, station = self.line.project(at.x, -at.y)
                    if away < 2.:
                        traffic.append((station, found.get_velocity().length()))
            seen = snapshot.find(ego.id)
            if seen is None:
                continue
            place, speed = seen.get_transform().location, seen.get_velocity().length()
            offset, ego_s = self.line.project(place.x, -place.y)
            inner = 2.5 < offset < 4.5 and math.hypot(place.x, place.y) < 24.
            # Ego changes lanes after this point: from here on keep a steady speed.
            closing = inner and speed > 1. and not (place.x > -2. and -place.y < -10.)
            behind = min(cars, key=lambda car: (ego_s - car['s']) % self.line.length)
            for car in cars:
                gap = (ego_s - car['s']) % self.line.length
                target = cruise
                if closing and car is behind:
                    target = max(3., min(self.settings['closing_speed_mps'],
                                         speed + .6 * (gap - self.settings['closing_gap_m'])))
                accel = max(-3., min(2., 1.5 * (target - car['v'])))
                if offset < 2.:
                    free = max(.1, gap - EGO_FRONT_M - CAR_HALF_LENGTH_M)
                    wanted = 2. + max(0., car['v'] + car['v'] * (car['v'] - speed) / 4.)
                    accel = min(accel, 1. - (wanted / free) ** 2)
                for other in cars:
                    if other is not car:
                        free = (other['s'] - car['s']) % self.line.length - 2 * CAR_HALF_LENGTH_M
                        wanted = 4. + max(0., car['v'] + car['v'] * (car['v'] - other['v']) / 4.)
                        accel = min(accel, 1.5 - (wanted / max(.1, free)) ** 2)
                for station, other_speed in traffic:
                    free = (station - car['s']) % self.line.length - 2 * CAR_HALF_LENGTH_M
                    wanted = 3. + max(0., car['v'] + car['v'] * (car['v'] - other_speed) / 4.)
                    accel = min(accel, 1.5 - (wanted / max(.1, free)) ** 2)
                car['v'] = max(0., car['v'] + max(-7., accel) * dt)
                car['s'] += car['v'] * dt
                x, y, heading = self.line.at(car['s'])
                ground = road.get_waypoint(carla.Location(x, -y, 0.)).transform
                car['actor'].set_transform(carla.Transform(
                    carla.Location(x, -y, ground.location.z),
                    carla.Rotation(yaw=-math.degrees(heading), pitch=ground.rotation.pitch)))
