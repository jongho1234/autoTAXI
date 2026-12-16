"""Position-aware lanelet witness search for a road-level routing decision.

Stations are feasibility/cost bounds only. They are never sent as lane-change
waypoints. Native RouteHandler still constructs the allowed lane corridor and
BPP retains trajectory, timing, object, RTC and collision decisions.
"""
import heapq
import itertools
import math
from time import perf_counter
from dynamic_routing.cost_model import traffic_density
from dynamic_routing.route_geometry import project, length


class RouteQuery:
    def __init__(self, graph, network, costs, start, goal, start_xy, goal_xy,
                 profile=None, max_states=30000, max_seconds=0.35):
        self.graph, self.network, self.base = graph, network, costs
        self.start, self.goal = start, goal
        self.blocked = costs.blocked
        self.profile = profile
        self.max_states, self.max_seconds = max_states, max_seconds
        weights = costs.config.get('cost_weights', {})
        self.alpha = float(weights.get('vehicle_density_m2_per_vehicle', 0.))
        self.beta = float(weights.get('lane_change_m_per_change', 0.))
        if not all(math.isfinite(x) and x >= 0 for x in (self.alpha, self.beta)):
            raise ValueError('Routing weights must be finite and nonnegative')
        self.groups, self.bounds, self.lines = {}, {}, {}
        self.ring_groups = set()
        self.following = getattr(graph, 'following_edges', graph.edges)
        for lane, points in graph.lines.items():
            edge = network['lane_to_edge'].get(lane)
            reference = network['edges'][edge]['line'] if edge is not None else points
            a, b = project(reference, points[0]), project(reference, points[-1])
            forward = b[1] >= a[1]
            line = list(reference) if forward else list(reversed(reference))
            a, b = project(line, points[0]), project(line, points[-1])
            if b[1] <= a[1]+1e-6:
                # Unresolved diagram projection cannot establish lateral room.
                edge, line, a, b = None, points, project(points, points[0]), project(points, points[-1])
            self.groups[lane] = (edge, forward) if edge is not None else ('lane', lane)
            self.bounds[lane] = (a[1], b[1])
            self.lines[lane] = line
        # Diagram junction contraction may split a continuous legal lateral
        # interval into several road IDs, or hide its middle Lanelets entirely.
        # Recover ONLY paired Native successors retaining legal adjacency.
        # Display-dot coordinates must not determine lane-change room.
        parent = {}
        def root(lane):
            parent.setdefault(lane, lane)
            if parent[lane] != lane:
                parent[lane] = root(parent[lane])
            return parent[lane]
        def join(a, b):
            a, b = root(a), root(b)
            if a != b:
                parent[max(a, b)] = min(a, b)
        lateral = {a: set(targets) - set(self.following.get(a, ()))
                   for a, targets in graph.edges.items()}
        for a, targets in lateral.items():
            for b in targets:
                join(a, b)
                pairs = [(x, y) for x in self.following.get(a, ())
                         for y in self.following.get(b, ()) if y in lateral.get(x, ())]
                if len(pairs) == 1:
                    x, y = pairs[0]
                    join(a, x)
                    join(b, y)
        components = {}
        for lane in parent:
            components.setdefault(root(lane), set()).add(lane)
        for key, members in components.items():
            if len({self.groups[lane] for lane in members}) < 2:
                continue
            predecessors = {b for a in members for b in self.following.get(a, ()) if b in members}
            entries = sorted(members - predecessors)
            if not entries:
                self.unroll_ring(key, members, lateral)
                continue
            chain, seen, lane = [], set(), entries[0]
            while lane not in seen:
                seen.add(lane)
                chain.extend(graph.lines[lane])
                successors = [b for b in self.following.get(lane, ()) if b in members]
                if len(successors) != 1:
                    break
                lane = successors[0]
            # A branch or incomplete chain cannot prove a common interval.
            if successors or not all(any(l in seen or l in lateral.get(s, ()) or
                    s in lateral.get(l, ()) for s in seen) for l in members):
                continue
            for lane in members:
                a, b = project(chain, graph.lines[lane][0]), project(chain, graph.lines[lane][-1])
                if b[1] <= a[1] + 1e-6:
                    break
            else:
                for lane in members:
                    self.groups[lane] = ('native_corridor', key)
                    self.lines[lane] = chain
                    self.bounds[lane] = (project(chain, graph.lines[lane][0])[1],
                                         project(chain, graph.lines[lane][-1])[1])
        self.start_s = self.station(start, start_xy)
        self.goal_s = self.station(goal, goal_xy)
        # A backward Goal on a different, earlier serial lanelet may have a
        # legal road detour. Split only disjoint terminal/initial sections;
        # a loop returning to the identical lanelet is not representable by
        # the current Autoware LaneletRoute API and remains rejected.
        if (start in self.groups and goal in self.groups and start != goal and
                self.groups[start] == self.groups[goal] and self.start_s is not None and
                self.goal_s is not None and self.goal_s < self.start_s and
                self.bounds[start][0] >= self.bounds[goal][1]-1e-6):
            group = self.groups[start]
            end = self.bounds[goal][1]
            for lane in self.groups:
                if self.groups[lane] == group:
                    self.groups[lane] = (*group, 'terminal' if self.bounds[lane][1] <= end+1e-6 else 'initial')
        self.counts = {}
        for lane, count in costs.traffic_counts.items():
            if lane in self.groups:
                group = self.groups[lane]
                self.counts[group] = self.counts.get(group, 0)+max(0, int(count))
        for lane, count in getattr(costs, 'road_traffic_overrides', {}).items():
            if lane in self.groups:
                self.counts[self.groups[lane]] = max(0, int(count))
        extents = {}
        for lane, group in self.groups.items():
            a, b = self.bounds[lane]
            low, high = extents.get(group, (a, b))
            extents[group] = (min(low, a), max(high, b))
        self.densities = {group: traffic_density(count, extents[group][1]-extents[group][0], weights)
                          for group, count in self.counts.items()}
        self.windows = {}
        self.diagnostics = {}
        self.query = self

    def __getattr__(self, name):
        return getattr(self.base, name)

    def station(self, lane, point):
        if lane not in self.lines or not point:
            return None
        value = project(self.lines[lane], point)[1]
        if self.groups[lane] in self.ring_groups:
            # Both ends of the unrolled ring are the same place.
            low, high = self.bounds[lane]
            value = min(max(value, low), high)
        return value

    def unroll_ring(self, key, members, lateral):
        """Give a circulating road one station axis, cut where the start first reaches it.

        Split into its short arcs, a roundabout has no room for a lane change even
        though the change may continue from one arc into the next.
        """
        first, pending, seen = None, [self.start], {self.start}
        while pending and first is None:
            following = []
            for lane in pending:
                if lane in members:
                    first = lane
                    break
                for target in self.graph.edges.get(lane, ()):
                    if target not in seen:
                        seen.add(target)
                        following.append(target)
            pending = following
        if first is None:
            return
        chain, lane = [], first
        while lane not in chain:
            chain.append(lane)
            successors = [b for b in self.following.get(lane, ()) if b in members]
            if len(successors) != 1:
                return
            lane = successors[0]
        if lane != first:
            return
        bounds, line, station = {}, [], 0.
        for lane in chain:
            end = station + length(self.graph.lines[lane])
            for other in [lane, *(x for x in lateral.get(lane, ()) if x in members)]:
                if other in bounds:
                    return
                bounds[other] = (station, end)
            line.extend(self.graph.lines[lane])
            station = end
        if set(bounds) != set(members):
            return
        group = ('native_ring', key)
        self.ring_groups.add(group)
        for lane in members:
            self.groups[lane], self.bounds[lane], self.lines[lane] = group, bounds[lane], line

    def passes_cut(self, source, target):
        group = self.groups[source]
        return (group in self.ring_groups and group == self.groups[target] and
                self.bounds[target][0] < self.bounds[source][0]-1e-6)

    def laps_ring(self, path, target):
        """Would the route come round to where it entered the roundabout?

        Autoware's route handler does not finish on a route which overlaps itself.
        """
        group = self.groups.get(target)
        if group not in self.ring_groups or self.groups[path[-1]] != group:
            return False
        first, lap, later = path[-1], self.passes_cut(path[-1], target), path[-1]
        for lane in reversed(path[:-1]):
            if self.groups[lane] != group:
                break
            lap = lap or self.passes_cut(lane, later)
            first = later = lane
        return lap and self.bounds[target][1] > self.bounds[first][0]+1e-6

    def interval(self, lane):
        a, b = self.bounds[lane]
        if self.start_s is not None and self.groups[lane] == self.groups.get(self.start):
            a = max(a, self.start_s)
        if self.goal_s is not None and self.groups[lane] == self.groups.get(self.goal):
            b = min(b, self.goal_s)
        return a, b

    def window_end(self, source, target):
        key = (source, target)
        if key in self.windows:
            return self.windows[key]
        end, pending, seen = min(self.bounds[source][1], self.bounds[target][1]), [(source,target)], set()
        while pending:
            a, b = pending.pop()
            if (a,b) in seen:
                continue
            seen.add((a,b))
            end = max(end, min(self.bounds[a][1], self.bounds[b][1]))
            for x in self.following.get(a, ()):
                for y in self.following.get(b, ()):
                    if (self.groups.get(x) == self.groups[source] == self.groups.get(y) and
                            y in self.graph.edges.get(x, ()) and y not in self.following.get(x, ())):
                        pending.append((x,y))
        self.windows[key] = end
        return end

    def change_distance(self, source, target):
        required = ('min_velocity_mps', 'max_lateral_accel_mps2',
                    'max_lateral_jerk_mps3', 'min_prepare_duration_s', 'finish_buffer_m')
        p = self.profile
        if not p or any(k not in p or not math.isfinite(p[k]) for k in required):
            return None
        v, accel, jerk = p['min_velocity_mps'], p['max_lateral_accel_mps2'], p['max_lateral_jerk_mps3']
        if min(v,accel,jerk) <= 0 or p['min_prepare_duration_s'] < 0 or p['finish_buffer_m'] < 0:
            return None
        points, target_line = self.graph.lines[source], self.graph.lines[target]
        # Perpendicular centerline offset; unequal lane lengths must not turn
        # longitudinal endpoint displacement into a false lateral width.
        offsets = [project(target_line, q)[0] for q in points[1:-1] or points]
        width = min(offsets) if offsets else 0.
        if width <= .05:
            return None
        ramp = accel/jerk
        if width <= 2*jerk*ramp**3:
            duration = 4*(width/(2*jerk))**(1/3)
        else:
            plateau = (-3*accel*ramp+math.sqrt((3*accel*ramp)**2+
                       4*accel*(width-2*accel*ramp**2)))/(2*accel)
            duration = 4*ramp+2*plateau
        return v*(p['min_prepare_duration_s']+duration)+p['finish_buffer_m']

    def initial(self, lane):
        a,b = self.interval(lane)
        if lane in self.blocked or b < a-1e-6:
            return None
        return a, (max(0.,b-a), self.counts.get(self.groups[lane],0), 0,
                   self.densities.get(self.groups[lane],0.))

    def extend(self, source, target, station):
        if target in self.blocked or target not in self.groups:
            return None
        same = self.groups[source] == self.groups[target] and not self.passes_cut(source, target)
        a,b = self.interval(target)
        if b < a-1e-6:
            return None
        lateral = target not in self.following.get(source, ())
        if lateral:
            if not same:
                return None  # Unresolved road grouping is not proof of a feasible change.
            required = self.change_distance(source,target)
            if required is None:
                return None
            next_s = max(station,a)+required
            end = self.window_end(source,target)
            if self.groups[target] == self.groups.get(self.goal) and self.goal_s is not None:
                end = min(end,self.goal_s)
            if next_s > end+1e-6:
                return None
        else:
            if (self.groups[source] == self.groups.get(self.goal) and not same):
                return None  # Do not leave/re-enter Autoware's terminal road corridor.
            # Room measured along the road going straight on is no use to a route
            # which turns off before it. Parallel lanes may end up to 2 m apart.
            slack = 1e-6 if self.groups[source] in self.ring_groups else 2.
            if not same and station > self.bounds[source][1]+slack:
                return None  # The lane change would still be under way at the exit.
            next_s = max(station,self.bounds[source][1],a) if same else a
        return next_s, self.transition_cost(source, target, a, b, same, lateral)

    def transition_cost(self, source, target, begin, end, same_group, lateral):
        distance = max(0., end - (self.interval(source)[1] if same_group else begin))
        vehicles = 0 if same_group else self.counts.get(self.groups[target], 0)
        density = 0. if same_group else self.densities.get(self.groups[target], 0.)
        return distance, vehicles, int(lateral), density

    def amount(self, values):
        d,_,m,density = values
        return d+self.alpha*density+self.beta*m

    def ledger(self, path):
        if not path or path[0] != self.start or path[-1] != self.goal:
            return None
        initial = self.initial(path[0])
        if initial is None:
            return None
        station, values = initial
        result = [values]
        for index,(a,b) in enumerate(zip(path,path[1:]),1):
            if b not in self.graph.edges.get(a, ()) or self.laps_ring(path[:index],b):
                return None
            item = self.extend(a,b,station)
            if item is None:
                return None
            station,values = item;result.append(values)
        if self.goal_s is not None and station > self.goal_s+1e-6:
            return None
        return result

    def summary(self,path):
        ledger = self.ledger(path)
        if ledger is None:
            return {'distance_m':None,'vehicle_count':None,'lane_changes':None,'total':None}
        values = tuple(sum(v[i] for v in ledger) for i in range(4))
        return dict(distance_m=values[0],vehicle_count=values[1],lane_changes=values[2],
                    traffic_cost=self.alpha*values[3],lane_change_cost=self.beta*values[2],
                    total=self.amount(values))

    def annotate(self, parts, path):
        ledger = self.ledger(path)
        if ledger is None:
            return parts
        entries = dict(zip(path,ledger))
        charged = set()
        for part in parts:
            values = [entries[lane] for lane in part['lanelets'] if lane in entries and lane not in charged]
            charged.update(part['lanelets'])
            d,n,m,density = (sum(x[i] for x in values) for i in range(4))
            part.update(base=d,transition=0.,congestion=self.alpha*density,obstacle=0.,
                        lane_change=self.beta*m,vehicle_count=n,lane_changes=m,total=self.amount((d,n,m,density)))
        return parts

    def remaining_cost_bounds(self, graph, goal):
        """Reverse Dijkstra over a relaxation of the station-aware search."""
        incoming = {}
        for source, targets in graph.edges.items():
            if source not in self.groups or source in self.blocked:
                continue
            for target in targets:
                if target not in self.groups or target in self.blocked:
                    continue
                same = (self.groups[source] == self.groups[target] and
                        not self.passes_cut(source, target))
                lateral = target not in self.following.get(source, ())
                if lateral and not same:
                    continue
                a,b = self.interval(target)
                if b < a-1e-6:
                    continue
                cost = self.amount(self.transition_cost(source, target, a, b, same, lateral))
                incoming.setdefault(target,[]).append((source,cost))
        best={goal:0.}
        queue=[(0.,goal)]
        while queue:
            cost,lane=heapq.heappop(queue)
            if cost!=best[lane]:
                continue
            for source,add in incoming.get(lane,()):
                total=cost+add
                if total<best.get(source,math.inf):
                    best[source]=total
                    heapq.heappush(queue,(total,source))
        return best

    def search(self, graph, start, goal, via=(), *, accept=None, goal_directed=False, max_seconds=None):
        began=perf_counter(); serial=itertools.count(); examined=0
        budget = self.max_seconds if max_seconds is None else min(self.max_seconds, max_seconds)
        initial = self.initial(start) if start in graph.lanelets and goal in graph.lanelets else None
        if initial is None:
            self.diagnostics={'reason':'INVALID_OR_BEHIND_ENDPOINTS','search_complete':True}
            return [], math.inf, 0.
        station, values = initial
        progress = int(bool(via) and start == via[0])
        bounds = self.remaining_cost_bounds(graph, goal) if goal_directed else None
        amount=self.amount(values)
        queue = []
        if bounds is None or start in bounds:
            estimate = bounds[start] if bounds is not None else 0.
            queue.append((amount + estimate, 0., next(serial), amount, start, station, (start,), progress, None, 0.))
        labels={}
        while queue and examined < self.max_states and perf_counter()-began < budget:
            _, _, _, amount, lane, station, path, progress, first_change, traveled = heapq.heappop(queue)
            examined += 1
            roads=tuple(dict.fromkeys(self.groups[x] for x in path))
            key=(lane,progress,roads)
            old=labels.setdefault(key,[])
            if any(c <= amount+1e-9 and s <= station+1e-9 for c,s in old):
                continue
            old[:]=[(c,s) for c,s in old if not (amount <= c and station <= s)]
            old.append((amount,station))
            if lane == goal and progress == len(via):
                if self.goal_s is not None and station > self.goal_s+1e-6:
                    continue
                if accept is None or accept(list(path),amount):
                    self.diagnostics={'reason':'FOUND','search_complete':True,'examined_states':examined}
                    return list(path),amount,(perf_counter()-began)*1000
                continue
            for target in graph.edges.get(lane,()):
                if target in path or (bounds is not None and target not in bounds):
                    continue
                group=self.groups.get(target)
                if (group in roads and group != self.groups[lane] and
                        group not in self.ring_groups):
                    continue  # A roundabout may be used again from another entry.
                item=None if self.laps_ring(path,target) else self.extend(lane,target,station)
                if item is None:
                    continue
                next_s,add=item
                step=progress+int(progress<len(via) and target==via[progress])
                cost=amount+self.amount(add)
                estimate = bounds[target] if bounds is not None else 0.
                next_change = first_change
                if next_change is None and add[2]:
                    next_change = traveled
                # Among equal-cost routes, prefer the earliest required change.
                # A forward-only route remains preferred to an extra maneuver.
                order = next_change if next_change is not None else 0.
                heapq.heappush(queue, (cost + estimate, order, next(serial), cost, target,
                                      next_s, path+(target,), step, next_change, traveled+add[0]))
        self.diagnostics={'reason':'SEARCH_LIMIT' if queue else 'NO_FEASIBLE_NATIVE_PATH',
                          'search_complete':not queue,'examined_states':examined}
        return [],math.inf,(perf_counter()-began)*1000
