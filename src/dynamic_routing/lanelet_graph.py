"""Build a directed road graph from Lanelet2's actual RoutingGraph relations."""

from __future__ import annotations

import heapq
import math
from time import perf_counter
from types import SimpleNamespace

import lanelet2
import autoware_lanelet2_extension_python.regulatory_elements  # noqa: F401  (roundabout element)


class LaneletGraph:
    def __init__(self, map_path: str):
        started = perf_counter()
        # These CARLA maps use the Local projector with origin (0, 0).
        projector = lanelet2.projection.LocalCartesianProjector(lanelet2.io.Origin(0, 0))
        self.lanelet_map = lanelet2.io.load(map_path, projector)
        rules = lanelet2.traffic_rules.create(
            lanelet2.traffic_rules.Locations.Germany,
            lanelet2.traffic_rules.Participants.Vehicle,
        )
        self.routing = lanelet2.routing.RoutingGraph(self.lanelet_map, rules)
        self.lanelets = {
            int(lanelet.id): lanelet
            for lanelet in self.lanelet_map.laneletLayer
            if "subtype" in lanelet.attributes and lanelet.attributes["subtype"] == "road" and rules.canPass(lanelet)
        }
        self.lines = {
            lane_id: [(float(p.x), float(p.y), float(p.z)) for p in lane.centerline]
            for lane_id, lane in self.lanelets.items()
        }
        self.lengths = {
            lane_id: float(lanelet2.geometry.length2d(lane))
            for lane_id, lane in self.lanelets.items()
        }
        self.edges = {}
        self.following_edges = {}
        for lane_id, lane in self.lanelets.items():
            successors = {int(other.id) for other in self.routing.following(lane)}
            self.following_edges[lane_id] = sorted(successors & self.lanelets.keys())
            # Lane changes are included only when Lanelet2 says they are legal.
            for other in (self.routing.left(lane), self.routing.right(lane)):
                if other is not None:
                    successors.add(int(other.id))
            self.edges[lane_id] = sorted(successors & self.lanelets.keys())
        self.generation_ms = (perf_counter() - started) * 1000

    def nearest(self, x: float, y: float, max_distance: float = 5.0, *, yaw=None, z=None) -> int | None:
        point = lanelet2.core.BasicPoint2d(float(x), float(y))
        # Overlapping intersection polygons can all have distance 0. Choose the
        # closest centerline among nearby legal road lanelets instead.
        candidates = []
        for polygon_distance, lane in lanelet2.geometry.findNearest(
                self.lanelet_map.laneletLayer, point, 20):
            lane_id = int(lane.id)
            if polygon_distance > max_distance or lane_id not in self.lanelets:
                continue
            line = self.lines[lane_id]
            nearest = min(((_segment_distance(x,y,a[0],a[1],b[0],b[1]),a,b)
                           for a,b in zip(line,line[1:])), key=lambda item:item[0])
            center_distance,a,b = nearest
            if z is not None and abs(z-(a[2]+b[2])/2) > 2.0:
                continue
            if yaw is not None and (b[0]-a[0])*math.cos(yaw)+(b[1]-a[1])*math.sin(yaw) <= 0:
                continue
            candidates.append((center_distance, lane_id))
        return min(candidates)[1] if candidates else None


def _segment_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    length_squared = dx * dx + dy * dy
    if length_squared == 0:
        return math.hypot(px - ax, py - ay)
    fraction = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length_squared))
    return math.hypot(px - ax - fraction * dx, py - ay - fraction * dy)


def route_cost(graph: LaneletGraph, path: list[int], cost_model) -> float:
    if getattr(cost_model, 'query', None) is not None:
        value = cost_model.summary(path)['total']
        return math.inf if value is None else value
    if not path or any(lane_id in cost_model.blocked for lane_id in path):
        return math.inf
    return sum(graph.lengths[lane_id] + cost_model.penalty(lane_id) for lane_id in path)


def dijkstra(graph: LaneletGraph, start: int, goal: int, cost_model) -> tuple[list[int], float, float]:
    if getattr(cost_model, 'query', None) is not None:
        return cost_model.search(graph, start, goal)
    began = perf_counter()
    if start not in graph.lanelets or goal not in graph.lanelets:
        return [], math.inf, (perf_counter() - began) * 1000
    if start in cost_model.blocked or goal in cost_model.blocked:
        return [], math.inf, (perf_counter() - began) * 1000
    distance = {start: graph.lengths[start] + cost_model.penalty(start)}
    previous = {}
    queue = [(distance[start], start)]
    while queue:
        current_cost, lane_id = heapq.heappop(queue)
        if current_cost != distance[lane_id]:
            continue
        if lane_id == goal:
            break
        for next_id in graph.edges[lane_id]:
            if next_id in cost_model.blocked:
                continue
            candidate = current_cost + graph.lengths[next_id] + cost_model.penalty(next_id)
            if candidate < distance.get(next_id, math.inf):
                distance[next_id] = candidate
                previous[next_id] = lane_id
                heapq.heappush(queue, (candidate, next_id))
    if goal not in distance:
        return [], math.inf, (perf_counter() - began) * 1000
    path = [goal]
    while path[-1] != start:
        path.append(previous[path[-1]])
    path.reverse()
    return path, distance[goal], (perf_counter() - began) * 1000


def dijkstra_via(graph: LaneletGraph, start: int, goal: int,
                 via: list[int], cost_model) -> tuple[list[int], float, float]:
    """Run the same Dijkstra on each leg of an Autoware waypoint route."""
    if getattr(cost_model, 'query', None) is not None:
        return cost_model.search(graph, start, goal, via)
    path = []
    calculation_ms = 0.0
    for source, target in zip([start] + via, via + [goal]):
        leg, _, elapsed_ms = dijkstra(graph, source, target, cost_model)
        calculation_ms += elapsed_ms
        if not leg:
            return [], math.inf, calculation_ms
        path.extend(leg if not path else leg[1:])
    return path, route_cost(graph, path, cost_model), calculation_ms


def best_alternative(graph: LaneletGraph, path: list[int], via: list[int],
                     cost_model, excluded_edges=()):
    """Cheapest different graph path under the same accepted waypoints."""
    if not path:
        return [], math.inf
    winner, winner_cost = [], math.inf
    # Every distinct path must differ at some directed edge. Exclude each
    # selected edge in turn, then keep the cheapest valid Dijkstra result.
    for excluded in zip(path, path[1:]):
        forbidden = set(excluded_edges) | {excluded}
        candidate_graph = SimpleNamespace(
            lanelets=graph.lanelets,
            lengths=graph.lengths,
            edges={source: [target for target in targets
                            if (source, target) not in forbidden]
                   for source, targets in graph.edges.items()},
        )
        candidate, amount, _ = dijkstra_via(
            candidate_graph, path[0], path[-1], via, cost_model)
        if (candidate and len(candidate) == len(set(candidate)) and
                candidate != path and amount < winner_cost):
            winner, winner_cost = candidate, amount
    return winner, winner_cost
