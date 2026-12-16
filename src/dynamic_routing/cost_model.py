"""Cost inputs. A full block excludes a lanelet; other inputs add distance cost."""

from __future__ import annotations


def traffic_density(count: float, road_length: float, weights: dict) -> float:
    """Vehicles per metre of road; very short roads use a minimum length."""
    return max(0, count)/max(float(road_length), float(weights.get('min_road_length_m', 30.)), 1e-3)


class CostModel:
    def __init__(self, config: dict, road_lengths: dict[int, float] | None = None):
        self.config = config
        # Length of the whole road each lanelet belongs to, not of the lanelet.
        self.road_lengths = road_lengths or {}
        self.blocked: set[int] = set()
        self.traffic_counts: dict[int, int] = {}
        self.partial_obstacles: set[int] = set()
        self.road_traffic_overrides = {}

    def update(self, overrides: dict, ground_truth_counts: dict[int, int] | None = None) -> None:
        self.blocked = {int(value) for value in overrides.get("blocked_lanelets", [])}
        self.partial_obstacles = {
            int(value) for value in overrides.get("partial_obstacles", [])
        }
        self.traffic_counts = {
            int(key): int(value) for key, value in overrides.get("traffic_counts", {}).items()
        }
        self.road_traffic_overrides = {int(k): max(0,int(v)) for k,v in
                                       overrides.get('road_traffic_overrides', {}).items()}
        if self.config.get('obstacle', {}).get('partial_block_policy') == 'exclude':
            self.blocked.update(self.partial_obstacles)
        if ground_truth_counts is not None:
            for lane_id, count in ground_truth_counts.items():
                self.traffic_counts[lane_id] = self.traffic_counts.get(lane_id, 0) + count

    def components(self, lane_id: int) -> tuple[float, float]:
        count = self.traffic_counts.get(lane_id, 0)
        if 'cost_weights' in self.config:
            weights = self.config['cost_weights']
            return (float(weights['vehicle_density_m2_per_vehicle']) *
                    traffic_density(count, self.road_lengths.get(lane_id, 0.), weights)), 0.0
        congestion = self.config["congestion"]
        if count >= congestion["high_count"]:
            traffic = congestion["high_penalty_m"]
        elif count >= congestion["moderate_count"]:
            traffic = congestion["moderate_penalty_m"]
        else:
            traffic = 0.0
        obstacle = (
            self.config["obstacle"]["partial_block_penalty_m"]
            if lane_id in self.partial_obstacles else 0.0
        )
        return float(traffic), float(obstacle)

    def penalty(self, lane_id: int) -> float:
        traffic, obstacle = self.components(lane_id)
        return traffic + obstacle

    def edge_costs(self, graph) -> dict[int, dict]:
        """Lanelet entry costs; every directed edge uses its target's cost."""
        result = {}
        for lane_id in sorted(graph.lanelets):
            congestion, obstacle = self.components(lane_id)
            blocked = lane_id in self.blocked
            base = graph.lengths[lane_id]
            result[lane_id] = {
                "base": round(base, 3),
                "congestion": congestion,
                "obstacle": obstacle,
                "total": None if blocked else round(base + congestion + obstacle, 3),
                "blocked": blocked,
            }
        return result

    def fingerprint(self) -> tuple:
        if 'cost_weights' in self.config:
            return (tuple(sorted(self.blocked)), tuple(sorted(self.traffic_counts.items())),
                    tuple(sorted(self.road_traffic_overrides.items())))
        return (
            tuple(sorted(self.blocked)),
            tuple(sorted((lane_id, self.penalty(lane_id)) for lane_id in self.traffic_counts
                         if self.penalty(lane_id) > 0)),
            tuple(sorted(self.partial_obstacles)),
        )

    def congested(self) -> set[int]:
        return {
            lane_id for lane_id, count in self.traffic_counts.items()
            if count >= self.config["congestion"]["moderate_count"]
        }
