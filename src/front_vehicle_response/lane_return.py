"""Track a single bypass and decide whether to restore its original lane."""

from dataclasses import dataclass
import math


def stopping_speed_limit(gap_m, *, reaction_s, deceleration, margin_m):
    """Invert d = margin + v*t + v²/(2*a) for the current bumper gap."""
    distance = max(0.0, gap_m - margin_m)
    return max(0.0, math.sqrt((deceleration * reaction_s) ** 2 +
                              2 * deceleration * distance) - deceleration * reaction_s)


def route_layout(route):
    return tuple((int(segment.preferred_primitive.id),
                  tuple(int(p.id) for p in segment.primitives)) for segment in route.segments)


@dataclass(frozen=True)
class LaneReturnManager:
    token: tuple
    epoch: int
    route_uuid: str
    original_lane: int
    passing_lane: int
    obstacle_id: str
    original_route: tuple

    def target(self, *, token, route_uuid, route, lane, epoch):
        """Only restore the original lane on the same straight road segment."""
        if (token != self.token or route_uuid != self.route_uuid or epoch != self.epoch
                or lane != self.passing_lane):
            return None
        current = route_layout(route)
        if tuple(row[1] for row in current) != tuple(row[1] for row in self.original_route):
            return None
        for index, (preferred, lanes) in enumerate(current[:-1]):
            if lane not in lanes:
                continue
            # Preserve the next Route segment's current preference. A return
            # may proceed only if Native Lanelet2 proves direct continuation.
            original_preferred = self.original_route[index][0]
            if preferred != lane or original_preferred != self.original_lane:
                return None
            # The existing API can shift more than one segment, so do not
            # request a return where a downstream preference could be altered.
            if any(len(alternatives) > 1
                   for _, alternatives in current[index + 1:-1]):
                return None
            return dict(source_lane=self.passing_lane, target_lane=self.original_lane,
                        obstacle_id=self.obstacle_id, next_preferred=current[index + 1][0])
        return None
