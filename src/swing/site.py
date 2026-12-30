"""Where the drone may fly, and how to get around inside it."""

from __future__ import annotations

import heapq
import math
from collections.abc import Iterable, Sequence

from .errors import ConfigError, Refused
from .geo import Frame, Point, Position, circle, edge_distance, inside, segment_distance

MAX_RADIUS_M = 10_000


class Site:
    """A fence to stay inside, zones to stay out of, and a ceiling to stay under."""

    def __init__(
        self,
        home: Position,
        fence: Sequence[Position],
        ceiling: float,
        keep_out: Iterable[Sequence[Position]] = (),
        margin: float = 3.0,
    ) -> None:
        self.home = home.at(0)
        self.ceiling = ceiling
        self.margin = margin
        self.frame = Frame(self.home)
        self.fence = self._polygon(fence, "fence")
        self.zones: list[tuple[Point, ...]] = [self._polygon(z, "keep_out") for z in keep_out]
        if max(math.hypot(*p) for p in self.fence) > MAX_RADIUS_M:
            raise ConfigError(f"fence reaches more than {MAX_RADIUS_M} m from home")
        if not self.allows((0.0, 0.0)):
            raise ConfigError("home must be inside the fence and outside every keep_out zone")

    def _polygon(self, points: Sequence[Position], name: str) -> tuple[Point, ...]:
        if not 3 <= len(points) <= 200:
            raise ConfigError(f"{name} needs 3 to 200 corners")
        return tuple(self.frame.xy(p) for p in points)

    def add_zone(self, corners: Sequence[Position]) -> None:
        self.zones.append(self._polygon(corners, "keep_out"))

    def add_circle(self, centre: Position, radius: float) -> None:
        self.zones.append(circle(self.frame.xy(centre), radius))

    def breached(self, p: Position) -> str | None:
        """Why this position is out of bounds, or None. No margin: this is for real positions."""
        xy = self.frame.xy(p)
        if p.alt > self.ceiling:
            return f"above the {self.ceiling:g} m ceiling"
        if not inside(xy, self.fence):
            return "outside the fence"
        if any(inside(xy, z) for z in self.zones):
            return "inside a keep_out zone"
        return None

    def allows(self, xy: Point) -> bool:
        """True if a target is in bounds with margin to spare."""
        if not inside(xy, self.fence) or edge_distance(xy, self.fence) < self.margin:
            return False
        return not any(inside(xy, z) or edge_distance(xy, z) < self.margin for z in self.zones)

    def clear(self, a: Point, b: Point, slack: float = 0.0) -> bool:
        """True if the straight line from a to b keeps its margin. `a` may start inside the margin.

        `slack` gives back part of the margin, for a drone that is a little off its planned line.
        """
        if not self.allows(b) or not inside(a, self.fence) or any(inside(a, z) for z in self.zones):
            return False
        for polygon in (self.fence, *self.zones):
            gap = min(self.margin - slack, edge_distance(a, polygon)) - 1e-6
            if segment_distance(a, b, polygon) < gap:
                return False
        return True

    def route(self, start: Position, end: Position) -> list[Position]:
        """Shortest legal path from start to end, going round corners. Ends with `end`."""
        a, b = self.frame.xy(start), self.frame.xy(end)
        if not 0 <= end.alt <= self.ceiling:
            raise Refused(f"altitude {end.alt:g} m is outside 0 to {self.ceiling:g} m")
        if not self.allows(b):
            raise Refused("target is out of bounds")
        if self.clear(a, b):
            return [end]
        nodes = [a, b, *self._corners()]
        best = {0: 0.0}
        came: dict[int, int] = {}
        queue = [(math.dist(a, b), 0)]
        while queue:
            _, i = heapq.heappop(queue)
            if i == 1:
                path = [1]
                while (i := came[i]) != 0:
                    path.append(i)
                return [end if n == 1 else self.frame.position(nodes[n], end.alt) for n in reversed(path)]
            for j in range(1, len(nodes)):
                cost = best[i] + math.dist(nodes[i], nodes[j])
                if j != i and cost < best.get(j, math.inf) and self.clear(nodes[i], nodes[j]):
                    best[j], came[j] = cost, i
                    heapq.heappush(queue, (cost + math.dist(nodes[j], b), j))
        raise Refused("no way to reach the target without leaving the allowed area")

    def _corners(self) -> list[Point]:
        """Turning points just clear of every corner."""
        out = []
        reach = self.margin * 1.5
        for polygon in (self.fence, *self.zones):
            for corner in polygon:
                for i in range(8):
                    t = math.pi / 4 * i + math.pi / 8
                    p = (corner[0] + reach * math.cos(t), corner[1] + reach * math.sin(t))
                    if self.allows(p):
                        out.append(p)
        return out
