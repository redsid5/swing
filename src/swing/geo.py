"""Positions and flat-earth geometry.

Everything is projected onto a plane around home. The error is a few centimetres at
the distances a small drone flies, and `Site` refuses areas wide enough for it to matter.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

EARTH_M = 6_371_008.8

Point = tuple[float, float]  # metres east, metres north


@dataclass(frozen=True, slots=True)
class Position:
    """Latitude and longitude in degrees, altitude in metres above home."""

    lat: float
    lon: float
    alt: float = 0.0

    def __post_init__(self) -> None:
        if not all(math.isfinite(v) for v in (self.lat, self.lon, self.alt)):
            raise ValueError("position must be finite numbers")
        if abs(self.lat) > 85 or abs(self.lon) > 180:
            raise ValueError(f"position out of range: {self.lat}, {self.lon}")

    def at(self, alt: float) -> Position:
        return Position(self.lat, self.lon, alt)


class Frame:
    """Converts between GPS positions and metres around an origin."""

    def __init__(self, origin: Position) -> None:
        self.origin = origin
        self._north = math.radians(1) * EARTH_M
        self._east = self._north * math.cos(math.radians(origin.lat))

    def xy(self, p: Position) -> Point:
        dlon = (p.lon - self.origin.lon + 180) % 360 - 180
        return dlon * self._east, (p.lat - self.origin.lat) * self._north

    def position(self, xy: Point, alt: float) -> Position:
        lon = (self.origin.lon + xy[0] / self._east + 180) % 360 - 180
        return Position(self.origin.lat + xy[1] / self._north, lon, alt)


def distance(a: Position, b: Position) -> float:
    """Straight-line distance in metres, altitude included."""
    x, y = Frame(a).xy(b)
    return math.hypot(x, y, b.alt - a.alt)


def ground_distance(a: Position, b: Position) -> float:
    return math.hypot(*Frame(a).xy(b))


def inside(p: Point, polygon: Sequence[Point]) -> bool:
    """Even-odd test. Points exactly on an edge may go either way."""
    x, y = p
    result = False
    for (x1, y1), (x2, y2) in zip(polygon, [*polygon[1:], polygon[0]], strict=True):
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            result = not result
    return result


def edge_distance(p: Point, polygon: Sequence[Point]) -> float:
    """Metres from a point to the nearest edge."""
    ends = [*polygon[1:], polygon[0]]
    return min(_to_segment(p, a, b) for a, b in zip(polygon, ends, strict=True))


def segment_distance(a: Point, b: Point, polygon: Sequence[Point]) -> float:
    """Metres between a segment and the polygon's edges. Zero if they touch."""
    best = math.inf
    for c, d in zip(polygon, [*polygon[1:], polygon[0]], strict=True):
        if _crosses(a, b, c, d):
            return 0.0
        best = min(best, _to_segment(a, c, d), _to_segment(b, c, d), _to_segment(c, a, b), _to_segment(d, a, b))
    return best


def circle(centre: Point, radius: float, sides: int = 12) -> tuple[Point, ...]:
    """A polygon that fully contains the circle."""
    r = radius / math.cos(math.pi / sides)
    turns = (2 * math.pi * i / sides for i in range(sides))
    return tuple((centre[0] + r * math.cos(t), centre[1] + r * math.sin(t)) for t in turns)


def _to_segment(p: Point, a: Point, b: Point) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = dx * dx + dy * dy
    t = 0.0 if length == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _crosses(a: Point, b: Point, c: Point, d: Point) -> bool:
    def side(p: Point, q: Point, r: Point) -> float:
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    return side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0
