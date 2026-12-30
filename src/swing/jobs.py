"""What each kind of robot work needs, and the pattern it moves in.

A job names the abilities it depends on. Each ability lists its anchors: the things that
can provide it, best first. When one stops working, Swing moves to the next.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass

from .errors import ConfigError, did_you_mean
from .geo import Point, edge_distance, inside

Pattern = Callable[[tuple[Point, ...], float], list[Point]]


@dataclass(frozen=True, slots=True)
class Need:
    """An ability a job depends on."""

    ability: str
    anchors: tuple[str, ...]
    why: str
    essential: bool = True


@dataclass(frozen=True, slots=True)
class Job:
    """A kind of work: what it needs, how it moves, and what is still up to you."""

    name: str
    summary: str
    needs: tuple[Need, ...]
    pattern: Pattern
    alt: float  # metres
    speed: float  # metres per second
    spacing: float  # metres between passes
    watch: tuple[str, ...]  # what the builder still has to get right
    layered: bool = True  # may several drones do it at different heights?
    body: str = "air"  # or "ground"


def sweep(area: tuple[Point, ...], spacing: float) -> list[Point]:
    """Back and forth across the area, along its longer side."""
    xs, ys = [p[0] for p in area], [p[1] for p in area]
    turned = max(ys) - min(ys) > max(xs) - min(xs)
    shape = tuple((y, x) for x, y in area) if turned else area
    low, high = min(p[1] for p in shape), max(p[1] for p in shape)
    rows = max(1, math.ceil((high - low) / spacing))
    step = (high - low) / rows
    out: list[Point] = []
    for row in range(rows):
        y = low + step * (row + 0.5)
        cuts = sorted(
            x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            for (x1, y1), (x2, y2) in zip(shape, [*shape[1:], shape[0]], strict=True)
            if (y1 > y) != (y2 > y)
        )
        line: list[Point] = []
        for a, b in zip(cuts[::2], cuts[1::2], strict=True):
            n = max(1, math.ceil((b - a) / spacing))
            line += [(a + (b - a) * (i + 0.5) / n, y) for i in range(n)]
        out += line if row % 2 == 0 else line[::-1]
    return [(y, x) for x, y in out] if turned else out


def patrol(area: tuple[Point, ...], spacing: float) -> list[Point]:
    """Around the inside of the edge."""
    cx, cy = sum(p[0] for p in area) / len(area), sum(p[1] for p in area) / len(area)
    out: list[Point] = []
    for a, b in zip(area, [*area[1:], area[0]], strict=True):
        n = max(1, math.ceil(math.dist(a, b) / spacing))
        for i in range(n):
            x, y = a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n
            d = math.hypot(cx - x, cy - y) or 1.0
            inset = min(spacing / 4, d / 2)
            p = (x + (cx - x) / d * inset, y + (cy - y) / d * inset)
            if inside(p, area):
                out.append(p)
    return out


def drop(area: tuple[Point, ...], spacing: float) -> list[Point]:
    """One point: the middle of the area."""
    c = (sum(p[0] for p in area) / len(area), sum(p[1] for p in area) / len(area))
    if inside(c, area):
        return [c]
    points = sweep(area, spacing)
    return [max(points, key=lambda p: edge_distance(p, area))]


_IMAGE = Need("imaging", ("rgb_camera", "thermal_camera"), "to see what it is there to look at")
_BUMP = Need("ranging", ("lidar", "depth_camera"), "to notice what is in the way")
_CLOSE = Need("ranging", ("lidar", "sonar"), "to hold a safe gap when working close to a surface")

JOBS: dict[str, Job] = {
    j.name: j
    for j in (
        Job("inspection", "Look closely at a structure or a site", (_IMAGE,
            Need("zoom", ("zoom_camera",), "to read detail from a safe distance", False)),
            sweep, 25, 5, 15, ("Camera trigger and image storage", "Overlap between photos")),
        Job("mapping", "Photograph an area to build a map", (
            Need("imaging", ("mapping_camera", "rgb_camera"), "to take overlapping photos"),),
            sweep, 50, 8, 20, ("Photo overlap of 70% or more", "Tagging each photo with its position")),
        Job("security", "Patrol a perimeter you own", (
            Need("imaging", ("thermal_camera", "rgb_camera"), "to notice what changed"),
            Need("light", ("spotlight",), "to see and be seen at night", False)),
            patrol, 30, 6, 25, ("Privacy: film your own site, not the neighbours", "Who gets the alerts")),
        Job("cleaning", "Spray panels, roofs or fields", (
            _CLOSE, Need("spraying", ("sprayer", "backup_sprayer"), "to do the cleaning"),
            Need("imaging", ("rgb_camera",), "to check the result", False)),
            sweep, 4, 2, 4, ("Weight drops as the tank empties", "Spray drifts in wind", "Water near electronics"),
            layered=False),
        Job("delivery", "Carry a package to one spot", (
            _CLOSE, Need("release", ("winch", "gripper"), "to let go of the package")),
            drop, 30, 10, 20, ("Weight changes when the package is gone", "Nobody under the drop point"),
            layered=False),
        Job("search", "Cover ground fast to find someone", (
            Need("imaging", ("thermal_camera", "rgb_camera"), "to spot a person"),
            Need("speaker", ("speaker",), "to talk to them", False)),
            sweep, 35, 9, 30, ("Detection model tested on real footage", "Handing positions to rescuers")),
        Job("floor_cleaning", "Clean an indoor floor", (
            _BUMP, Need("cleaning", ("vacuum", "mop"), "to do the cleaning"),
            Need("imaging", ("rgb_camera",), "to tell a sock from a spill", False)),
            sweep, 0, 0.5, 0.5, ("Localization indoors: SLAM or beacons", "Stairs: a cliff sensor wired to the motors"),
            layered=False, body="ground"),
        Job("transport", "Move goods between stations", (
            _BUMP, Need("load", ("conveyor", "lift"), "to pick up a load"),
            Need("unload", ("conveyor", "lift"), "to set it down")),
            drop, 0, 1.2, 2, ("A certified safety scanner wired to the brakes", "Docking accuracy at each station"),
            layered=False, body="ground"),
    )
}  # fmt: skip


def register(job: Job) -> None:
    """Add your own kind of job, or replace a built-in one."""
    JOBS[job.name] = job


def find(name: str) -> Job:
    if name not in JOBS:
        raise ConfigError(f"unknown job {name!r}.{did_you_mean(name, JOBS)} Known jobs: {', '.join(sorted(JOBS))}")
    return JOBS[name]
