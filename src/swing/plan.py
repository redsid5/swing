"""Turns a job into waypoints, by pattern or by asking an AI model.

The model only ever proposes. Its answer is parsed as plain data, checked against the
site, and thrown away in favour of the built-in pattern if anything is off.
"""

from __future__ import annotations

import asyncio
import inspect
import json
import math
from collections.abc import Awaitable, Callable
from dataclasses import dataclass
from typing import Any, Protocol

from .config import Config
from .errors import PreflightError, Refused
from .geo import Position, inside
from .site import Site
from .tasks import order

MAX_WAYPOINTS = 2000
MAX_ANSWER = 200_000


@dataclass(frozen=True, slots=True)
class Waypoint:
    position: Position
    act: bool = True  # use the job's equipment here
    do: str | None = None  # just this ability, or all of them


@dataclass(frozen=True, slots=True)
class Plan:
    waypoints: tuple[Waypoint, ...]
    source: str
    notes: tuple[str, ...] = ()


class Planner(Protocol):
    async def plan(self, config: Config, site: Site) -> Plan: ...


class PatternPlanner:
    """Uses the job's own pattern. Needs no network and always gives the same answer."""

    async def plan(self, config: Config, site: Site) -> Plan:
        if config.tasks:
            return _task_plan(config, site)
        area = tuple(site.frame.xy(p) for p in config.area)
        points = config.job.pattern(area, config.spacing)
        kept = [p for p in points if site.allows(p) and _reachable(site, p, config.alt)]
        if len(kept) > MAX_WAYPOINTS:
            raise PreflightError([f"{len(kept)} waypoints is too many. Raise spacing or split the area"])
        left_out = len(points) - len(kept)
        notes = (f"{left_out} points left out: too close to an edge or a keep_out zone",) if left_out else ()
        return Plan(tuple(Waypoint(site.frame.position(p, config.alt)) for p in kept), "pattern", notes)


def _task_plan(config: Config, site: Site) -> Plan:
    """Every task has to be possible. Leaving one out could strand a load."""
    tasks = order(config.tasks, config.home)
    if stuck := [t.name for t in tasks if not _reachable(site, site.frame.xy(t.at), config.alt)]:
        raise PreflightError([f"no way to reach {name}" for name in stuck])
    return Plan(tuple(Waypoint(t.at.at(config.alt), do=t.do) for t in tasks), "tasks")


def _reachable(site: Site, point: tuple[float, float], alt: float) -> bool:
    try:
        site.route(site.home, site.frame.position(point, alt))
    except Refused:
        return False
    return True


Ask = Callable[[str], str | Awaitable[str]]


class AIPlanner:
    """Asks any language model for a plan. `ask` takes a prompt and returns the reply text."""

    def __init__(self, ask: Ask, attempts: int = 2, timeout: float = 60) -> None:
        self._ask = ask
        self._attempts = attempts
        self._timeout = timeout

    async def plan(self, config: Config, site: Site) -> Plan:
        if config.tasks:  # the order is a solved problem, no guessing needed
            return _task_plan(config, site)
        prompt = self._prompt(config, site)
        problem = ""
        for _ in range(self._attempts):
            try:
                async with asyncio.timeout(self._timeout):
                    answer = await self._call(prompt + problem)
                return read_plan(answer, config, site)
            except Refused as e:
                problem = f"\n\nYour last answer was refused: {e}. Send a corrected one."
            except Exception as e:  # any model or network failure must not stop the mission
                problem = f"\n\nYour last answer failed: {type(e).__name__}."
        fallback = await PatternPlanner().plan(config, site)
        note = "AI plan not used:" + problem.split(":", 1)[-1].removesuffix(" Send a corrected one.")
        return Plan(fallback.waypoints, "pattern", (*fallback.notes, note))

    async def _call(self, prompt: str) -> str:
        if inspect.iscoroutinefunction(self._ask):
            answer = await self._ask(prompt)
        else:
            answer = await asyncio.to_thread(self._ask, prompt)
            if inspect.isawaitable(answer):
                answer = await answer
        if not isinstance(answer, str):
            raise TypeError("the model function must return text")
        return answer

    def _prompt(self, config: Config, site: Site) -> str:
        def corners(shape: tuple[tuple[float, float], ...]) -> list[list[float]]:
            return [[round(x, 1), round(y, 1)] for x, y in shape]

        robot = "ground robot" if config.ground else "drone"
        facts = {
            "job": config.job.summary,
            "goal": config.goal or config.job.summary,
            "work_area": corners(tuple(site.frame.xy(p) for p in config.area)),
            "fence": corners(site.fence),
            "keep_out": [corners(z) for z in site.zones],
            "margin_m": site.margin,
            "usual_height_m": config.alt,
            "max_height_m": 0 if config.ground else config.limits.ceiling,
            "usual_spacing_m": config.spacing,
        }
        return (
            f"Plan waypoints for a {robot}. Coordinates are metres east and north of home, which is [0, 0]. "
            "Stay inside the fence and out of every keep_out zone by at least margin_m. "
            f"The {robot} starts and returns by itself, so list only the working waypoints, "
            f"in flying order, at most 300.\n\n{json.dumps(facts)}\n\n"
            'Reply with JSON only: {"waypoints": [{"x": 0.0, "y": 0.0, "alt": 0.0, "act": true}]}. '
            '"act" is true where it should use its equipment.'
        )


def read_plan(answer: str, config: Config, site: Site) -> Plan:
    """Parse and check a model's answer. Raises `Refused` with a reason the model can act on."""
    if len(answer) > MAX_ANSWER:
        raise Refused("the answer is too long")
    try:
        data = json.loads(answer[answer.index("{") : answer.rindex("}") + 1])
    except (ValueError, RecursionError) as e:
        raise Refused("the answer is not valid JSON") from e
    items = data.get("waypoints")
    if not isinstance(items, list) or not 1 <= len(items) <= MAX_WAYPOINTS:
        raise Refused(f"waypoints must be a list of 1 to {MAX_WAYPOINTS}")
    out = []
    for i, item in enumerate(items, 1):
        if not isinstance(item, dict) or not {"x", "y", "alt"} <= set(item) <= {"x", "y", "alt", "act"}:
            raise Refused(f"waypoint {i} must have x, y, alt and act only")
        xy, alt, act = (_metres(item["x"], i), _metres(item["y"], i)), _metres(item["alt"], i), item.get("act", True)
        if not isinstance(act, bool):
            raise Refused(f"waypoint {i}: act must be true or false")
        low, high = (0.0, 0.0) if config.ground else (1.0, config.limits.ceiling)
        if not low <= alt <= high:
            raise Refused(f"waypoint {i}: height must be from {low:g} to {high:g} m")
        if not site.allows(xy) or not _reachable(site, xy, alt):
            raise Refused(f"waypoint {i} is out of bounds")
        if act and not inside(xy, tuple(site.frame.xy(p) for p in config.area)):
            raise Refused(f"waypoint {i} uses equipment outside the work area")
        out.append(Waypoint(site.frame.position(xy, alt), act))
    return Plan(tuple(out), "ai")


def _metres(value: Any, index: int) -> float:
    if isinstance(value, bool) or not isinstance(value, int | float) or not math.isfinite(value) or abs(value) > 1e5:
        raise Refused(f"waypoint {index} has a value that is not a sensible number")
    return float(value)
