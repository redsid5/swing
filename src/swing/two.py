"""Swing 2.0: for when one drone is no longer enough.

Set `level = 2` in swing.toml, or run `swing upgrade`. The same file, jobs, equipment and
drivers carry on working. Two things are added:

* A fleet shares one job. Each drone takes the next piece of work, and if one has to go
  home the others pick up what it left.
* Each drone's battery use is learned from its own flight logs.
"""

from __future__ import annotations

import asyncio
import json
import math
import statistics
import time
from collections.abc import Callable, Iterable
from dataclasses import dataclass, replace
from pathlib import Path

from .config import Config, Pad
from .drivers import Driver, open_driver
from .errors import ConfigError, PreflightError
from .geo import Position, circle, ground_distance
from .jobs import find
from .log import read
from .plan import PatternPlanner, Plan, Planner, Waypoint
from .robot import Pool, Report, Robot

STRETCHES = 3  # each drone gets its share in this many parts, so a fast one can do more
LAYER_M = 5.0  # height between drones
PAD_M = 5.0  # nobody flies over another drone's pad
PAD_GAP_M = 15.0
SLOWEST_BURN, FASTEST_BURN = 1 / 43_200, 1 / 180


@dataclass(frozen=True, slots=True)
class FleetReport:
    """How a fleet did: one report for each run, and the stops nobody reached."""

    runs: tuple[Report, ...]
    remaining: tuple[Waypoint, ...]

    @property
    def ok(self) -> bool:
        return not self.remaining

    @property
    def visited(self) -> int:
        return sum(f.visited for f in self.runs)


class Fleet:
    """Several drones on one job, each at its own height.

    `setup` is called with every new `Robot` before it flies: attach equipment there.
    """

    def __init__(
        self,
        config: Config,
        *,
        drivers: dict[str, Driver] | None = None,
        planner: Planner | None = None,
        setup: Callable[[Robot], None] | None = None,
        burn: float | None = None,
        logs: str | Path = "runs",
        log_key: bytes | None = None,
    ) -> None:
        if config.level != 2 or len(config.fleet) < 2:
            raise ConfigError("a fleet needs level = 2 and at least two [[fleet]] drones")
        if not config.job.layered:
            raise ConfigError(f"{config.job.name} is done at one height, so a fleet can't share it safely yet")
        names = [p.name for p in config.fleet]
        if len(set(names)) != len(names) or not all(n.replace("-", "").replace("_", "").isalnum() for n in names):
            raise ConfigError("fleet names must be different, using letters, numbers, - and _")
        top = config.alt + LAYER_M * (len(names) - 1)
        if top > config.limits.ceiling - 1:
            raise ConfigError(f"{len(names)} layers reach {top:g} m, too close to the ceiling")
        for i, a in enumerate(config.fleet):
            for b in config.fleet[i + 1 :]:
                if ground_distance(a.home, b.home) < PAD_GAP_M:
                    raise ConfigError(f"{a.name} and {b.name} need pads at least {PAD_GAP_M:g} m apart")
        self._config = config
        self._drivers = drivers or {p.name: open_driver(p.driver, p.home) for p in config.fleet}
        self._planner = planner or PatternPlanner()
        self._setup = setup
        self._burn = burn
        self._logs = Path(logs)
        self._log_key = log_key
        self._stamp = time.strftime("%Y%m%d-%H%M%S")

    async def plan(self) -> Plan:
        """One plan for everyone, kept clear of every pad."""
        config = replace(self._config, keep_out=(*self._config.keep_out, *self._pads(self._config.fleet)))
        first = replace(config, home=self._clear_home(config))
        return await self._planner.plan(first, first.site())

    async def run(self) -> FleetReport:
        waypoints = (await self.plan()).waypoints
        pool = Pool(waypoints, stretch=math.ceil(len(waypoints) / len(self._config.fleet) / STRETCHES))
        flights: list[Report] = []
        ready = list(enumerate(self._config.fleet))
        rounds = 0
        while ready and pool.left:
            rounds += 1
            before = len(pool.left)
            results = await asyncio.gather(*(self._fly(i, p, pool, rounds) for i, p in ready), return_exceptions=True)
            still = []
            for member, result in zip(ready, results, strict=True):
                if isinstance(result, Report):
                    flights.append(result)
                    if result.ok:
                        still.append(member)
                elif not isinstance(result, PreflightError):
                    raise result
            if rounds == 1 and not flights:
                raise next(r for r in results if isinstance(r, PreflightError))
            if len(pool.left) == before:
                break
            ready = still  # a drone that finished cleanly can go back for work someone else dropped
        return FleetReport(tuple(flights), pool.left)

    async def _fly(self, index: int, pad: Pad, pool: Pool, flight: int) -> Report:
        others = [p for p in self._config.fleet if p != pad]
        config = replace(
            self._config,
            name=pad.name,
            home=pad.home,
            driver=pad.driver,
            alt=self._config.alt + LAYER_M * index,
            keep_out=(*self._config.keep_out, *self._pads(others)),
        )
        drone = Robot(
            config,
            driver=self._drivers[pad.name],
            pool=pool,
            burn=self._burn,
            log=self._logs / f"{pad.name}-{self._stamp}-{flight}.jsonl",
            log_key=self._log_key,
        )
        if self._setup:
            self._setup(drone)
        return await drone.run()

    def _pads(self, pads: Iterable[Pad]) -> tuple[tuple[Position, ...], ...]:
        frame = self._config.site().frame
        return tuple(tuple(frame.position(c, 0) for c in circle(frame.xy(p.home), PAD_M)) for p in pads)

    def _clear_home(self, config: Config) -> Position:
        """A spot next to the first pad to measure routes from."""
        site = self._config.site()
        x, y = site.frame.xy(config.fleet[0].home)
        reach = PAD_M + config.limits.margin * 2 + 1
        spots = ((x + reach * math.cos(t), y + reach * math.sin(t)) for t in (i * math.pi / 8 for i in range(16)))
        for spot in spots:
            home = site.frame.position(spot, 0)
            try:
                replace(config, home=home).site()
            except ConfigError:
                continue
            return home
        raise ConfigError("the first pad has no clear space around it")


def learn(logs: Iterable[str | Path], key: bytes | None = None) -> float:
    """Battery used per second at work, from this robot's logs. Uses the middle one, plus 10%."""
    rates: list[float] = []
    for path in logs:
        flight = read(path, key)
        ground = find(flight.entries[0]["job"]).body == "ground"
        flying = [p for p in flight.track if ground or p["alt"] > 1]
        if len(flying) >= 2 and (seconds := flying[-1]["at"] - flying[0]["at"]) >= 60:
            rates.append((flying[0]["battery"] - flying[-1]["battery"]) / seconds)
    if not rates:
        raise ConfigError("no flight of a minute or more in those logs")
    return min(FASTEST_BURN, max(SLOWEST_BURN, statistics.median(rates) * 1.1))


def save_burn(path: str | Path, burn: float) -> None:
    Path(path).write_text(json.dumps({"battery_per_second": burn}) + "\n", encoding="utf-8")


def load_burn(path: str | Path) -> float | None:
    """The learned number if there is one and it makes sense."""
    try:
        burn = float(json.loads(Path(path).read_text(encoding="utf-8"))["battery_per_second"])
        return burn if SLOWEST_BURN <= burn <= FASTEST_BURN else None
    except (OSError, ValueError, KeyError, TypeError):
        return None
