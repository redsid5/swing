"""The safety layer. Every move and every telemetry update goes through here.

The guard knows nothing about jobs or AI. It can only make a flight end sooner: once it
has asked for a return or a landing, nothing can lower that again.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import IntEnum

from .config import Limits
from .drivers.base import Telemetry
from .errors import Refused
from .geo import Position, ground_distance
from .site import Site

DEFAULT_BURN = 1 / 900  # battery per second, until this drone's own number is known
GROUND_BURN = 1 / 7200
DESCENT = 0.7  # metres per second, on the slow side
STALE_S = 3.0
NO_GPS_S = 2.0
BREACH_S = 0.6


class Action(IntEnum):
    """What to do, from mildest to most urgent."""

    FLY = 0
    RETURN = 1
    LAND = 2


@dataclass(frozen=True, slots=True)
class Alarm:
    action: Action
    reason: str


class Guard:
    """`ground` robots stop where they are when in doubt: driving home blind would be worse."""

    def __init__(
        self,
        site: Site,
        limits: Limits,
        speed: float,
        burn: float = DEFAULT_BURN,
        precision: float = 1.5,
        ground: bool = False,
    ) -> None:
        self._blind = Action.LAND if ground else Action.RETURN
        self._slack = min(precision * 4 / 3, site.margin * 2 / 3)  # turning early and position noise
        self.site = site
        self.limits = limits
        self.speed = speed
        self.burn = burn
        self._since: dict[str, float] = {}
        self._recent: deque[tuple[float, float]] = deque()  # time and battery, last half minute
        self._slow = False

    def check_move(self, start: Position, target: Position, speed: float) -> None:
        """Raise `Refused` unless the straight line to `target` is legal."""
        if not 0 < speed <= self.limits.speed:
            raise Refused(f"speed {speed:g} m/s is over the limit")
        if not 0 <= target.alt <= self.limits.ceiling:
            raise Refused(f"altitude {target.alt:g} m is outside 0 to {self.limits.ceiling:g} m")
        if not self.site.clear(self.site.frame.xy(start), self.site.frame.xy(target), self._slack):
            raise Refused("that line leaves the allowed area")

    def pace(self, wind: float) -> float:
        """How much of the planned speed to use. Slows down in strong wind."""
        share = wind / self.limits.wind
        self._slow = share > (0.5 if self._slow else 0.6)
        return 0.6 if self._slow else 1.0

    def trip_home(self, position: Position) -> float:
        """Battery needed to get home from here and land, with half as much again."""
        seconds = ground_distance(position, self.site.home) / (self.speed * 0.6) + position.alt / DESCENT
        return seconds * self.burn * 1.5

    def judge(self, t: Telemetry, now: float) -> Alarm | None:
        """Look at the newest telemetry and say if the flight has to end."""
        if t.age > STALE_S:
            return Alarm(self._blind, "no news from the vehicle")
        if t.landed:
            return None
        self._measure(t, now)
        if t.battery <= self.limits.critical:
            return Alarm(Action.LAND, f"battery at {t.battery:.0%}")
        few = t.satellites is not None and t.satellites < self.limits.satellites
        if self._lasting("gps", not t.gps_ok or few, now, NO_GPS_S):
            return Alarm(Action.LAND, "position lost" if t.satellites is None else "GPS lost")
        breach = self.site.breached(t.position) if t.gps_ok else None
        if self._lasting("breach", breach is not None, now, BREACH_S):
            return Alarm(self._blind, breach or "out of bounds")
        needed = max(self.limits.reserve, self.limits.critical + self.trip_home(t.position))
        if t.battery <= needed:
            return Alarm(Action.RETURN, f"battery at {t.battery:.0%}, {min(needed, 1):.0%} kept for the trip home")
        if self._lasting("wind", t.wind > self.limits.wind, now, 3.0):
            return Alarm(Action.RETURN, f"wind at {t.wind:.0f} m/s")
        return None

    def _measure(self, t: Telemetry, now: float) -> None:
        """If this battery drains faster than expected, plan the trip home with the worse number."""
        self._recent.append((now, t.battery))
        while now - self._recent[0][0] > 30:
            self._recent.popleft()
        started, battery = self._recent[0]
        if now - started > 15:
            self.burn = max(self.burn, (battery - t.battery) / (now - started))

    def _lasting(self, name: str, bad: bool, now: float, seconds: float) -> bool:
        if not bad:
            self._since.pop(name, None)
            return False
        return now - self._since.setdefault(name, now) >= seconds
