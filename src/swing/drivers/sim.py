"""A small simulated quadcopter with faults you can switch on."""

from __future__ import annotations

import asyncio
import math
import random
import threading
from collections.abc import Callable
from dataclasses import dataclass, field

from ..errors import DriverError
from ..geo import Frame, Point, Position
from .base import Telemetry

CLIMB = 2.5  # metres per second


@dataclass
class Faults:
    """Change these while flying to see what Swing does."""

    link_lost: bool = False
    gps_lost: bool = False
    wind: float = 2.0
    battery_leak: float = 0.0  # extra battery per second
    ignore_commands: bool = False


@dataclass
class SimDrone:
    """Flies in straight lines, drains its battery and reports noisy GPS."""

    home: Position
    battery: float = 1.0
    burn: float = 1 / 1500  # battery per second in calm air
    noise: float = 0.3  # metres
    seed: int = 1
    faults: Faults = field(default_factory=Faults)

    def __post_init__(self) -> None:
        self._frame = Frame(self.home)
        self._xy: Point = (0.0, 0.0)
        self._alt = 0.0
        self._target: Point = (0.0, 0.0)
        self._target_alt = 0.0
        self._speed = 0.0
        self._moving = 0.0
        self._armed = False
        self._returning = False
        self._clock: Callable[[], float] = lambda: self._last
        self._lock = threading.Lock()  # your own code may ask from another thread
        self._last = 0.0
        self._seen: tuple[float, Telemetry] | None = None
        self._random = random.Random(self.seed)

    async def connect(self) -> None:
        self._clock = asyncio.get_running_loop().time
        self._last = self._clock()

    async def close(self) -> None:
        pass

    @property
    def truth(self) -> Position:
        """Where it really is, without GPS noise."""
        self._step()
        return self._frame.position(self._xy, self._alt)

    def telemetry(self) -> Telemetry:
        self._step()
        now = self._last
        if self.faults.link_lost and self._seen:
            then, old = self._seen
            return Telemetry(old.position, now - then, old.battery, old.gps_ok, old.satellites,
                             old.speed, old.wind, old.armed, old.landed)  # fmt: skip
        n = [self._random.gauss(0, self.noise) if self._armed else 0.0 for _ in range(2)]
        t = Telemetry(
            position=self._frame.position((self._xy[0] + n[0], self._xy[1] + n[1]), self._alt),
            age=0.0,
            battery=self.battery,
            gps_ok=not self.faults.gps_lost,
            satellites=0 if self.faults.gps_lost else 14,
            speed=self._moving,
            wind=self.faults.wind,
            armed=self._armed,
            landed=self._alt <= 0.05,
        )
        self._seen = (now, t)
        return t

    async def takeoff(self, alt: float) -> None:
        self._listen()
        self._armed = True
        self._target, self._target_alt = self._xy, alt

    async def goto(self, target: Position, speed: float) -> None:
        self._listen()
        if not self._armed:
            raise DriverError("not armed")
        self._target, self._target_alt, self._speed = self._frame.xy(target), target.alt, speed

    async def hold(self) -> None:
        self._listen()
        self._target, self._target_alt = self._xy, self._alt

    async def return_home(self) -> None:
        self._listen()
        self._target, self._target_alt, self._speed, self._returning = (0.0, 0.0), self._alt, 8.0, True

    async def land(self) -> None:
        self._listen()
        self._target, self._target_alt = self._xy, 0.0

    def _listen(self) -> None:
        self._step()
        if self.faults.ignore_commands:
            raise DriverError("vehicle did not answer")
        self._returning = False

    def _step(self) -> None:
        with self._lock:
            now = self._clock()
            while self._last < now - 1e-9:
                self._tick(min(0.1, now - self._last))
                self._last = min(now, self._last + 0.1)

    def _tick(self, dt: float) -> None:
        if not self._armed:
            return
        dx, dy = self._target[0] - self._xy[0], self._target[1] - self._xy[1]
        left = math.hypot(dx, dy)
        move = min(left, self._speed * dt)
        if left > 0:
            self._xy = (self._xy[0] + dx / left * move, self._xy[1] + dy / left * move)
        self._moving = move / dt if dt else 0.0
        climb = self._target_alt - self._alt
        self._alt += math.copysign(min(abs(climb), CLIMB * dt), climb)
        effort = 1 + 0.02 * self._moving + 0.04 * self.faults.wind
        self.battery = max(0.0, self.battery - (self.burn * effort + self.faults.battery_leak) * dt)
        if self._returning and left < 0.5:
            self._target_alt = 0.0
        if self.battery == 0:
            self._target_alt = 0.0
        if self._target_alt == 0 and self._alt <= 0.01:
            self._armed, self._alt, self._moving = False, 0.0, 0.0
