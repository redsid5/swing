"""A small simulated wheeled robot that has to turn before it can drive."""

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
from .sim import Faults

TURN = 2.0  # radians per second


@dataclass
class SimRover:
    """Turns on the spot, then drives. `obstacles` are (x, y, radius) it doesn't know about."""

    home: Position
    battery: float = 1.0
    burn: float = 1 / 10_800
    noise: float = 0.02  # metres
    seed: int = 1
    obstacles: list[tuple[float, float, float]] = field(default_factory=list)
    faults: Faults = field(default_factory=lambda: Faults(wind=0.0))

    def __post_init__(self) -> None:
        self._frame = Frame(self.home)
        self._xy: Point = (0.0, 0.0)
        self._target: Point = (0.0, 0.0)
        self._heading = 0.0
        self._speed = 0.0
        self._moving = 0.0
        self._on = False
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
        self._step()
        return self._frame.position(self._xy, 0)

    def scan(self, reach: float = 2.0) -> list[tuple[Position, float]]:
        """What a lidar would report: obstacles with an edge inside `reach`."""
        self._step()
        return [
            (self._frame.position((x, y), 0), r)
            for x, y, r in self.obstacles
            if math.dist(self._xy, (x, y)) - r <= reach
        ]

    def telemetry(self) -> Telemetry:
        self._step()
        now = self._last
        if self.faults.link_lost and self._seen:
            then, old = self._seen
            return Telemetry(
                old.position, now - then, old.battery, old.gps_ok, None, old.speed, 0.0, old.armed, old.landed
            )
        x, y = (v + self._random.gauss(0, self.noise) for v in self._xy)
        t = Telemetry(
            position=self._frame.position((x, y), 0),
            age=0.0,
            battery=self.battery,
            gps_ok=not self.faults.gps_lost,
            satellites=None,
            speed=self._moving,
            wind=0.0,
            armed=self._on,
            landed=not self._on,
        )
        self._seen = (now, t)
        return t

    async def takeoff(self, alt: float) -> None:
        self._listen()
        self._on, self._target = True, self._xy

    async def goto(self, target: Position, speed: float) -> None:
        self._listen()
        if not self._on:
            raise DriverError("motors are off")
        self._target, self._speed = self._frame.xy(target), speed

    async def hold(self) -> None:
        self._listen()
        self._target = self._xy

    async def return_home(self) -> None:
        raise DriverError("this robot has no return of its own")

    async def land(self) -> None:
        self._listen()
        self._on, self._moving = False, 0.0

    def _listen(self) -> None:
        self._step()
        if self.faults.ignore_commands:
            raise DriverError("robot did not answer")

    def _step(self) -> None:
        with self._lock:
            now = self._clock()
            while self._last < now - 1e-9:
                self._tick(min(0.05, now - self._last))
                self._last = min(now, self._last + 0.05)

    def _tick(self, dt: float) -> None:
        if not self._on:
            return
        dx, dy = self._target[0] - self._xy[0], self._target[1] - self._xy[1]
        left = math.hypot(dx, dy)
        self._moving = 0.0
        if left > 0.01:
            turn = (math.atan2(dy, dx) - self._heading + math.pi) % (2 * math.pi) - math.pi
            self._heading += math.copysign(min(abs(turn), TURN * dt), turn)
            if abs(turn) < 0.1:
                move = min(left, self._speed * dt)
                self._xy = (self._xy[0] + dx / left * move, self._xy[1] + dy / left * move)
                self._moving = move / dt
        self.battery = max(0.0, self.battery - (self.burn * (1 + self._moving) + self.faults.battery_leak) * dt)
        if self.battery == 0:
            self._on, self._moving = False, 0.0
