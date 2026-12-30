"""The one interface a vehicle has to provide."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol, runtime_checkable

from ..geo import Position


@dataclass(frozen=True, slots=True)
class Telemetry:
    """The latest state of the vehicle."""

    position: Position
    age: float  # seconds since the vehicle last reported
    battery: float  # 0 to 1
    gps_ok: bool  # the position can be trusted, however it is measured
    satellites: int | None  # None if the position doesn't come from satellites
    speed: float  # metres per second over ground
    wind: float  # metres per second, 0 if the vehicle can't tell
    armed: bool
    landed: bool
    taken_over: bool = False  # a person or the autopilot changed the flight mode


@runtime_checkable
class Driver(Protocol):
    """Connects Swing to a vehicle.

    Movement calls start a move and return once the vehicle has accepted it. Raise
    `DriverError` if it hasn't. `telemetry` returns at once with the newest data.

    On the ground, `takeoff` means get ready to drive, `land` means stop here and switch
    the motors off, and `landed` is true whenever the motors are off.
    """

    async def connect(self) -> None: ...
    async def close(self) -> None: ...
    def telemetry(self) -> Telemetry: ...
    async def takeoff(self, alt: float) -> None: ...
    async def goto(self, target: Position, speed: float) -> None: ...
    async def hold(self) -> None: ...
    async def return_home(self) -> None: ...
    async def land(self) -> None: ...
