"""Ways to reach a vehicle: the simulator, or an autopilot over MAVLink."""

from __future__ import annotations

from ..errors import ConfigError
from ..geo import Position
from .base import Driver, Telemetry
from .ground import SimRover
from .sim import Faults, SimDrone

__all__ = ["Driver", "Faults", "SimDrone", "SimRover", "Telemetry", "open_driver"]


def open_driver(address: str, home: Position, ground: bool = False) -> Driver:
    """`sim`, or `mavlink:` and a port such as `mavlink:/dev/ttyACM0` or `mavlink:udpin:0.0.0.0:14550`."""
    if address == "sim":
        return SimRover(home) if ground else SimDrone(home)
    if address.startswith("mavlink:"):
        from .mavlink import MavlinkDriver  # needs the optional pymavlink

        return MavlinkDriver(address.removeprefix("mavlink:"), ground=ground)
    raise ConfigError(f"unknown driver {address!r}. Use sim or mavlink:<port>")
