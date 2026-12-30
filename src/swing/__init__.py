"""Swing: say what your robot is for, and get the software for it.

import swing

report = swing.run("swing.toml")
"""

from __future__ import annotations

import asyncio
from collections.abc import Callable
from pathlib import Path

from . import simtime
from .config import Config, Limits, load
from .drivers import Driver, Telemetry
from .errors import ConfigError, DriverError, PreflightError, Refused, SwingError
from .geo import Position
from .jobs import Job, Need, register
from .link import Gate, Key, Remote
from .plan import AIPlanner, Ask
from .robot import Report, Robot
from .two import Fleet, FleetReport, load_burn

__version__ = "0.1.0"
__all__ = [
    "AIPlanner",
    "Config",
    "ConfigError",
    "Driver",
    "DriverError",
    "Fleet",
    "FleetReport",
    "Gate",
    "Job",
    "Key",
    "Limits",
    "Need",
    "Position",
    "PreflightError",
    "Refused",
    "Remote",
    "Report",
    "Robot",
    "SwingError",
    "Telemetry",
    "fly",
    "load",
    "register",
]  # fmt: skip


def run(
    mission: str | Path | Config,
    *,
    setup: Callable[[Robot], None] | None = None,
    ai: Ask | None = None,
    log_key: bytes | None = None,
) -> Report | FleetReport:
    """Run a mission from start to finish.

    `setup` gets each robot before it moves, to attach equipment. `ai` is a function that
    sends a prompt to a language model and returns the text.
    """
    config = mission if isinstance(mission, Config) else load(mission)
    burn = None
    if config.level == 2 and not isinstance(mission, Config):
        burn = load_burn(Path(mission).with_suffix(".learned.json"))
    planner = AIPlanner(ai) if ai else None

    async def go() -> Report | FleetReport:
        if config.fleet:
            return await Fleet(config, planner=planner, setup=setup, burn=burn, log_key=log_key).run()
        robot = Robot(config, planner=planner, burn=burn, log_key=log_key)
        if setup:
            setup(robot)
        return await robot.run()

    drivers = {p.driver for p in config.fleet} or {config.driver}
    return simtime.run(go()) if drivers == {"sim"} else asyncio.run(go())
