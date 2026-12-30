from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest

from swing import simtime
from swing.config import Config, parse
from swing.drivers import SimDrone
from swing.geo import Frame, Position
from swing.robot import Robot

HOME = Position(42.7794, -96.9292)
FRAME = Frame(HOME)


def ll(*points: tuple[float, float]) -> list[list[float]]:
    """Metres from home to [lat, lon] lists."""
    return [[p.lat, p.lon] for p in (FRAME.position(xy, 0) for xy in points)]


def box(x1: float, y1: float, x2: float, y2: float) -> list[list[float]]:
    return ll((x1, y1), (x2, y1), (x2, y2), (x1, y2))


def mission(**changes: Any) -> dict[str, Any]:
    return {
        "name": "test",
        "job": "inspection",
        "home": [HOME.lat, HOME.lon],
        "fence": box(-60, -30, 60, 120),
        "area": box(-40, 20, 40, 80),
        "hardware": ["rgb_camera", "thermal_camera"],
        **changes,
    }


class Bench:
    """Flies a drone in the simulator and gives access to everything around it."""

    def __init__(self, folder: Path) -> None:
        self.folder = folder
        self.count = 0

    def drone(self, config: Config | None = None, sim: SimDrone | None = None, **options: Any) -> Robot:
        config = config or parse(mission())
        self.count += 1
        self.sim = sim or SimDrone(config.home)
        return Robot(config, driver=self.sim, log=self.folder / f"{self.count}.jsonl", **options)

    def fly(self, *args: Any, **options: Any) -> Any:
        return simtime.run(self.drone(*args, **options).run())


@pytest.fixture
def bench(tmp_path: Path) -> Bench:
    return Bench(tmp_path)
