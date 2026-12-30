"""Reads swing.toml. Unknown keys are errors, so a typo can't quietly turn off a limit."""

from __future__ import annotations

import math
import tomllib
from collections.abc import Callable
from dataclasses import dataclass, field, fields
from pathlib import Path
from typing import Any, TypeVar

from .errors import ConfigError, did_you_mean
from .geo import Frame, Position
from .jobs import Job, find
from .site import Site
from .tasks import Task, check

T = TypeVar("T")
LOCAL = Frame(Position(0, 0))  # local maps are measured from here


@dataclass(frozen=True, slots=True)
class Limits:
    """The rules nothing can override, the AI planner included."""

    ceiling: float = 60.0  # metres above home
    speed: float = 12.0  # metres per second
    wind: float = 10.0  # metres per second
    reserve: float = 0.25  # battery kept back for the trip home
    critical: float = 0.10  # land right here below this
    satellites: int = 8
    margin: float = 3.0  # metres from any edge

    def __post_init__(self) -> None:
        ranges = {
            "ceiling": (2, 500), "speed": (0.1, 30), "wind": (1, 25), "reserve": (0.15, 0.9),
            "critical": (0.05, 0.5), "satellites": (5, 40), "margin": (0.1, 50),
        }  # fmt: skip
        for name, (low, high) in ranges.items():
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, int | float) or not low <= value <= high:
                raise ConfigError(f"limits.{name} must be from {low} to {high}")
        if self.critical >= self.reserve:
            raise ConfigError("limits.critical must be lower than limits.reserve")


@dataclass(frozen=True, slots=True)
class Pad:
    """One drone in a fleet (Swing 2.0)."""

    name: str
    home: Position
    driver: str


@dataclass(frozen=True, slots=True)
class Config:
    """A checked mission: what the robot is for, where it may go, and its limits."""

    name: str
    job: Job
    home: Position
    fence: tuple[Position, ...]
    area: tuple[Position, ...]
    goal: str = ""
    keep_out: tuple[tuple[Position, ...], ...] = ()
    hardware: tuple[str, ...] = ()
    driver: str = "sim"
    level: int = 1
    alt: float = 0.0
    speed: float = 0.0
    spacing: float = 0.0
    limits: Limits = field(default_factory=Limits)
    fleet: tuple[Pad, ...] = ()
    tasks: tuple[Task, ...] = ()
    units: str = "gps"  # or "metres", for a local map such as a building

    @property
    def ground(self) -> bool:
        return self.job.body == "ground"

    @property
    def precision(self) -> float:
        """How close counts as there, in metres."""
        return 0.1 if self.units == "metres" else 1.5

    def site(self) -> Site:
        """A fresh copy, so zones added in flight don't leak into the next one."""
        return Site(self.home, self.fence, self.limits.ceiling, self.keep_out, self.limits.margin)


def load(path: str | Path) -> Config:
    """Read and check a mission file. Raises `ConfigError` with the reason if anything is wrong."""
    path = Path(path)
    try:
        if path.stat().st_size > 1_000_000:
            raise ConfigError(f"{path} is too large")
        data = tomllib.loads(path.read_text(encoding="utf-8-sig"))
    except FileNotFoundError as e:
        raise ConfigError(f"there is no {path}. To start a project: swing new my-robot") from e
    except (OSError, UnicodeDecodeError, tomllib.TOMLDecodeError) as e:
        raise ConfigError(f"cannot read {path}: {e}") from e
    return parse(data)


def parse(data: dict[str, Any]) -> Config:
    data = dict(data)
    for key in ("name", "job", "home", "fence"):
        if key not in data:
            raise ConfigError(f"missing {key!r}")
    job = find(_typed(data.pop("job"), str, "job"))
    ground = job.body == "ground"
    units = data.get("units", "gps")
    if units not in ("gps", "metres") or (units == "metres" and not ground):
        raise ConfigError('units must be "gps", or "metres" for a ground robot on a local map')
    read = _local if units == "metres" else _position

    def corners(value: Any, name: str) -> tuple[Position, ...]:
        if not isinstance(value, list) or not 3 <= len(value) <= 200:
            raise ConfigError(f"{name} must be a list of 3 to 200 corners")
        return tuple(read(p, name) for p in value)

    limits = _limits(data.pop("limits", {}), units)
    fence = corners(data.pop("fence"), "fence")
    hardware = _typed(data.pop("hardware", []), list, "hardware")
    config = _section(
        Config,
        {
            "alt": 0.0 if ground else min(job.alt, limits.ceiling - 1),
            "speed": min(job.speed, limits.speed),
            "spacing": job.spacing,
            **data,
            "job": job,
            "home": read(data.pop("home"), "home"),
            "fence": fence,
            "area": corners(data.pop("area"), "area") if "area" in data else fence,
            "keep_out": tuple(corners(z, "keep_out") for z in _typed(data.pop("keep_out", []), list, "keep_out")),
            "hardware": tuple(_typed(h, str, "hardware") for h in hardware),
            "limits": limits,
            "fleet": tuple(_pad(p, i) for i, p in enumerate(_typed(data.pop("fleet", []), list, "fleet"))),
            "tasks": tuple(_task(t, i, read) for i, t in enumerate(_typed(data.pop("tasks", []), list, "tasks"))),
        },
        "swing.toml",
    )
    for key in ("name", "goal", "driver"):
        _typed(getattr(config, key), str, key)
    if not 1 <= len(config.name) <= 100 or not config.name.isprintable():
        raise ConfigError("name must be 1 to 100 ordinary characters")
    if len(config.goal) > 2000:
        raise ConfigError("goal is limited to 2000 characters")
    heights = (0, 0) if ground else (0.5, limits.ceiling)
    for key, (least, most) in {"alt": heights, "speed": (0.1, limits.speed), "spacing": (0.1, 1000)}.items():
        if not least <= _number(getattr(config, key), key) <= most:
            raise ConfigError(f"{key} must be from {least:g} to {most:g}")
    if config.level not in (1, 2):
        raise ConfigError("level must be 1 or 2")
    if config.fleet and config.level != 2:
        raise ConfigError("a fleet needs level = 2. Run: swing upgrade")
    if units == "metres" and config.driver.startswith("mavlink"):
        raise ConfigError("the MAVLink driver works with GPS positions, not a local map")
    if config.fleet and config.tasks:
        raise ConfigError("a fleet can't share tasks yet, only an area")
    check(config.tasks, {need.ability for need in job.needs})
    config.site()  # checks the shapes
    return config


def _limits(data: Any, units: str) -> Limits:
    small = {"margin": 0.3, "speed": 1.5} if units == "metres" else {}
    limits = _section(Limits, {**small, **data} if isinstance(data, dict) else data, "limits")
    if units == "gps" and limits.margin < 2:
        raise ConfigError("limits.margin must be 2 or more with GPS, which can be off by that much")
    return limits


def _section(kind: type[T], data: Any, name: str) -> T:
    if not isinstance(data, dict):
        raise ConfigError(f"{name} must be a table")
    known = {f.name for f in fields(kind)}  # type: ignore[arg-type]
    if unknown := sorted(set(data) - known):
        hint = did_you_mean(unknown[0], known)
        raise ConfigError(f"unknown setting in {name}: {', '.join(unknown)}.{hint}")
    return kind(**data)


def _pad(data: Any, index: int) -> Pad:
    if not isinstance(data, dict) or not {"name", "home"} <= set(data) <= {"name", "home", "driver"}:
        raise ConfigError(f"fleet drone {index + 1} needs name and home, and may have driver")
    return Pad(
        _typed(data["name"], str, "fleet.name"),
        _position(data["home"], "fleet.home"),
        _typed(data.get("driver", "sim"), str, "fleet.driver"),
    )


def _task(data: Any, index: int, read: Callable[[Any, str], Position]) -> Task:
    where = f"task {index + 1}"
    if not isinstance(data, dict) or not {"name", "at", "do"} <= set(data) <= {"name", "at", "do", "after", "priority"}:
        raise ConfigError(f"{where} needs name, at and do, and may have after and priority")
    after = _typed(data.get("after", []), list, f"{where} after")
    return Task(
        _typed(data["name"], str, f"{where} name"),
        read(data["at"], f"{where} at"),
        _typed(data["do"], str, f"{where} do"),
        tuple(_typed(a, str, f"{where} after") for a in after),
        _number(data.get("priority", 0), f"{where} priority"),
    )


def _typed(value: Any, kind: type[T], name: str) -> T:
    if not isinstance(value, kind):
        raise ConfigError(f"{name} must be a {kind.__name__}")
    return value


def _number(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, int | float) or not math.isfinite(value):
        raise ConfigError(f"{name} must be a number")
    return float(value)


def _position(value: Any, name: str) -> Position:
    if not isinstance(value, list) or len(value) != 2:
        raise ConfigError(f"{name} must be [latitude, longitude]")
    try:
        return Position(_number(value[0], name), _number(value[1], name))
    except ValueError as e:
        raise ConfigError(f"{name}: {e}") from e


def _local(value: Any, name: str) -> Position:
    """Metres on a local map, stored as degrees around 0, 0 so everything else works the same."""
    if not isinstance(value, list) or len(value) != 2:
        raise ConfigError(f"{name} must be [x, y] in metres")
    x, y = _number(value[0], name), _number(value[1], name)
    if max(abs(x), abs(y)) > 10_000:
        raise ConfigError(f"{name} is more than 10 km away")
    return LOCAL.position((x, y), 0)
