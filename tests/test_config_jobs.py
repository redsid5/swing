from typing import Any

import pytest
from conftest import box, ll, mission

from swing.config import parse
from swing.errors import ConfigError
from swing.geo import inside
from swing.jobs import JOBS


@pytest.mark.parametrize(
    "change",
    [
        {"job": "racing"},
        {"celing": 50},
        {"limits": {"ceilling": 50}},
        {"limits": {"ceiling": 5000}},
        {"limits": {"reserve": 0.01}},
        {"limits": {"speed": True}},
        {"limits": {"wind": float("nan")}},
        {"limits": {"critical": 0.4, "reserve": 0.3}},
        {"alt": 80},
        {"alt": float("nan")},
        {"home": [42.0]},
        {"home": ["a", "b"]},
        {"fence": [[0, 0]]},
        {"fence": 5},
        {"level": 3},
        {"goal": "x" * 3000},
        {"fleet": [{"name": "a", "home": [42.7794, -96.9292]}]},
        {"hardware": [1]},
        {"driver": 5},
    ],
)
def test_bad_files_are_refused(change: dict[str, Any]) -> None:
    with pytest.raises(ConfigError):
        parse(mission(**change))


def test_missing_parts_are_named() -> None:
    data = mission()
    del data["fence"]
    with pytest.raises(ConfigError, match="fence"):
        parse(data)


@pytest.mark.parametrize("name", JOBS)
def test_every_pattern_stays_in_its_area(name: str) -> None:
    shape = ((0.0, 0.0), (100.0, 0.0), (100.0, 80.0), (60.0, 80.0), (60.0, 30.0), (0.0, 30.0))  # an L
    points = JOBS[name].pattern(shape, JOBS[name].spacing)
    assert points and all(inside(p, shape) for p in points)


def test_defaults_come_from_the_job_and_respect_limits() -> None:
    config = parse(mission(job="mapping", limits={"ceiling": 30, "speed": 5}))
    assert (config.alt, config.speed) == (29, 5)
    assert parse(mission(area=box(0, 0, 1, 1))).area[0].lat == ll((0, 0))[0][0]
