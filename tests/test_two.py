import math
from pathlib import Path
from typing import Any

import pytest
from conftest import FRAME, box, ll, mission

from swing import simtime
from swing.config import Config, parse
from swing.drivers import SimDrone
from swing.errors import ConfigError, PreflightError
from swing.two import Fleet, learn, load_burn, save_burn


def fleet(count: int = 3, **changes: Any) -> Config:
    pads = [{"name": f"d{i}", "home": ll((i * 20 - 20, -10))[0]} for i in range(count)]
    base = {"level": 2, "fleet": pads, "fence": box(-80, -30, 80, 160), "area": box(-60, 20, 60, 140)}
    return parse(mission(**{**base, **changes}))


def drivers(config: Config) -> dict[str, SimDrone]:
    return {p.name: SimDrone(p.home, seed=i) for i, p in enumerate(config.fleet)}


def test_a_fleet_shares_the_job_and_keeps_apart(tmp_path: Path) -> None:
    config = fleet()
    sims = drivers(config)
    gaps = []

    def setup(drone: Any) -> None:
        def look(_: object) -> None:
            spots = [(*FRAME.xy(s.truth), s._alt) for s in sims.values() if s._armed]
            gaps.extend(math.dist(a, b) for i, a in enumerate(spots) for b in spots[i + 1 :])

        drone.every(0.2, look)

    crew = Fleet(config, drivers=sims, setup=setup, logs=tmp_path)
    total = len(simtime.run(crew.plan()).waypoints)
    r = simtime.run(crew.run())
    assert r.ok and r.visited == total and len(r.runs) == 3
    assert min(f.visited for f in r.runs) > total / 6
    assert min(gaps) > 4
    alone = simtime.run(Fleet(fleet(2), drivers=drivers(fleet(2)), logs=tmp_path / "b").run())
    assert max(f.seconds for f in r.runs) < max(f.seconds for f in alone.runs)


def test_others_finish_what_one_drops(tmp_path: Path) -> None:
    config = fleet()
    sims = drivers(config)
    sims["d1"].faults.battery_leak = 0.01
    crew = Fleet(config, drivers=sims, logs=tmp_path)
    total = len(simtime.run(crew.plan()).waypoints)
    r = simtime.run(crew.run())
    outcomes = {f.robot: f.outcome for f in r.runs}
    assert outcomes["d1"] == "returned" and r.ok and r.visited == total


def test_a_fleet_that_cannot_start_says_why(tmp_path: Path) -> None:
    config = fleet(hardware=[])
    with pytest.raises(PreflightError, match="imaging"):
        simtime.run(Fleet(config, drivers=drivers(config), logs=tmp_path).run())


@pytest.mark.parametrize(
    "change",
    [
        {"job": "cleaning", "hardware": ["sonar", "sprayer"]},
        {"alt": 55},
        {"fleet": [{"name": "a", "home": ll((0, 0))[0]}, {"name": "b", "home": ll((5, 0))[0]}]},
        {"fleet": [{"name": "a", "home": ll((0, 0))[0]}, {"name": "a", "home": ll((30, 0))[0]}]},
        {"fleet": [{"name": "../a", "home": ll((0, 0))[0]}, {"name": "b", "home": ll((30, 0))[0]}]},
    ],
)
def test_unsafe_fleets_are_refused(change: dict[str, Any]) -> None:
    with pytest.raises(ConfigError):
        Fleet(fleet(**change))


def test_learns_battery_use(bench: Any, tmp_path: Path) -> None:
    sim = SimDrone(parse(mission()).home, burn=1 / 1200)
    r = bench.fly(sim=sim)
    burn = learn([r.log])
    assert burn == pytest.approx(r.battery_used / r.seconds * 1.1, rel=0.1)
    path = tmp_path / "learned.json"
    save_burn(path, burn)
    assert load_burn(path) == burn
    for bad in ("", "{}", '{"battery_per_second": 0}', '{"battery_per_second": NaN}', '{"battery_per_second": "x"}'):
        path.write_text(bad)
        assert load_burn(path) is None
