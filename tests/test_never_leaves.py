"""Throws random sites, faults and hostile plans at Swing and checks where the drone really went."""

import asyncio
import json
import math
import random

import pytest
from conftest import HOME, Bench, box, mission

from swing import simtime
from swing.config import parse
from swing.drivers import SimDrone
from swing.errors import ConfigError, PreflightError
from swing.geo import edge_distance, inside
from swing.plan import AIPlanner


@pytest.mark.parametrize("seed", range(120))
def test_true_position_stays_legal(seed: int, bench: Bench) -> None:
    rng = random.Random(seed)
    w, h = rng.uniform(40, 120), rng.uniform(60, 160)
    zones = []
    for _ in range(rng.randrange(4)):
        x, y = rng.uniform(-w, w), rng.uniform(10, h)
        zones.append(box(x, y, x + rng.uniform(4, 40), y + rng.uniform(4, 40)))
    try:
        config = parse(mission(fence=box(-w, -20, w, h), area=box(-w, 5, w, h), keep_out=zones))
    except ConfigError:
        pytest.skip("home not legal")

    def hostile(_: str) -> str:
        points = [
            {"x": rng.uniform(-w, w) * 1.01, "y": rng.uniform(5, h) * 1.01, "alt": rng.uniform(1, 60.2)}
            for _ in range(rng.randrange(1, 25))
        ]
        return json.dumps({"waypoints": points})

    sim = SimDrone(HOME, battery=rng.uniform(0.45, 1), noise=0.4, seed=seed)
    drone = bench.drone(config, sim, planner=AIPlanner(hostile, attempts=6))
    fence, keep_out = drone.site.fence, list(drone.site.zones)
    worst = [math.inf]

    async def check(_: object) -> None:
        p = sim._xy
        assert sim._alt <= 60.5
        ok = inside(p, fence) and not any(inside(p, z) for z in keep_out)
        worst[0] = min(worst[0], min(edge_distance(p, s) for s in (fence, *keep_out)) if ok else -1)

    async def go() -> object:
        flight = asyncio.create_task(drone.run())
        await asyncio.sleep(rng.uniform(5, 200))
        fault = rng.choice(["none", "gps_lost", "link_lost", "wind", "battery_leak"])
        if fault in ("gps_lost", "link_lost"):
            setattr(sim.faults, fault, True)
        elif fault != "none":
            setattr(sim.faults, fault, {"wind": 13.0, "battery_leak": 0.004}[fault])
        return await flight

    drone.every(0.1, check)
    try:
        simtime.run(go())
    except PreflightError:
        return
    assert "failed" not in (bench.folder / "1.jsonl").read_text()  # the check itself ran cleanly
    lost_contact = sim.faults.link_lost  # the vehicle's own return flies straight home
    assert worst[0] > 0 or lost_contact
    assert not sim._armed
