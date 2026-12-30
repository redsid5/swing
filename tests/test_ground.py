import asyncio
import math
import random
from typing import Any

import pytest
from conftest import Bench

from swing import simtime
from swing.config import LOCAL, Config, parse
from swing.drivers import SimRover
from swing.errors import ConfigError, PreflightError
from swing.geo import inside
from swing.tasks import Task, order


def room(**changes: Any) -> Config:
    return parse({
        "name": "test", "job": "floor_cleaning", "units": "metres", "home": [0, 0],
        "fence": [[-1, -1], [9, -1], [9, 6], [-1, 6]], "area": [[1, 1], [8, 1], [8, 5], [1, 5]],
        "keep_out": [[[4, 2], [5, 2], [5, 4], [4, 4]]], "hardware": ["lidar", "depth_camera", "vacuum", "mop"],
        **changes,
    })  # fmt: skip


def stations(*tasks: dict[str, Any], **changes: Any) -> Config:
    return room(job="transport", hardware=["lidar", "conveyor", "lift"], tasks=list(tasks), **changes)


PICK = {"name": "pick", "at": [2, 5], "do": "load"}
DROP = {"name": "drop", "at": [8, 5], "do": "unload", "after": ["pick"]}


def test_cleans_the_floor_and_docks(bench: Bench) -> None:
    rover = SimRover(LOCAL.origin)
    r = bench.fly(room(), rover)
    assert r.ok and r.visited > 60 and not rover._on
    assert math.hypot(*rover._xy) < 0.2


def test_finds_and_goes_round_things_that_are_not_on_the_map(bench: Bench) -> None:
    rover = SimRover(LOCAL.origin, obstacles=[(2.5, 2.5, 0.3), (6.5, 3.2, 0.4)])
    robot = bench.drone(room(), rover)
    gaps = []

    def look(_: object) -> None:
        for spot, radius in rover.scan(1.0):
            robot.avoid(spot, radius + 0.1)
        gaps.append(min(math.dist(rover._xy, (x, y)) - r for x, y, r in rover.obstacles))

    robot.every(0.1, look)
    r = simtime.run(robot.run())
    assert r.ok and r.visited > 40 and min(gaps) > 0.25  # the robot's own radius


@pytest.mark.parametrize("seed", range(40))
def test_true_position_stays_legal_on_the_ground(seed: int, bench: Bench) -> None:
    rng = random.Random(seed)
    zones = []
    for _ in range(rng.randrange(5)):
        x, y = rng.uniform(0.6, 8), rng.uniform(0.6, 5)
        zones.append([[x, y], [x + 1, y], [x + 1, y + 0.8], [x, y + 0.8]])
    try:
        config = room(keep_out=zones)
    except ConfigError:
        pytest.skip("home not legal")
    rover = SimRover(LOCAL.origin, battery=rng.uniform(0.45, 1), seed=seed)
    robot = bench.drone(config, rover)
    legal = []
    robot.every(
        0.1,
        lambda _: legal.append(
            inside(rover._xy, robot.site.fence) and not any(inside(rover._xy, z) for z in robot.site.zones)
        ),
    )

    async def go() -> Any:
        run = asyncio.create_task(robot.run())
        await asyncio.sleep(rng.uniform(5, 200))
        fault = rng.choice(["none", "gps_lost", "link_lost", "battery_leak"])
        if fault != "none":
            setattr(rover.faults, fault, 0.004 if fault == "battery_leak" else True)
        return await run

    try:
        r = simtime.run(go())
    except PreflightError:
        return
    assert all(legal) and not rover._on
    assert r.outcome in ("done", "returned", "stopped", "lost")


def test_stops_where_it_is_when_it_is_lost(bench: Bench) -> None:
    rover = SimRover(LOCAL.origin)
    robot = bench.drone(room(), rover)

    async def go() -> Any:
        run = asyncio.create_task(robot.run())
        await asyncio.sleep(30)
        rover.faults.gps_lost = True
        await asyncio.sleep(2.5)
        here = rover._xy
        return await run, here

    r, here = simtime.run(go())
    assert (r.outcome, r.reason) == ("stopped", "position lost") and math.dist(here, rover._xy) < 0.1


def test_tasks_run_in_order_with_the_right_part(bench: Bench) -> None:
    config = stations(DROP, {"name": "urgent", "at": [8, 1], "do": "unload", "priority": 9}, PICK)
    calls: list[str] = []
    robot = bench.drone(config, SimRover(LOCAL.origin))
    for part in config.hardware:
        robot.attach(part, lambda p, part=part: calls.append(f"{part}@{round(LOCAL.xy(p)[0])}"))
    assert simtime.run(robot.run()).ok
    assert calls == ["conveyor@8", "conveyor@2", "conveyor@8"]


def test_order_prefers_priority_then_distance() -> None:
    def at(name: str, x: float, **more: Any) -> Task:
        return Task(name, LOCAL.position((x, 0), 0), "load", **more)

    tasks = [at("far", 9), at("near", 1), at("vip", 5, priority=1), at("last", 2, after=("far",))]
    names = [t.name for t in order(tasks, LOCAL.origin)]
    assert names[0] == "vip" and names.index("far") < names.index("last")


@pytest.mark.parametrize(
    "tasks",
    [
        [{**PICK, "do": "fly"}],
        [PICK, PICK],
        [{**PICK, "after": ["ghost"]}],
        [{**PICK, "after": ["drop"]}, DROP],
        [{"name": "x"}],
    ],
)
def test_bad_tasks_are_refused(tasks: list[Any]) -> None:
    with pytest.raises(ConfigError):
        stations(*tasks)


def test_an_unreachable_task_stops_the_run_before_it_starts(bench: Bench) -> None:
    config = stations(PICK, DROP, keep_out=[[[6, -1], [6.5, -1], [6.5, 6], [6, 6]]])
    with pytest.raises(PreflightError, match="no way to reach drop"):
        bench.fly(config, SimRover(LOCAL.origin))


@pytest.mark.parametrize(
    "change",
    [{"units": "feet"}, {"job": "mapping"}, {"alt": 2}, {"driver": "mavlink:x"}, {"home": [0, 99_999]}],
)
def test_bad_ground_missions_are_refused(change: dict[str, Any]) -> None:
    with pytest.raises(ConfigError):
        room(**change)
