import asyncio
from typing import Any

import pytest
from conftest import FRAME, HOME, Bench, box, mission

from swing import simtime
from swing.config import parse
from swing.drivers import SimDrone
from swing.errors import PreflightError
from swing.geo import Position, ground_distance
from swing.link import Gate, Key, Remote
from swing.log import read
from swing.robot import Report, Robot

KEY = Key.new("op")


def during(drone: Robot, seconds: float, act: Any) -> Report:
    """Fly, and do something part way through."""

    async def go() -> Report:
        flight = asyncio.create_task(drone.run())
        await asyncio.sleep(seconds)
        act()
        return await flight

    return simtime.run(go())


def home_again(bench: Bench) -> bool:
    return ground_distance(FRAME.position(bench.sim._xy, 0), HOME) < 2.5 and not bench.sim._armed


def test_does_the_whole_job(bench: Bench) -> None:
    r = bench.fly(parse(mission(keep_out=[box(-10, 40, 10, 50)])))
    assert r.ok and r.visited > 15 and not r.remaining and home_again(bench)
    log = read(r.log)
    assert log.complete and len(log.track) > r.seconds * 0.8


@pytest.mark.parametrize(
    ("change", "sim", "expect"),
    [
        ({"hardware": []}, {}, "no imaging"),
        ({}, {"battery": 0.3}, "battery"),
        ({"home": [HOME.lat + 0.0005, HOME.lon]}, {}, "from the home"),
        ({"area": box(-40, 200, 40, 280)}, {}, "nowhere to go"),
    ],
)
def test_will_not_take_off(bench: Bench, change: Any, sim: Any, expect: str) -> None:
    with pytest.raises(PreflightError, match=expect):
        bench.fly(parse(mission(**change)), SimDrone(HOME, **sim))
    assert not bench.sim._armed


def test_every_preflight_problem_is_listed(bench: Bench) -> None:
    sim = SimDrone(HOME, battery=0.2)
    sim.faults.gps_lost, sim.faults.wind = True, 20
    with pytest.raises(PreflightError) as e:
        bench.fly(parse(mission(hardware=[])), sim)
    assert len(e.value.problems) == 4


@pytest.mark.parametrize(
    ("fault", "value", "outcome", "reason"),
    [
        ("gps_lost", True, "landed", "GPS lost"),
        ("wind", 15.0, "returned", "wind"),
        ("battery_leak", 0.01, "returned", "battery"),
        ("battery_leak", 0.2, "landed", "battery"),
    ],
)
def test_faults_in_flight(bench: Bench, fault: str, value: Any, outcome: str, reason: str) -> None:
    drone = bench.drone()
    r = during(drone, 40, lambda: setattr(bench.sim.faults, fault, value))
    assert (r.outcome, reason in r.reason) == (outcome, True), r
    assert not bench.sim._armed and r.remaining
    assert outcome == "landed" or home_again(bench)


def test_link_loss_and_silence_are_reported_as_lost(bench: Bench) -> None:
    drone = bench.drone()
    r = during(drone, 40, lambda: setattr(bench.sim.faults, "link_lost", True))
    assert r.outcome == "lost" and home_again(bench)  # it did get the order to return

    drone = bench.drone()
    r = during(drone, 40, lambda: setattr(bench.sim.faults, "ignore_commands", True))
    assert r.outcome == "lost"


def test_slows_down_in_wind(bench: Bench) -> None:
    drone = bench.drone()
    r = during(drone, 40, lambda: setattr(bench.sim.faults, "wind", 7.0))
    assert r.ok and "now flying at 3.0" in r.log.read_text()


def test_swings_to_the_next_anchor_without_missing_a_stop(bench: Bench) -> None:
    stops: list[str] = []
    drone = bench.drone()

    def camera(_: Position) -> None:
        stops.append("rgb")
        if len(stops) > 4:
            raise OSError("cable")

    drone.attach("rgb_camera", camera)
    drone.attach("thermal_camera", lambda _: stops.append("thermal"))
    r = simtime.run(drone.run())
    assert r.ok and r.swings == ("imaging: rgb_camera -> thermal_camera",)
    assert stops[:7] == ["rgb"] * 6 + ["thermal"]
    assert stops.count("thermal") + 4 == r.visited


def test_comes_home_when_no_anchor_is_left(bench: Bench) -> None:
    drone = bench.drone(parse(mission(hardware=[])))

    async def hangs(_: Position) -> None:
        await asyncio.sleep(1e6)

    drone.attach("rgb_camera", hangs)
    r = simtime.run(drone.run())
    assert r.outcome == "returned" and "imaging lost" in r.reason and home_again(bench)


def test_your_own_tasks_run_alongside_and_cannot_break_the_flight(bench: Bench) -> None:
    ticks: list[float] = []
    drone = bench.drone()
    drone.every(1, lambda t: ticks.append(t.battery))
    drone.every(1, lambda t: 1 / 0)
    r = simtime.run(drone.run())
    assert r.ok and len(ticks) == pytest.approx(r.seconds, abs=3)
    assert "ZeroDivisionError" in r.log.read_text()


def test_orders_in_flight(bench: Bench) -> None:
    remote = Remote(KEY, "test")
    drone = bench.drone(gate=Gate("test", [KEY]))
    replies = []

    async def go() -> Report:
        flight = asyncio.create_task(drone.run())
        await asyncio.sleep(40)
        replies.append(drone.receive(remote.message("hold")))
        await asyncio.sleep(2)
        before = bench.sim.truth
        await asyncio.sleep(60)
        assert ground_distance(before, bench.sim.truth) < 1.5
        replies.append(drone.receive(b"junk"))
        replies.append(drone.receive(remote.message("status")))
        replies.append(drone.receive(remote.message("resume")))
        return await flight

    r = simtime.run(go())
    assert r.ok and [x["ok"] for x in replies] == [True, False, True, True]
    assert replies[2]["alt"] == pytest.approx(25, abs=1)


@pytest.mark.parametrize(("command", "outcome"), [("return", "returned"), ("land", "landed")])
def test_operator_can_end_the_flight_even_on_hold(bench: Bench, command: str, outcome: str) -> None:
    remote = Remote(KEY, "test")
    drone = bench.drone(gate=Gate("test", [KEY]))

    def act() -> None:
        drone.receive(remote.message("hold"))
        drone.receive(remote.message(command))

    r = during(drone, 40, act)
    assert r.outcome == outcome and r.reason == "asked by op"


def test_a_new_zone_in_flight_is_avoided(bench: Bench) -> None:
    remote = Remote(KEY, "test")
    drone = bench.drone(gate=Gate("test", [KEY]))
    zone = parse(mission(keep_out=[box(-15, 55, 15, 75)])).site().zones[0]
    inside = []

    def act() -> None:
        assert drone.receive(remote.message("avoid", corners=box(-15, 55, 15, 75)))["ok"]
        assert not drone.receive(remote.message("avoid", corners=box(-5, -5, 5, 5)))["ok"]  # covers home
        assert not drone.receive(remote.message("avoid", corners="all of it"))["ok"]

    from swing.geo import inside as within

    drone.every(0.2, lambda _: inside.append(within(bench.sim._xy, zone)))
    r = during(drone, 30, act)
    assert r.ok and r.visited > 5 and not any(inside) and "skipped a waypoint" in r.log.read_text()


def test_stopping_the_program_brings_it_home(bench: Bench) -> None:
    drone = bench.drone()

    async def go() -> None:
        flight = asyncio.create_task(drone.run())
        await asyncio.sleep(40)
        flight.cancel()
        with pytest.raises(asyncio.CancelledError):
            await flight

    simtime.run(go())
    assert home_again(bench)


def test_hands_over_to_a_pilot_and_sends_nothing_more(bench: Bench) -> None:
    class Taken(SimDrone):
        taken = False
        sent = 0

        def telemetry(self) -> Any:
            from dataclasses import replace

            return replace(super().telemetry(), taken_over=self.taken)

        def _listen(self) -> None:
            self.sent += self.taken
            super()._listen()

    sim = Taken(HOME)
    r = during(bench.drone(sim=sim), 40, lambda: setattr(sim, "taken", True))
    assert r.outcome == "taken over" and sim._armed and sim.sent <= 1
