"""The ArduPilot driver against a small stand-in for the autopilot, over a real socket.

It checks what Swing sends and how it reacts. Real flight behaviour is checked by hand in
ArduPilot's own simulator.
"""

import asyncio
import math
import socket
import threading
import time
from collections.abc import Iterator
from typing import Any

import pytest
from conftest import FRAME, HOME, box, mission

from swing.config import parse
from swing.errors import ConfigError, DriverError
from swing.geo import Position
from swing.robot import Report, Robot

pytest.importorskip("pymavlink")
from pymavlink import mavutil

from swing.drivers.mavlink import MavlinkDriver

mav = mavutil.mavlink
DRONE, ROVER = mav.MAV_TYPE_QUADROTOR, mav.MAV_TYPE_GROUND_ROVER


class Autopilot(threading.Thread):
    """Answers like ArduPilot, and moves very fast so tests don't wait."""

    def __init__(self, kind: int = DRONE, make: int = mav.MAV_AUTOPILOT_ARDUPILOTMEGA) -> None:
        super().__init__(daemon=True)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.bind(("127.0.0.1", 0))
            self.port = s.getsockname()[1]
        self.kind, self.make = kind, make
        self.mode, self.armed, self.fix = 0, False, 3
        self.xyz = [0.0, 0.0, 0.0]
        self.target = [0.0, 0.0, 0.0]
        self.refuse: set[int] = set()
        self.commands: list[int] = []
        self.pace = 2.0  # metres per step
        self.running = True

    def run(self) -> None:
        link: Any = mavutil.mavlink_connection(f"udpout:127.0.0.1:{self.port}", source_system=1, source_component=1)
        beat = 0
        while self.running:
            while m := link.recv_match(blocking=False):
                self._take(link, m)
            self._move()
            if beat % 5 == 0:
                link.mav.heartbeat_send(self.kind, self.make, 128 * self.armed, self.mode, 4)
            beat += 1
            self._report(link)
            time.sleep(0.01)
        link.close()

    def _take(self, link: Any, m: Any) -> None:
        if m.get_type() == "SET_POSITION_TARGET_GLOBAL_INT":
            x, y = FRAME.xy(Position(m.lat_int / 1e7, m.lon_int / 1e7))
            self.target = [x, y, m.alt]
        if m.get_type() != "COMMAND_LONG":
            return
        self.commands.append(m.command)
        if m.command in self.refuse:
            link.mav.command_ack_send(m.command, mav.MAV_RESULT_DENIED)
            return
        if m.command == mav.MAV_CMD_DO_SET_MODE:
            self.mode = int(m.param2)
        elif m.command == mav.MAV_CMD_COMPONENT_ARM_DISARM:
            self.armed = m.param1 == 1
        elif m.command == mav.MAV_CMD_NAV_TAKEOFF:
            self.target = [*self.xyz[:2], m.param7]
        link.mav.command_ack_send(m.command, mav.MAV_RESULT_ACCEPTED)

    def _move(self) -> None:
        if not self.armed:
            return
        if self.kind == DRONE and self.mode == 6:
            self.target = [0, 0, 0 if math.hypot(*self.xyz[:2]) < 0.1 else self.xyz[2]]
        if self.kind == DRONE and self.mode == 9:
            self.target = [*self.xyz[:2], 0]
        gap = math.dist(self.xyz, self.target)
        step = min(1.0, self.pace / gap) if gap else 0
        self.xyz = [a + (b - a) * step for a, b in zip(self.xyz, self.target, strict=True)]
        if self.kind == DRONE and self.mode in (6, 9) and self.xyz[2] < 0.01:
            self.armed = False

    def _report(self, link: Any) -> None:
        p = FRAME.position((self.xyz[0], self.xyz[1]), self.xyz[2])
        lat, lon = round(p.lat * 1e7), round(p.lon * 1e7)
        link.mav.global_position_int_send(0, lat, lon, 0, round(self.xyz[2] * 1000), 100, 0, 0, 0)
        link.mav.gps_raw_int_send(0, self.fix, lat, lon, 0, 0, 0, 0, 0, 14)
        link.mav.sys_status_send(0, 0, 0, 0, 12000, 100, 95, 0, 0, 0, 0, 0, 0)
        link.mav.extended_sys_state_send(0, 1 if self.xyz[2] < 0.05 else 2)
        link.mav.wind_send(0, 2, 0)


@pytest.fixture
def pilot(request: pytest.FixtureRequest) -> Iterator[Autopilot]:
    autopilot = Autopilot(**getattr(request, "param", {}))
    autopilot.start()
    yield autopilot
    autopilot.running = False
    autopilot.join(2)


def robot(pilot: Autopilot, folder: Any, **changes: Any) -> Robot:
    small = {"fence": box(-60, -30, 60, 60), "area": box(-20, 10, 20, 40), "speed": 12, **changes}
    config = parse(mission(driver="mavlink:test", **small))
    driver = MavlinkDriver(f"udpin:127.0.0.1:{pilot.port}", ground=config.ground)
    r = Robot(config, driver=driver, log=folder / "log.jsonl")
    for name in config.hardware:
        r.attach(name, lambda _: None)
    return r


def go(r: Robot, pilot: Autopilot | None = None, act: Any = None) -> Report:
    """Run it, and do something once it is on its way to the first stop."""

    async def both() -> Report:
        run = asyncio.create_task(r.run())
        if pilot:
            while mav.MAV_CMD_DO_CHANGE_SPEED not in pilot.commands:
                await asyncio.sleep(0.01)
            pilot.pace = 0.01
            await asyncio.sleep(0.5)
            act()
        return await asyncio.wait_for(run, 40)

    return asyncio.run(both())


def test_flies_a_whole_mission(pilot: Autopilot, tmp_path: Any) -> None:
    report = go(robot(pilot, tmp_path))
    assert report.ok and report.visited > 3 and not pilot.armed
    assert math.hypot(*pilot.xyz[:2]) < 2


@pytest.mark.parametrize("pilot", [{"kind": ROVER}], indirect=True)
def test_drives_a_whole_mission(pilot: Autopilot, tmp_path: Any) -> None:
    stop = [FRAME.position((0, 20), 0).lat, HOME.lon]
    task = {"name": "pick", "at": stop, "do": "load"}
    r = robot(pilot, tmp_path, job="transport", hardware=["lidar", "conveyor"], tasks=[task], speed=3)
    report = go(r)
    assert report.ok and report.visited == 1 and not pilot.armed


def test_lets_go_when_the_pilot_changes_mode(pilot: Autopilot, tmp_path: Any) -> None:
    def take() -> None:
        pilot.commands.clear()
        pilot.mode = 5

    report = go(robot(pilot, tmp_path), pilot, take)
    assert report.outcome == "taken over" and pilot.mode == 5
    assert mav.MAV_CMD_DO_SET_MODE not in pilot.commands


def test_lands_without_gps(pilot: Autopilot, tmp_path: Any) -> None:
    def lose() -> None:
        pilot.fix = 1
        pilot.xyz[2] = 2.0  # low, so the slow descent is short
        pilot.target = [30.0, 30.0, 2.0]

    r = robot(pilot, tmp_path)
    original, r.driver.land = r.driver.land, None  # type: ignore[method-assign,assignment]

    async def land() -> None:
        await original()
        pilot.pace = 2.0

    r.driver.land = land  # type: ignore[method-assign]
    report = go(r, pilot, lose)
    assert report.outcome == "landed" and pilot.mode == 9 and not pilot.armed


def connect(pilot: Autopilot, **options: Any) -> None:
    async def once() -> None:
        driver = MavlinkDriver(f"udpin:127.0.0.1:{pilot.port}", **options)
        try:
            await driver.connect()
            await driver.goto(HOME.at(5), 2)
        finally:
            await driver.close()

    asyncio.run(once())


@pytest.mark.parametrize("pilot", [{"kind": ROVER}, {"make": mav.MAV_AUTOPILOT_PX4}], indirect=True)
def test_refuses_the_wrong_vehicle(pilot: Autopilot) -> None:
    with pytest.raises(DriverError, match="needs an ArduPilot multicopter"):
        connect(pilot)


def test_a_refused_command_is_an_error(pilot: Autopilot) -> None:
    pilot.refuse.add(mav.MAV_CMD_DO_CHANGE_SPEED)
    with pytest.raises(DriverError, match="was refused"):
        connect(pilot)


def test_a_port_that_is_not_there() -> None:
    with pytest.raises(DriverError, match="cannot open /dev/nothing"):
        asyncio.run(MavlinkDriver("/dev/nothing").connect())


def test_signing_keys_are_checked(monkeypatch: pytest.MonkeyPatch) -> None:
    for bad in ("not hex", "aa"):
        monkeypatch.setenv("SWING_MAVLINK_KEY", bad)
        with pytest.raises(ConfigError):
            MavlinkDriver("x")
    monkeypatch.setenv("SWING_MAVLINK_KEY", "ab" * 32)
    MavlinkDriver("x")
