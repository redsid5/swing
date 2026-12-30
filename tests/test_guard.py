"""The guard's rules one at a time. Break any of them and a test here has to fail."""

from dataclasses import replace

import pytest
from conftest import FRAME, box, mission

from swing.config import parse
from swing.drivers import Telemetry
from swing.errors import Refused
from swing.geo import Position
from swing.guard import Action, Guard

CONFIG = parse(mission(keep_out=[box(-10, 40, 10, 50)]))


def at(x: float, y: float, alt: float = 20) -> Position:
    return FRAME.position((x, y), alt)


FINE = Telemetry(
    position=at(0, 25), age=0, battery=0.9, gps_ok=True, satellites=12, speed=5, wind=2, armed=True, landed=False
)


@pytest.fixture
def guard() -> Guard:
    return Guard(CONFIG.site(), CONFIG.limits, CONFIG.speed)


def after(guard: Guard, seconds: float, **changes: object) -> Action:
    """What the guard asks for when something has been wrong for a while."""
    t = replace(FINE, **changes)  # type: ignore[arg-type]
    guard.judge(t, 0)
    alarm = guard.judge(t, seconds)
    return alarm.action if alarm else Action.FLY


def test_all_well(guard: Guard) -> None:
    assert after(guard, 10) is Action.FLY


@pytest.mark.parametrize(
    ("changes", "wanted"),
    [
        ({"age": 4.0}, Action.RETURN),
        ({"battery": 0.09}, Action.LAND),
        ({"battery": 0.24}, Action.RETURN),
        ({"gps_ok": False}, Action.LAND),
        ({"satellites": 5}, Action.LAND),
        ({"wind": 11.0}, Action.RETURN),
        ({"position": at(0, 45)}, Action.RETURN),
        ({"position": at(70, 25)}, Action.RETURN),
        ({"position": at(0, 25, 61)}, Action.RETURN),
    ],
)
def test_each_danger_ends_the_flight(guard: Guard, changes: dict[str, object], wanted: Action) -> None:
    assert after(guard, 5, **changes) is wanted


def test_a_blip_is_not_an_alarm(guard: Guard) -> None:
    assert guard.judge(replace(FINE, position=at(0, 45)), 0) is None
    assert guard.judge(FINE, 0.3) is None
    assert guard.judge(replace(FINE, position=at(0, 45)), 0.7) is None


def test_nothing_is_wrong_on_the_ground(guard: Guard) -> None:
    assert after(guard, 5, landed=True, gps_ok=False) is Action.FLY


def test_a_ground_robot_stops_instead_of_driving_blind() -> None:
    guard = Guard(CONFIG.site(), CONFIG.limits, 1, ground=True)
    assert after(guard, 1, age=4.0) is Action.LAND


@pytest.mark.parametrize(
    ("target", "speed", "why"),
    [
        (at(0, 60), 5, "leaves the allowed area"),  # the zone is in between
        (at(0, 45), 5, "leaves the allowed area"),
        (at(80, 25), 5, "leaves the allowed area"),
        (at(0, 30, 61), 5, "altitude"),
        (at(0, 30, -1), 5, "altitude"),
        (at(0, 30), 13, "speed"),
        (at(0, 30), 0, "speed"),
    ],
)
def test_illegal_moves_are_refused(guard: Guard, target: Position, speed: float, why: str) -> None:
    with pytest.raises(Refused, match=why):
        guard.check_move(at(0, 25), target, speed)


def test_a_legal_move_is_allowed(guard: Guard) -> None:
    guard.check_move(at(0, 25), at(20, 30), 5)


def test_a_battery_that_drains_fast_is_measured(guard: Guard) -> None:
    before = guard.trip_home(at(0, 100))
    for second in range(20):
        guard.judge(replace(FINE, battery=0.9 - second * 0.01), second)
    assert guard.trip_home(at(0, 100)) > before * 5


def test_slows_down_in_wind_and_not_back_and_forth(guard: Guard) -> None:
    assert [guard.pace(w) for w in (2, 6.5, 5.5, 4)] == [1.0, 0.6, 0.6, 1.0]
