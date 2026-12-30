import math
from itertools import pairwise

import pytest
from conftest import FRAME, HOME, box, mission

from swing.config import parse
from swing.errors import ConfigError, Refused
from swing.geo import Position, circle, distance, inside


def test_known_distance() -> None:
    a, b = Position(0, 0), Position(0, 1)
    assert distance(a, b) == pytest.approx(111_195, rel=1e-3)
    assert distance(a.at(3), a.at(7)) == pytest.approx(4)


def test_round_trip_and_date_line() -> None:
    p = FRAME.position((120, -340), 10)
    assert FRAME.xy(p) == pytest.approx((120, -340))
    assert distance(Position(0, 179.9999), Position(0, -179.9999)) < 30


@pytest.mark.parametrize("bad", [(math.nan, 0), (0, math.inf), (91, 0), (0, 181)])
def test_bad_positions(bad: tuple[float, float]) -> None:
    with pytest.raises(ValueError):
        Position(*bad)


def test_circle_contains_the_circle() -> None:
    shape = circle((5, 5), 10)
    assert all(inside((5 + 9.99 * math.cos(t / 9), 5 + 9.99 * math.sin(t / 9)), shape) for t in range(57))


def test_routes_go_round_a_zone() -> None:
    site = parse(mission(keep_out=[box(-20, 30, 20, 50)])).site()
    target = FRAME.position((0, 70), 20)
    path = site.route(HOME.at(20), target)
    assert len(path) > 1 and path[-1] == target
    points = [(0.0, 0.0), *(site.frame.xy(p) for p in path)]
    assert all(site.clear(a, b) for a, b in pairwise(points))


def test_routes_refuse_what_is_illegal() -> None:
    site = parse(mission(keep_out=[box(-60, 30, 60, 40)])).site()  # a wall right across
    for target in (FRAME.position((0, 70), 20), FRAME.position((0, 35), 20), FRAME.position((0, 500), 20)):
        with pytest.raises(Refused):
            site.route(HOME.at(20), target)
    with pytest.raises(Refused):
        site.route(HOME.at(20), FRAME.position((0, 10), 61))


def test_home_must_be_legal() -> None:
    with pytest.raises(ConfigError, match="home must be inside"):
        parse(mission(keep_out=[box(-5, -5, 5, 5)]))
