"""Mistakes found by the release audit. Each one was real, so each one stays checked."""

import asyncio
import time
from itertools import pairwise
from pathlib import Path
from typing import Any

import pytest
from conftest import HOME, Bench, box, mission
from test_flight import during

import swing
from swing.cli import main
from swing.config import parse
from swing.drivers import SimDrone
from swing.errors import ConfigError
from swing.geo import inside


@pytest.mark.parametrize("silence", [12, 45])
@pytest.mark.parametrize("seconds", range(60, 200, 20))
def test_a_radio_that_drops_out_does_not_send_it_through_a_zone(seconds: int, silence: int, bench: Bench) -> None:
    wall = box(-40, 30, 40, 40)
    drone = bench.drone(parse(mission(keep_out=[wall], area=box(-40, 50, 40, 110))))
    crossed = []

    async def look(_: object) -> None:
        crossed.append(inside(bench.sim._xy, drone.site.zones[0]))

    drone.every(0.1, look)

    def drop_out() -> None:
        bench.sim.faults.ignore_commands = True
        asyncio.get_running_loop().call_later(silence, setattr, bench.sim.faults, "ignore_commands", False)

    during(drone, seconds, drop_out)
    assert crossed and not any(crossed) and not bench.sim._armed


def test_slow_code_of_yours_does_not_hold_up_the_guard(bench: Bench) -> None:
    drone = bench.drone(sim=SimDrone(HOME, burn=1 / 1500))
    judge, seen = drone.guard.judge, []

    def note(*args: Any) -> Any:
        seen.append(time.monotonic())
        return judge(*args)

    drone.guard.judge = note  # type: ignore[method-assign]
    drone.every(1000, lambda _: time.sleep(1.5))

    async def some() -> None:
        task = asyncio.create_task(drone.run())
        await asyncio.sleep(2)
        task.cancel()
        await asyncio.gather(asyncio.wait_for(asyncio.shield(task), 0.1), return_exceptions=True)

    asyncio.run(some())
    assert max(b - a for a, b in pairwise(seen)) < 0.7


def test_your_code_can_report_obstacles_from_its_own_thread(bench: Bench) -> None:
    drone = bench.drone()
    answers = []
    spot = drone.site.frame.position((0, 60), 0)
    drone.every(1000, lambda _: answers.append(drone.avoid(spot, 5)))
    assert drone and during(drone, 1, lambda: None).ok
    assert answers == [True] and len(drone.site.zones) == 1


@pytest.mark.parametrize("name", ["../../evil", "/tmp/evil", "a/b", "..", "x" * 100])
def test_a_mission_name_cannot_choose_the_folder(name: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.chdir(tmp_path)
    report = swing.run(parse(mission(name=name)))
    assert isinstance(report, swing.Report) and report.log.resolve().parent == tmp_path / "runs"


@pytest.mark.parametrize("name", ["", "x" * 101, "a\0b", "a\nb"])
def test_strange_names_are_refused(name: str) -> None:
    with pytest.raises(ConfigError, match="name"):
        parse(mission(name=name))


def test_two_runs_in_the_same_second_keep_both_logs(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(time, "strftime", lambda *_: "now")
    logs = {swing.run(parse(mission())).log for _ in range(3)}  # type: ignore[union-attr]
    assert len(logs) == 3


@pytest.mark.parametrize(
    ("args", "hint"),
    [
        (["run"], "swing new my-robot"),
        (["new", "x", "--job", "inspecton"], "Did you mean inspection?"),
    ],
)
def test_errors_say_what_to_do(
    args: list[str], hint: str, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.chdir(tmp_path)
    assert main(args) == 1 and hint in capsys.readouterr().err


def test_a_misspelled_limit_gets_a_suggestion() -> None:
    with pytest.raises(ConfigError, match="Did you mean ceiling"):
        parse(mission(limits={"celing": 30}))


def test_a_log_that_cannot_be_written_stops_it_before_it_moves(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.chdir(tmp_path)
    Path("runs").write_text("not a folder")
    with pytest.raises(ConfigError, match="cannot write the log runs"):
        swing.run(parse(mission()))


def test_files_from_windows_notepad_open(tmp_path: Path) -> None:
    main(["new", str(tmp_path / "bird")])
    path = tmp_path / "bird" / "swing.toml"
    path.write_bytes(b"\xef\xbb\xbf" + path.read_bytes().replace(b"\n", b"\r\n"))
    assert main(["check", str(path)]) == main(["upgrade", str(path)]) == main(["check", str(path)]) == 0


def test_everything_swing_offers_exists_and_is_explained() -> None:
    for name in swing.__all__:
        text = getattr(swing, name).__doc__ or ""
        assert text and not text.startswith(f"{name}("), f"{name} has no docstring"
