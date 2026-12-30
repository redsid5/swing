import subprocess
import sys
from pathlib import Path

import pytest

import swing
from swing.cli import main
from swing.jobs import JOBS


@pytest.fixture(autouse=True)
def here(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.chdir(tmp_path)


@pytest.mark.parametrize("job", JOBS)
def test_every_new_project_flies_as_it_is(job: str, capsys: pytest.CaptureFixture[str]) -> None:
    assert main(["new", "bird", "--job", job]) == 0
    assert main(["check", "bird/swing.toml"]) == 0
    assert main(["run", "bird/swing.toml"]) in (0, 2)  # 2 means a big job needs another battery
    logs = [str(p) for p in Path("runs").glob("*.jsonl")]
    assert main(["log", *logs, "--gpx", "a.gpx", "--geojson", "a.json", "--replay", "a.html"]) == 0
    assert "complete" in capsys.readouterr().out


def test_the_starter_file_runs() -> None:
    main(["new", "bird"])
    out = subprocess.run([sys.executable, "main.py"], cwd="bird", capture_output=True, text=True, check=True)
    assert "outcome='done'" in out.stdout


def test_upgrade_then_run_the_same_mission() -> None:
    main(["new", "bird"])
    path = Path("bird/swing.toml")
    assert main(["upgrade", str(path)]) == 0 and main(["run", str(path)]) == 0
    text = path.read_text().split("# [[fleet]]")
    path.write_text(text[0] + "".join("[[fleet]]" + t.replace("\n# ", "\n") for t in text[1:]))
    report = swing.run(path)
    assert report.ok and len(report.runs) == 2


def test_errors_are_one_clear_line(capsys: pytest.CaptureFixture[str]) -> None:
    for args in (["run", "nothing.toml"], ["needs", "racing"], ["new", "../../x y"], ["log", "none.jsonl"]):
        assert main(args) == 1
        error = capsys.readouterr().err
        assert error.startswith("swing: ") and "Traceback" not in error


def test_needs_and_keys(capsys: pytest.CaptureFixture[str]) -> None:
    assert main(["needs", "cleaning", "--have", "sonar"]) == 0
    assert "MISSING  spraying" in capsys.readouterr().out
    assert main(["key", "op.key", "--may", "status,return"]) == 0
    assert swing.Key.load("op.key").may == {"status", "return"}


def test_real_flights_ask_first(monkeypatch: pytest.MonkeyPatch) -> None:
    main(["new", "bird"])
    path = Path("bird/swing.toml")
    path.write_text(path.read_text().replace('driver = "sim"', 'driver = "mavlink:none"', 1))
    monkeypatch.setattr("builtins.input", lambda _: "no")
    assert main(["run", str(path)]) == 1
    assert main(["run", str(path), "--sim"]) == 0
