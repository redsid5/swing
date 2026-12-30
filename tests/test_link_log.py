import json
import os
import stat
import time
from pathlib import Path

import pytest

from swing.errors import ConfigError, Refused
from swing.link import Gate, Key, Remote
from swing.log import Recorder, read
from swing.replay import page

KEY = Key.new("sid")


@pytest.fixture
def gate() -> Gate:
    return Gate("alpha", [KEY, Key.new("viewer", ["status"])])


def test_a_signed_command_gets_through_once(gate: Gate) -> None:
    raw = Remote(KEY, "alpha").message("hold")
    order = gate.open(raw)
    assert (order.key, order.command) == ("sid", "hold")
    with pytest.raises(Refused, match="repeat"):
        gate.open(raw)


def test_forged_changed_and_redirected_commands_are_refused(gate: Gate) -> None:
    good = json.loads(Remote(KEY, "alpha").message("hold"))
    attacks = [
        Remote(Key("sid", b"x" * 32), "alpha").message("land"),  # guessed key
        Remote(Key.new("nobody"), "alpha").message("land"),
        Remote(KEY, "bravo").message("land"),  # meant for another drone
        json.dumps({**good, "body": good["body"].replace("hold", "land")}).encode(),
        json.dumps({**good, "sig": ""}).encode(),
        json.dumps({**good, "sig": None}).encode(),
        json.dumps({"body": good["body"]}).encode(),
        b"",
        b"\xff\xfe",
        b"[]",
        b"null",
        b"[" * 16_000,
        b"x" * 20_000,
    ]
    for raw in attacks:
        with pytest.raises(Refused):
            gate.open(raw)
    assert gate.open(json.dumps(good).encode()).command == "hold"  # and none of that locks out the real one


def test_old_and_early_commands_are_refused() -> None:
    raw = Remote(KEY, "alpha").message("land")
    for shift in (-60, 60):
        gate = Gate("alpha", [KEY], clock=lambda shift=shift: time.time_ns() + shift * 10**9)
        with pytest.raises(Refused, match="too old"):
            gate.open(raw)


def test_a_restart_does_not_reopen_old_commands() -> None:
    raw = Remote(KEY, "alpha").message("land")
    with pytest.raises(Refused):
        Gate("alpha", [KEY]).open(raw)


def test_keys_only_do_what_they_may() -> None:
    viewer = Key.new("viewer", ["status"])
    gate = Gate("alpha", [viewer])
    remote = Remote(viewer, "alpha")
    assert gate.open(remote.message("status")).command == "status"
    with pytest.raises(Refused, match="may not"):
        gate.open(remote.message("land"))


def test_keys_on_disk(tmp_path: Path) -> None:
    path = tmp_path / "a.key"
    KEY.save(path)
    assert Key.load(path) == KEY and KEY.secret.hex() not in repr(KEY)
    with pytest.raises(FileExistsError):
        KEY.save(path)
    if os.name == "posix":
        assert stat.S_IMODE(path.stat().st_mode) == 0o600
        path.chmod(0o644)
        with pytest.raises(ConfigError, match="chmod"):
            Key.load(path)
    with pytest.raises(ConfigError):
        Key("short", b"abc")


@pytest.mark.parametrize("key", [None, b"k" * 32])
def test_log_catches_every_edit(tmp_path: Path, key: bytes | None) -> None:
    path = tmp_path / "f.jsonl"
    with Recorder(path, key) as log:
        log.write("start", 0, name="<script>")
        for i in range(3):
            log.write("track", i, lat=1.0, lon=2.0, alt=float(i))
        log.write("end", 4, outcome="done")
    flight = read(path, key)
    assert flight.complete and len(flight.track) == 3
    assert "&lt;script&gt;" in flight.gpx() and flight.gpx().count("<trkpt") == 3
    assert json.loads(flight.geojson())["geometry"]["coordinates"][2] == [2.0, 1.0, 2.0]
    assert '<script>"' not in page([flight])

    lines = path.read_text().splitlines()
    for bad in (
        [lines[0].replace("start", "START"), *lines[1:]],
        [lines[0], *lines[2:]],
        [lines[1], lines[0], *lines[2:]],
        [*lines, lines[-1]],
        ["junk"],
        [],
    ):
        path.write_text("\n".join(bad))
        with pytest.raises(Refused):
            read(path, key)
    path.write_text("\n".join(lines[:-1]))
    assert not read(path, key).complete


def test_log_needs_the_right_key(tmp_path: Path) -> None:
    with Recorder(tmp_path / "f.jsonl", b"a" * 32) as log:
        log.write("start", 0)
    for wrong in (None, b"b" * 32):
        with pytest.raises(Refused):
            read(tmp_path / "f.jsonl", wrong)
