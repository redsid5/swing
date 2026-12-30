"""The `swing` command."""

from __future__ import annotations

import argparse
import os
import re
import sys
from collections.abc import Sequence
from dataclasses import replace
from itertools import pairwise
from pathlib import Path

from . import __version__, run, simtime
from .config import Config, load
from .errors import ConfigError, SwingError
from .geo import distance
from .guard import DEFAULT_BURN, DESCENT, GROUND_BURN
from .jobs import JOBS, find
from .link import COMMANDS, Key
from .log import read
from .plan import PatternPlanner
from .replay import page
from .robot import Pool, Report, Robot
from .two import Fleet, FleetReport, learn, save_burn

MISSION = """\
# What the robot is for. See `swing needs` for the choices.
name = "{name}"
job = "{job}"
goal = ""

# Where it flies: [latitude, longitude]. CHANGE THESE before using a real drone.
home = [42.7794, -96.9292]
fence = [[42.7784, -96.9310], [42.7784, -96.9270], [42.7815, -96.9270], [42.7815, -96.9310]]
area = {area}
keep_out = [
  [[42.7799, -96.9287], [42.7799, -96.9284], [42.7802, -96.9284], [42.7802, -96.9287]],
]

# What is on board, best first for each ability.
hardware = [{hardware}]

# "sim" for the simulator. A real one: "mavlink:/dev/ttyACM0"
driver = "sim"

# Nothing can override these, the AI planner included.
[limits]
ceiling = 60    # metres above home
speed = 12      # metres per second
wind = 10       # metres per second
reserve = 0.25  # battery kept back for the trip home
"""

WIDE = "[[42.7797, -96.9300], [42.7797, -96.9280], [42.7806, -96.9280], [42.7806, -96.9300]]"
CLOSE_UP = "[[42.7797, -96.9293], [42.7797, -96.9288], [42.7801, -96.9288], [42.7801, -96.9293]]"  # one battery

INDOOR = """\
# What the robot is for. See `swing needs` for the choices.
name = "{name}"
job = "{job}"
goal = ""

# A map of the building in metres, measured from the charging dock. CHANGE THESE for a real robot.
units = "metres"
home = [0, 0]
fence = [[-1, -1], [12, -1], [12, 8], [-1, 8]]
area = [[1, 1], [11, 1], [11, 7], [1, 7]]
keep_out = [
  [[4, 3], [6, 3], [6, 4.5], [4, 4.5]],  # shelves
]

# What is on board, best first for each ability.
hardware = [{hardware}]

driver = "sim"

# Nothing can override these, the AI planner included.
[limits]
speed = 1.2     # metres per second
reserve = 0.25  # battery kept back for the trip to the dock
margin = 0.3    # metres from walls and shelves to the middle of the robot
"""

TASKS = """
# What to move. `after` waits for other tasks, a higher `priority` goes first.
[[tasks]]
name = "pick A"
at = [2, 6]
do = "load"

[[tasks]]
name = "drop A"
at = [10, 6]
do = "unload"
after = ["pick A"]

[[tasks]]
name = "pick B"
at = [2, 2]
do = "load"
after = ["drop A"]
priority = 5

[[tasks]]
name = "drop B"
at = [10, 2]
do = "unload"
after = ["pick B"]
"""

MAIN = '''\
"""{name}: the only file you need to edit."""

import swing


def setup(robot: swing.Robot) -> None:
    """Connect your hardware here. Each function gets the position it is called at."""
    # robot.attach("rgb_camera", take_photo)
    # robot.every(5, send_status)


if __name__ == "__main__":
    print(swing.run("swing.toml", setup=setup))
'''

FLEET = """
# ---- Swing 2.0: several drones on the same job. Give each its own pad, 15 m or more apart.
# [[fleet]]
# name = "one"
# home = [42.7794, -96.9292]
# driver = "sim"
#
# [[fleet]]
# name = "two"
# home = [42.7794, -96.9288]
# driver = "sim"
"""


def main(argv: Sequence[str] | None = None) -> int:
    args = _arguments().parse_args(argv)
    try:
        return int(args.run(args) or 0)
    except (SwingError, OSError) as e:
        print(f"swing: {e}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("swing: stopped", file=sys.stderr)
        return 130


def _arguments() -> argparse.ArgumentParser:
    top = argparse.ArgumentParser(prog="swing", description="Say what your robot is for, and get the software for it.")
    top.add_argument("--version", action="version", version=__version__)
    commands = top.add_subparsers(required=True, metavar="command")

    def add(name: str, run: object, help: str) -> argparse.ArgumentParser:
        p = commands.add_parser(name, help=help, description=help)
        p.set_defaults(run=run)
        return p

    p = add("needs", _needs, "show what a kind of job needs")
    p.add_argument("job", nargs="?")
    p.add_argument("--have", default="", help="equipment you already have, separated by commas")
    p = add("new", _new, "start a project")
    p.add_argument("folder", type=Path)
    p.add_argument("--job", default="inspection")
    p = add("check", _check, "check a mission without running it")
    p.add_argument("mission", nargs="?", default="swing.toml")
    p = add("run", _run, "run a mission")
    p.add_argument("mission", nargs="?", default="swing.toml")
    p.add_argument("--sim", action="store_true", help="use the simulator whatever the file says")
    p.add_argument("--yes", action="store_true", help="don't ask before moving a real robot")
    p = add("log", _log, "check a log and export it")
    p.add_argument("logs", nargs="+", type=Path)
    p.add_argument("--gpx", type=Path)
    p.add_argument("--geojson", type=Path)
    p.add_argument("--replay", type=Path, help="write a web page that replays it")
    p = add("key", _key, "make a key for sending commands to a moving robot")
    p.add_argument("file", type=Path)
    p.add_argument("--id", default="operator")
    p.add_argument("--may", default=",".join(sorted(COMMANDS)))
    p = add("upgrade", _upgrade, "move a mission to Swing 2.0")
    p.add_argument("mission", nargs="?", default="swing.toml", type=Path)
    p = add("learn", _learn, "learn battery use from logs (Swing 2.0)")
    p.add_argument("mission", type=Path)
    p.add_argument("logs", nargs="+", type=Path)
    return top


def _log_key() -> bytes | None:
    text = os.environ.get("SWING_LOG_KEY")
    if text and len(text) < 32:
        raise ConfigError("SWING_LOG_KEY must be 32 characters or more")
    return text.encode() if text else None


def _needs(args: argparse.Namespace) -> None:
    if not args.job:
        for job in JOBS.values():
            print(f"{job.name:12} {job.summary}")
        return
    job = find(args.job)
    have = {h.strip() for h in args.have.split(",") if h.strip()}
    print(f"{job.name}: {job.summary}\n")
    for need in job.needs:
        got = [a for a in need.anchors if a in have]
        state = "ok     " if got else "MISSING" if need.essential else "extra  "
        print(f"  {state}  {need.ability:9} {' or '.join(need.anchors)}, {need.why}")
    extra = "" if job.body == "ground" else "height, wind, "
    print(f"\nSwing handles: fence, {extra}battery, losing position, routes, tracking, coming home.")
    print("You still handle:")
    for item in job.watch:
        print(f"  - {item}")


def _new(args: argparse.Namespace) -> None:
    job, folder = find(args.job), args.folder
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", folder.name):
        raise ConfigError("use letters, numbers, - and _ in the folder name")
    if folder.exists() and any(folder.iterdir()):
        raise ConfigError(f"{folder} is not empty")
    folder.mkdir(parents=True, exist_ok=True)
    parts = dict.fromkeys(a for need in job.needs if need.essential for a in need.anchors)
    hardware = ", ".join(f'"{a}"' for a in parts)
    area = CLOSE_UP if job.spacing < 10 else WIDE
    text = (INDOOR if job.body == "ground" else MISSION).format(
        name=folder.name, job=job.name, hardware=hardware, area=area
    )
    (folder / "swing.toml").write_text(text + (TASKS if job.name == "transport" else ""), "utf-8")
    (folder / "main.py").write_text(MAIN.format(name=folder.name), "utf-8")
    (folder / ".gitignore").write_text("runs/\n*.key\n", "utf-8")
    print(f"Made {folder}. Next:\n  cd {folder}\n  swing run")


def _check(args: argparse.Namespace) -> int:
    config = load(args.mission)
    if config.fleet:
        plan = simtime.run(Fleet(config).plan())
    else:
        plan = simtime.run(PatternPlanner().plan(config, config.site()))
    robot = Robot(replace(config, driver="sim"))
    problems = [f"no {n.ability}: attach one of {', '.join(n.anchors)}" for n in robot.rig.missing()]
    if not Pool(plan.waypoints).left:
        problems.append("there is nowhere to go inside the allowed area")
    stops = [config.home, *(w.position for w in plan.waypoints), config.home]
    metres = sum(distance(a, b) for a, b in pairwise(stops))
    seconds = metres / config.speed + 2 * config.alt / DESCENT
    burn = GROUND_BURN if config.ground else DEFAULT_BURN
    flights = seconds * burn / (1 - config.limits.reserve)
    print(f"{config.name}: {config.job.name}, {len(plan.waypoints)} stops, {metres / 1000:.1f} km")
    print(
        f"About {seconds / 60:.0f} minutes of moving, {max(1, round(flights + 0.49))} batteries at the cautious default"
    )
    for note in plan.notes:
        print(f"Note: {note}")
    for problem in problems:
        print(f"Problem: {problem}")
    return 1 if problems else 0


def _run(args: argparse.Namespace) -> int:
    mission: str | Config = args.mission
    config = load(args.mission)
    if args.sim:
        pads = tuple(replace(p, driver="sim") for p in config.fleet)
        mission = replace(config, driver="sim", fleet=pads)
    elif config.driver != "sim" or any(p.driver != "sim" for p in config.fleet):
        print("This moves a real robot. Keep people clear and someone ready to take over.")
        if not args.yes and input("Type go to start: ").strip().lower() != "go":
            return 1
    report = run(mission, log_key=_log_key())
    for flight in report.runs if isinstance(report, FleetReport) else (report,):
        _show(flight)
    if report.remaining:
        print(f"{len(report.remaining)} stops left. Run it again with a fresh battery.")
    return 0 if report.ok else 2


def _show(r: Report) -> None:
    print(f"{r.robot}: {r.outcome}, {r.reason}")
    print(f"  {r.visited} stops, {r.seconds / 60:.1f} min, {r.battery_used:.0%} battery, plan by {r.plan}")
    for swing in r.swings:
        print(f"  swing: {swing}")
    print(f"  log: {r.log}")


def _log(args: argparse.Namespace) -> None:
    key = _log_key()
    flights = [read(p, key) for p in args.logs]
    for path, flight in zip(args.logs, flights, strict=True):
        state = "complete" if flight.complete else "INCOMPLETE, it stops too early"
        print(f"{path}: {len(flight.entries)} lines, unchanged, {state}")
    if (args.gpx or args.geojson) and len(flights) > 1:
        raise ConfigError("export one log at a time")
    for target, text in (
        (args.gpx, flights[0].gpx),
        (args.geojson, flights[0].geojson),
        (args.replay, lambda: page(flights)),
    ):
        if target:
            target.write_text(text(), encoding="utf-8")
            print(f"Wrote {target}")


def _key(args: argparse.Namespace) -> None:
    Key.new(args.id, (c.strip() for c in args.may.split(","))).save(args.file)
    print(f"Wrote {args.file}. Keep it secret, and give each person their own.")


def _upgrade(args: argparse.Namespace) -> None:
    if load(args.mission).level == 2:
        print("Already on 2.0.")
        return
    text = args.mission.read_text(encoding="utf-8-sig")
    if re.search(r"(?m)^level\s*=", text):
        text = re.sub(r"(?m)^level\s*=.*$", "level = 2", text, count=1)
    else:
        text = "level = 2\n" + text
    args.mission.write_text(text.rstrip("\n") + "\n" + FLEET, encoding="utf-8")
    load(args.mission)
    print(f"{args.mission} is on Swing 2.0. Everything that worked before still does.")


def _learn(args: argparse.Namespace) -> None:
    if load(args.mission).level != 2:
        raise ConfigError("learning is part of 2.0. Run: swing upgrade")
    burn = learn(args.logs, _log_key())
    target = args.mission.with_suffix(".learned.json")
    save_burn(target, burn)
    print(f"This robot gets about {1 / burn / 60:.0f} minutes from a full battery. Saved to {target}")


if __name__ == "__main__":
    sys.exit(main())
