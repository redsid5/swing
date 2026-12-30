"""Runs one mission. The watch, the work and your own tasks all run at the same time."""

from __future__ import annotations

import asyncio
import inspect
import json
import re
import threading
import time
from collections import deque
from collections.abc import Callable, Iterable
from concurrent.futures import Future
from dataclasses import dataclass
from pathlib import Path
from typing import Any, TypeVar

from .config import LOCAL, Config
from .drivers import Driver, Telemetry, open_driver
from .errors import ConfigError, DriverError, PreflightError, Refused
from .geo import Position, circle, distance, ground_distance, inside
from .guard import DEFAULT_BURN, GROUND_BURN, STALE_S, Action, Alarm, Guard
from .link import Gate, Order
from .log import Recorder
from .plan import PatternPlanner, Plan, Planner, Waypoint
from .rig import Rig, Use

TICK_S = 0.2
MAX_ZONES = 50
PATIENCE_S = 30.0  # how long a vehicle may refuse commands before it is told to find its own way home

T = TypeVar("T")


class Pool:
    """Waypoints still to visit. Robots in a fleet share one, and each takes a stretch at a time."""

    def __init__(self, waypoints: Iterable[Waypoint], stretch: int | None = None) -> None:
        self._todo = deque(waypoints)
        self._stretch = stretch or max(1, len(self._todo))
        self._held: dict[str, deque[Waypoint]] = {}

    def take(self, who: str) -> Waypoint | None:
        mine = self._held.setdefault(who, deque())
        if not mine:
            mine.extend(self._todo.popleft() for _ in range(min(self._stretch, len(self._todo))))
        return mine.popleft() if mine else None

    def give_back(self, who: str, waypoint: Waypoint | None = None) -> None:
        """Hand over everything `who` still had, so others can do it."""
        mine = self._held.pop(who, deque())
        self._todo.extendleft(reversed([*([waypoint] if waypoint else []), *mine]))

    @property
    def left(self) -> tuple[Waypoint, ...]:
        return (*(w for mine in self._held.values() for w in mine), *self._todo)


@dataclass(frozen=True, slots=True)
class Report:
    """How a run went."""

    robot: str
    outcome: str  # done, returned, landed or stopped, taken over, or lost
    reason: str
    visited: int
    remaining: tuple[Waypoint, ...]
    seconds: float
    battery_used: float
    swings: tuple[str, ...]
    plan: str
    log: Path

    @property
    def ok(self) -> bool:
        return self.outcome == "done"


class Robot:
    """One vehicle and the job it is on. Use a new one for each run."""

    def __init__(
        self,
        config: Config,
        *,
        driver: Driver | None = None,
        planner: Planner | None = None,
        gate: Gate | None = None,
        burn: float | None = None,
        pool: Pool | None = None,
        log: str | Path | None = None,
        log_key: bytes | None = None,
    ) -> None:
        self.config = config
        self.driver = driver or open_driver(config.driver, config.home, config.ground)
        self.site = config.site()
        self.guard = Guard(
            self.site,
            config.limits,
            config.speed,
            burn or (GROUND_BURN if config.ground else DEFAULT_BURN),
            config.precision,
            config.ground,
        )
        self.rig = Rig(config.job, self._tell)
        if config.driver == "sim":
            for name in config.hardware:
                self.rig.attach(name, _pretend)
        self._planner = planner or PatternPlanner()
        self._gate = gate
        self._pool = pool
        self._log_path = Path(log) if log else None
        self._log_key = log_key
        self._log: Recorder | None = None
        self._extras: list[tuple[float, Callable[[Telemetry], Any]]] = []
        self._loop: asyncio.AbstractEventLoop | None = None
        self._thread = 0
        self._epoch = 0.0
        self._alarm = Alarm(Action.FLY, "")
        self._alarmed = asyncio.Event()
        self._going = asyncio.Event()
        self._going.set()
        self._zones = 0
        self._visited = 0
        self._finished = False

    # ---- What you add

    def attach(self, name: str, use: Use) -> None:
        """Connect a piece of equipment. `use` gets the position each time the job needs it."""
        self.rig.attach(name, use)

    def every(self, seconds: float, task: Callable[[Telemetry], Any]) -> None:
        """Run your own task alongside the flight. If it fails, the flight carries on.

        A plain function gets its own thread, so a slow one can't hold up the safety watch.
        An async one shares the watch's event loop, so it must never block.
        """
        self._extras.append((seconds, task))

    # ---- Talking to it in flight

    def receive(self, message: bytes) -> dict[str, Any]:
        """Handle one signed message from any radio, network or thread. Never raises on bad input."""
        return self._on_loop(lambda: self._receive(message))

    def _receive(self, message: bytes) -> dict[str, Any]:
        if self._gate is None:
            return {"ok": False, "error": "remote control is off"}
        try:
            order = self._gate.open(message)
            return {"ok": True, **self._obey(order)}
        except Refused as e:
            self._tell(f"message refused: {e}")
            return {"ok": False, "error": str(e)}

    def _obey(self, order: Order) -> dict[str, Any]:
        match order.command:
            case "status":
                t = self.driver.telemetry()
                if self.config.units == "metres":
                    x, y = LOCAL.xy(t.position)
                    where = {"x": round(x, 3), "y": round(y, 3)}
                else:
                    where = {"lat": t.position.lat, "lon": t.position.lon, "alt": t.position.alt}
                return {
                    **where, "battery": t.battery,
                    "visited": self._visited, "state": self._alarm.action.name.lower(),
                }  # fmt: skip
            case "hold":
                self._going.clear()
            case "resume":
                self._going.set()
            case "return":
                self._raise(Alarm(Action.RETURN, f"asked by {order.key}"))
            case "land":
                self._raise(Alarm(Action.LAND, f"asked by {order.key}"))
            case "avoid":
                self._avoid(order.args.get("corners"))
        self._tell(f"{order.key}: {order.command}")
        return {}

    def avoid(self, centre: Position, radius: float) -> bool:
        """Report something in the way. The robot plans round it from now on.

        Call this from your own detection code. Returns False if it was known already. This
        is route planning, not a collision stop: keep a bumper or scanner wired to the motors.
        Safe to call from any thread.
        """
        return self._on_loop(lambda: self._meet(centre, radius))

    def _meet(self, centre: Position, radius: float) -> bool:
        spot = self.site.frame.xy(centre)
        if not 0 < radius <= 1000 or any(inside(spot, z) for z in self.site.zones):
            return False
        self._add_zone([self.site.frame.position(c, 0) for c in circle(spot, radius)])
        self._tell(f"obstacle, staying {radius:g} m away from it")
        return True

    def _on_loop(self, call: Callable[[], T]) -> T:
        """Do something on the robot's own thread, so nothing changes halfway through a decision."""
        if self._loop is None or threading.get_ident() == self._thread:
            return call()
        answer: Future[T] = Future()

        def run() -> None:
            try:
                answer.set_result(call())
            except BaseException as e:
                answer.set_exception(e)

        self._loop.call_soon_threadsafe(run)
        return answer.result(timeout=10)

    def _avoid(self, corners: Any) -> None:
        try:
            local = self.config.units == "metres"
            pairs = [(float(a), float(b)) for a, b in corners]
            shape = [LOCAL.position(p, 0) if local else Position(*p) for p in pairs]
        except (TypeError, ValueError) as e:
            raise Refused("avoid needs 3 to 200 corners, written as in swing.toml") from e
        self._add_zone(shape)

    def _add_zone(self, shape: list[Position]) -> None:
        if self._zones >= MAX_ZONES:
            raise Refused("too many zones")
        try:
            self.site.add_zone(shape)
        except ConfigError as e:
            raise Refused(str(e)) from e
        if not self.site.allows((0.0, 0.0)):
            self.site.zones.pop()
            raise Refused("a zone may not cover home")
        self._record("zone", corners=[[round(p.lat, 7), round(p.lon, 7)] for p in shape])
        self._zones += 1  # the current leg notices this and plans a new route

    # ---- The flight

    async def run(self) -> Report:
        """Plan, check, fly, come home. Raises `PreflightError` if it should not take off."""
        await self.driver.connect()
        try:
            self._loop, self._thread = asyncio.get_running_loop(), threading.get_ident()
            plan = Plan((), "shared") if self._pool else await self._planner.plan(self.config, self.site)
            pool = self._pool or Pool(plan.waypoints)
            if problems := self.preflight(pool):
                raise PreflightError(problems)
            with _open_log(self._log_path, self.config.name, self._log_key) as self._log:
                return await self._fly(plan, pool)
        finally:
            self._log = self._loop = None
            await self.driver.close()

    def preflight(self, pool: Pool) -> list[str]:
        """Every reason not to take off."""
        t, limits, out = self.driver.telemetry(), self.config.limits, []
        for need in self.rig.missing():
            out.append(f"no {need.ability}, needed {need.why}. Attach one of: {', '.join(need.anchors)}")
        if not pool.left:
            out.append(
                "there is nowhere to go: the area is outside the fence, or too close to its edge or a keep_out zone"
            )
        if t.age > STALE_S:
            out.append("no fresh data from the vehicle")
        if t.armed or not t.landed:
            out.append("the vehicle is already armed or in the air")
        if t.satellites is not None and (not t.gps_ok or t.satellites < limits.satellites):
            out.append(f"GPS is not ready: {t.satellites} satellites, {limits.satellites} needed")
        elif not t.gps_ok:
            out.append("the robot does not know where it is yet")
        elif (off := ground_distance(t.position, self.config.home)) > self.config.precision * 7:
            out.append(f"the vehicle is {off:.1f} m from the home in swing.toml")
        if t.battery < limits.reserve + 0.15:
            out.append(f"battery is at {t.battery:.0%} or not reported, {limits.reserve + 0.15:.0%} needed")
        if t.wind > limits.wind * 0.8:
            out.append(f"wind is {t.wind:.0f} m/s")
        return out

    async def _fly(self, plan: Plan, pool: Pool) -> Report:
        self._epoch = time.time() - self._now()
        started, battery = self._now(), self.driver.telemetry().battery
        self._record_start(plan, pool)
        if not self.config.ground and self.driver.telemetry().wind == 0:
            self._tell("the vehicle reports no wind at all, so the wind limit may not work")
        watch = asyncio.create_task(self._watch())
        extras = [asyncio.create_task(self._repeat(s, f)) for s, f in self._extras]
        work = asyncio.create_task(self._work(pool))
        try:
            await self._until_alarm(work, watch)
            outcome = await self._recover(watch)
        except asyncio.CancelledError:  # Ctrl+C: bring it home before stopping
            work.cancel()
            self._raise(Alarm(Action.RETURN, "stopped by the program"))
            await self._recover(watch)
            raise
        finally:
            for task in (work, watch, *extras):
                task.cancel()
            await asyncio.gather(work, watch, *extras, return_exceptions=True)
        report = Report(
            robot=self.config.name,
            outcome=outcome,
            reason="job finished" if outcome == "done" else self._alarm.reason,
            visited=self._visited,
            remaining=pool.left if self._pool is None else (),
            seconds=self._now() - started,
            battery_used=battery - self.driver.telemetry().battery,
            swings=tuple(self.rig.swings),
            plan=plan.source,
            log=self._log.path if self._log else Path(),
        )
        self._record("end", outcome=outcome, reason=report.reason, visited=report.visited)
        return report

    async def _until_alarm(self, work: asyncio.Task[None], watch: asyncio.Task[None]) -> None:
        alarmed = asyncio.create_task(self._alarmed.wait())
        try:
            await asyncio.wait({work, watch, alarmed}, return_when=asyncio.FIRST_COMPLETED)
        finally:
            alarmed.cancel()
        if work.done() and (e := work.exception()):
            self._raise(Alarm(Action.RETURN, str(e) or type(e).__name__))
        elif work.done():
            self._finished = True
        elif watch.done():
            self._raise(Alarm(Action.RETURN, "the safety watch stopped"))
        work.cancel()
        await asyncio.gather(work, return_exceptions=True)

    async def _watch(self) -> None:
        """Looks at the vehicle five times a second and keeps the GPS track."""
        noted = -1.0
        while True:
            t, now = self.driver.telemetry(), self._now()
            if t.taken_over:
                self._raise(Alarm(Action.LAND, "someone else took control"))
            elif alarm := self.guard.judge(t, now):
                self._raise(alarm)
            if now - noted >= 1:
                noted = now
                self._record(
                    "track", lat=round(t.position.lat, 7), lon=round(t.position.lon, 7), alt=round(t.position.alt, 1),
                    battery=round(t.battery, 4), speed=round(t.speed, 1), wind=round(t.wind, 1), sats=t.satellites,
                )  # fmt: skip
            await asyncio.sleep(TICK_S)

    async def _repeat(self, seconds: float, task: Callable[[Telemetry], Any]) -> None:
        while True:
            try:
                news = self.driver.telemetry()
                shares = inspect.iscoroutinefunction(task)
                result = task(news) if shares else await asyncio.to_thread(task, news)
                if inspect.isawaitable(result):
                    await result
            except Exception as e:
                self._tell(f"your task {getattr(task, '__name__', 'task')} failed: {type(e).__name__}: {e}"[:300])
            await asyncio.sleep(seconds)

    async def _work(self, pool: Pool) -> None:
        await self.driver.takeoff(self.config.alt)
        await self._until(lambda t: abs(t.position.alt - self.config.alt) < 1, self.config.alt / 0.5 + 30, "take off")
        while waypoint := pool.take(self.config.name):
            here = waypoint.position if self._pool is None else waypoint.position.at(self.config.alt)
            try:
                if await self._go(here):
                    if waypoint.act:
                        await self.rig.act(here, waypoint.do)
                    self._visited += 1
                    self._record("visit", lat=here.lat, lon=here.lon, act=waypoint.act)
            except BaseException:
                pool.give_back(self.config.name, waypoint)
                raise

    async def _go(self, target: Position) -> bool:
        """Fly to a target, going round anything new. False if it can't be reached any more."""
        while True:
            start = self.driver.telemetry().position
            zones = self._zones
            try:
                path = self.site.route(start, target)
            except Refused as e:
                if self.site.breached(start):
                    raise
                self._tell(f"skipped a waypoint: {e}")
                return False
            for leg in path:
                if not await self._leg(leg, zones):
                    break
            else:
                return True

    async def _leg(self, target: Position, zones: int) -> bool:
        """One straight line. False if the map changed on the way."""
        speed, deadline = 0.0, 0.0
        while True:
            t = self.driver.telemetry()
            if zones != self._zones:
                await self.driver.hold()
                return False
            if not self._going.is_set():
                await self.driver.hold()
                await self._going.wait()
                speed = 0.0
            if distance(t.position, target) < self.config.precision:
                return True
            wanted = self.config.speed * self.guard.pace(t.wind)
            if wanted != speed:
                self.guard.check_move(t.position, target, wanted)
                if speed:
                    self._tell(f"wind {t.wind:.0f} m/s, now flying at {wanted:.1f} m/s")
                await self.driver.goto(target, wanted)
                speed = wanted
                deadline = self._now() + distance(t.position, target) / speed * 3 + 30
            if self._now() > deadline:
                raise DriverError("the vehicle is not getting to its waypoint")
            await asyncio.sleep(TICK_S)

    # ---- Getting down

    async def _recover(self, watch: asyncio.Task[None]) -> str:
        """Bring it home, or straight down if the guard says so."""
        if self.driver.telemetry().taken_over:
            return "taken over"
        self._tell(f"heading home: {self._alarm.reason or 'job finished'}")
        if self._alarm.action < Action.LAND:
            home = asyncio.create_task(self._home())
            while not home.done() and self._alarm.action < Action.LAND:
                await asyncio.wait({home}, timeout=TICK_S)
            if home.done() and not home.exception():
                return "done" if self._finished else "returned"
            home.cancel()
            await asyncio.gather(home, return_exceptions=True)
        if self.driver.telemetry().taken_over:
            return "taken over"
        if self.driver.telemetry().age > STALE_S and not self.config.ground:
            return "lost"  # it was told to return; a blind landing order could only make things worse
        self._tell(f"{'stopping' if self.config.ground else 'landing'} now: {self._alarm.reason}")
        down = "stopped" if self.config.ground else "landed"
        return down if await self._down(self.driver.land) else "lost"

    async def _home(self) -> None:
        patience = self._now() + PATIENCE_S
        self._going.set()
        while True:
            t = self.driver.telemetry()
            if t.age >= STALE_S or not t.gps_ok or t.taken_over or self.site.breached(t.position):
                break
            try:
                if ground_distance(t.position, self.site.home) > self.config.precision and not await self._go(
                    self.site.home.at(0 if self.config.ground else max(t.position.alt, 1))
                ):
                    raise Refused("no clear way home")
                if await self._down(self.driver.land):
                    return
                break
            except Refused as e:
                self._tell(f"could not take the planned way home: {e}")
                break
            except DriverError as e:
                # The vehicle's own way home is a straight line that knows nothing about
                # keep_out zones, so a vehicle that is slow to answer gets more chances first.
                if self._now() > patience:
                    self._tell(f"could not take the planned way home: {e}")
                    if not self.site.clear(self.site.frame.xy(self.driver.telemetry().position), (0.0, 0.0)):
                        raise DriverError("its own way home crosses a no-go zone") from e  # so come down here
                    break
                await asyncio.sleep(0.5)
        if self.config.ground:
            raise DriverError("no clear way home")  # driving blind could hit something, so stop instead
        if not await self._down(self.driver.return_home):
            raise DriverError("could not confirm the return home")

    async def _down(self, command: Callable[[], Any]) -> bool:
        """Repeat a command until the vehicle takes it, then wait for the ground."""
        t = self.driver.telemetry()
        limit = (
            self._now()
            + 120
            + t.position.alt / 0.3
            + ground_distance(t.position, self.site.home) / min(1.5, self.config.speed / 3)
        )
        accepted = False
        while self._now() < limit:
            t = self.driver.telemetry()
            if t.age < STALE_S and t.landed and not t.armed:
                return True
            if t.taken_over:
                return False
            if not accepted:
                try:
                    await command()
                    accepted = True
                except DriverError:
                    await asyncio.sleep(1)
            await asyncio.sleep(TICK_S)
        return False

    async def _until(self, ready: Callable[[Telemetry], bool], seconds: float, what: str) -> None:
        limit = self._now() + seconds
        while not ready(self.driver.telemetry()):
            if self._now() > limit:
                raise DriverError(f"the vehicle did not {what} in time")
            await asyncio.sleep(TICK_S)

    # ---- Notes

    def _raise(self, alarm: Alarm) -> None:
        if alarm.action > self._alarm.action:
            self._alarm = alarm
            self._alarmed.set()
            self._record("alarm", action=alarm.action.name.lower(), reason=alarm.reason)

    def _tell(self, text: str) -> None:
        self._record("note", text=text)

    def _record(self, kind: str, **data: Any) -> None:
        if self._log:
            try:
                self._log.write(kind, self._epoch + self._now(), **data)
            except OSError:
                pass  # a full disk must not end a flight

    def _record_start(self, plan: Plan, pool: Pool) -> None:
        def corners(shape: Iterable[tuple[float, float]]) -> list[list[float]]:
            points = (self.site.frame.position(p, 0) for p in shape)
            return [[round(p.lat, 7), round(p.lon, 7)] for p in points]

        self._record(
            "start", name=self.config.name, job=self.config.job.name, plan=plan.source, notes=list(plan.notes),
            home=[self.config.home.lat, self.config.home.lon], fence=corners(self.site.fence),
            keep_out=[corners(z) for z in self.site.zones], waypoints=len(pool.left),
        )  # fmt: skip

    @staticmethod
    def _now() -> float:
        return asyncio.get_running_loop().time()

    def __repr__(self) -> str:
        return f"Robot({json.dumps(self.config.name)}, job={self.config.job.name})"


def _open_log(path: Path | None, name: str, key: bytes | None) -> Recorder:
    """Open the given file, or a new one in runs/. A mission file's name can't choose the folder."""
    plain = re.sub(r"[^A-Za-z0-9_-]+", "-", name).strip("-")[:60] or "robot"
    stem, number = f"{plain}-{time.strftime('%Y%m%d-%H%M%S')}", 1
    while True:
        target = path or Path("runs", f"{stem}{f'-{number}' if number > 1 else ''}.jsonl")
        try:
            return Recorder(target, key)
        except FileExistsError as e:
            if path or not target.exists():
                raise ConfigError(f"cannot write the log {target}: something with that name is already there") from e
            number += 1
        except OSError as e:
            raise ConfigError(f"cannot write the log {target}: {e.strerror}") from e


async def _pretend(_: Position) -> None:
    """Stands in for equipment in the simulator."""
    await asyncio.sleep(0.5)
