"""Drives ArduPilot multicopters and rovers over MAVLink, using guided mode.

Swing yields the moment the flight mode is changed by anyone else, so the pilot's switch
and the autopilot's own failsafes always win.
"""

from __future__ import annotations

import asyncio
import os
from dataclasses import dataclass
from typing import Any

from ..errors import ConfigError, DriverError
from ..geo import Position
from .base import Telemetry

os.environ.setdefault("MAVLINK20", "1")
try:
    from pymavlink import mavutil
except ImportError as e:
    raise ConfigError("the MAVLink driver needs: pip install 'swing-drone[mavlink]'") from e

mav = mavutil.mavlink


@dataclass(frozen=True, slots=True)
class Modes:
    """ArduPilot numbers its modes differently on each kind of vehicle."""

    guided: int
    home: int
    stop: int


COPTER = Modes(guided=4, home=6, stop=9)
ROVER = Modes(guided=15, home=11, stop=4)
POSITION_ONLY = 0b110111111000
MULTICOPTERS = {
    mav.MAV_TYPE_QUADROTOR, mav.MAV_TYPE_HEXAROTOR, mav.MAV_TYPE_OCTOROTOR,
    mav.MAV_TYPE_TRICOPTER, mav.MAV_TYPE_COAXIAL, mav.MAV_TYPE_DODECAROTOR,
}  # fmt: skip
STREAMS = {
    mav.MAVLINK_MSG_ID_GLOBAL_POSITION_INT: 5, mav.MAVLINK_MSG_ID_GPS_RAW_INT: 2, mav.MAVLINK_MSG_ID_SYS_STATUS: 2,
    mav.MAVLINK_MSG_ID_EXTENDED_SYS_STATE: 2, mav.MAVLINK_MSG_ID_WIND: 1,
}  # fmt: skip


class MavlinkDriver:
    """`signing_key` is the 32-byte MAVLink 2 key set on the vehicle, or SWING_MAVLINK_KEY as hex."""

    def __init__(self, port: str, signing_key: bytes | None = None, baud: int = 115200, ground: bool = False) -> None:
        self._ground = ground
        self._modes = ROVER if ground else COPTER
        self._port = port
        self._baud = baud
        text = os.environ.get("SWING_MAVLINK_KEY")
        try:
            self._key = signing_key or (bytes.fromhex(text) if text else None)
        except ValueError as e:
            raise ConfigError("SWING_MAVLINK_KEY must be hex") from e
        if self._key is not None and len(self._key) != 32:
            raise ConfigError("the MAVLink signing key must be 32 bytes")
        self._link: Any = None
        self._tasks: list[asyncio.Task[None]] = []
        self._latest: dict[str, Any] = {}
        self._heard = 0.0
        self._target = 0
        self._mode: int | None = None  # the mode we asked for
        self._taken_over = False
        self._acks: dict[int, asyncio.Future[int]] = {}

    async def connect(self) -> None:
        def dial() -> Any:
            return mavutil.mavlink_connection(
                self._port, baud=self._baud, source_system=245, source_component=mav.MAV_COMP_ID_ONBOARD_COMPUTER,
                dialect="ardupilotmega",
            )  # fmt: skip

        try:
            self._link = await asyncio.to_thread(dial)
        except Exception as e:
            raise DriverError(f"cannot open {self._port}: {e}") from e
        if self._key:
            self._link.setup_signing(self._key, sign_outgoing=True)
        self._tasks = [asyncio.create_task(self._read()), asyncio.create_task(self._beat())]
        await self._wait(lambda: "HEARTBEAT" in self._latest, 30, "no autopilot answered")
        beat = self._latest["HEARTBEAT"]
        wanted = {mav.MAV_TYPE_GROUND_ROVER} if self._ground else MULTICOPTERS
        if beat.autopilot != mav.MAV_AUTOPILOT_ARDUPILOTMEGA or beat.type not in wanted:
            raise DriverError(f"this job needs an ArduPilot {'rover' if self._ground else 'multicopter'}")
        for message, rate in STREAMS.items():
            await self._command(mav.MAV_CMD_SET_MESSAGE_INTERVAL, message, 1_000_000 / rate, optional=True)
        needed = {"GLOBAL_POSITION_INT", "GPS_RAW_INT", "SYS_STATUS"} | (
            set() if self._ground else {"EXTENDED_SYS_STATE"}
        )
        await self._wait(lambda: needed <= set(self._latest), 30, "the autopilot is not sending its state")

    async def close(self) -> None:
        for task in self._tasks:
            task.cancel()
        await asyncio.gather(*self._tasks, return_exceptions=True)
        if self._link:
            self._link.close()

    def telemetry(self) -> Telemetry:
        m, where, gps = self._latest, self._latest["GLOBAL_POSITION_INT"], self._latest["GPS_RAW_INT"]
        wind = m.get("WIND")
        armed = bool(m["HEARTBEAT"].base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
        return Telemetry(
            position=Position(where.lat / 1e7, where.lon / 1e7, 0 if self._ground else where.relative_alt / 1000),
            age=asyncio.get_running_loop().time() - self._heard,
            battery=max(0, m["SYS_STATUS"].battery_remaining) / 100,  # -1 means unknown, which blocks takeoff
            gps_ok=gps.fix_type >= mav.GPS_FIX_TYPE_3D_FIX,
            satellites=gps.satellites_visible if gps.satellites_visible < 255 else 0,
            speed=(where.vx**2 + where.vy**2) ** 0.5 / 100,
            wind=wind.speed if wind else 0.0,
            armed=armed,
            landed=not armed
            if self._ground
            else m["EXTENDED_SYS_STATE"].landed_state == mav.MAV_LANDED_STATE_ON_GROUND,
            taken_over=self._taken_over,
        )

    async def takeoff(self, alt: float) -> None:
        await self._set_mode(self._modes.guided)
        for attempt in range(20):  # the autopilot runs its own checks and refuses until they pass
            try:
                await self._command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
                break
            except DriverError:
                if attempt == 19:
                    raise
                await asyncio.sleep(2)
        if self._ground:
            return
        await self._command(mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt)
        await self._wait(lambda: not self.telemetry().landed, 20, "the vehicle did not leave the ground")

    async def goto(self, target: Position, speed: float) -> None:
        self._must_have_control()
        if self._ground:  # a rover only takes a speed once it has somewhere to go
            self._send_target(target)
        await self._command(mav.MAV_CMD_DO_CHANGE_SPEED, 1, speed, -1)
        if not self._ground:
            self._send_target(target)

    async def hold(self) -> None:
        self._must_have_control()
        self._send_target(self.telemetry().position)

    async def return_home(self) -> None:
        await self._set_mode(self._modes.home)

    async def land(self) -> None:
        await self._set_mode(self._modes.stop)
        if self._ground:
            await self._command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 0)

    # ---- MAVLink

    def _send_target(self, p: Position) -> None:
        self._link.mav.set_position_target_global_int_send(
            0, self._target, 1, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, POSITION_ONLY,
            round(p.lat * 1e7), round(p.lon * 1e7), p.alt, 0, 0, 0, 0, 0, 0, 0, 0,
        )  # fmt: skip

    def _must_have_control(self) -> None:
        if self._taken_over:
            raise DriverError("someone else took control")

    async def _set_mode(self, mode: int) -> None:
        self._must_have_control()
        before, self._mode = self._mode, None  # don't mistake our own change for someone else's
        try:
            await self._command(mav.MAV_CMD_DO_SET_MODE, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode)
            await self._wait(lambda: self._latest["HEARTBEAT"].custom_mode == mode, 5, "the mode did not change")
        except DriverError:
            self._mode = before
            raise
        self._mode = mode

    async def _command(self, command: int, *params: float, optional: bool = False) -> None:
        """Send a command until it is acknowledged. Raises if it is refused."""
        values = [*params, *[0.0] * (7 - len(params))]
        for attempt in range(4):
            answer = self._acks[command] = asyncio.get_running_loop().create_future()
            self._link.mav.command_long_send(self._target, 1, command, attempt, *values)
            try:
                async with asyncio.timeout(1.5):
                    result = await answer
            except TimeoutError:
                continue
            finally:
                self._acks.pop(command, None)
            if result != mav.MAV_RESULT_ACCEPTED and not optional:
                raise DriverError(f"command {command} was refused with result {result}")
            return
        if not optional:
            raise DriverError(f"no answer to command {command}")

    async def _wait(self, ready: Any, seconds: float, problem: str) -> None:
        try:
            async with asyncio.timeout(seconds):
                while not ready():
                    await asyncio.sleep(0.05)
        except TimeoutError as e:
            raise DriverError(problem) from e

    async def _beat(self) -> None:
        while True:
            self._link.mav.heartbeat_send(
                mav.MAV_TYPE_ONBOARD_CONTROLLER, mav.MAV_AUTOPILOT_INVALID, 0, 0, mav.MAV_STATE_ACTIVE
            )
            await asyncio.sleep(1)

    async def _read(self) -> None:
        while True:
            while message := self._link.recv_match(blocking=False):
                self._take(message)
            await asyncio.sleep(0.01)

    def _take(self, message: Any) -> None:
        kind = message.get_type()
        if kind == "BAD_DATA" or message.get_srcComponent() != mav.MAV_COMP_ID_AUTOPILOT1:
            return
        if not self._target and kind == "HEARTBEAT":
            self._target = message.get_srcSystem()
        if message.get_srcSystem() != self._target:
            return
        self._heard = asyncio.get_running_loop().time()
        self._latest[kind] = message
        if kind == "COMMAND_ACK":
            answer = self._acks.get(message.command)
            if answer and not answer.done() and message.result != mav.MAV_RESULT_IN_PROGRESS:
                answer.set_result(message.result)
        elif kind == "HEARTBEAT" and self._mode is not None and message.custom_mode != self._mode:
            self._taken_over = True
