"""The equipment on board, and swinging from one anchor to the next when something fails."""

from __future__ import annotations

import asyncio
import inspect
from collections.abc import Awaitable, Callable
from typing import Any

from .errors import SwingError
from .geo import Position
from .jobs import Job, Need

Use = Callable[[Position], Any | Awaitable[Any]]


class AbilityLost(SwingError):
    """Every anchor for an essential ability has failed."""


class Rig:
    def __init__(self, job: Job, tell: Callable[[str], None], timeout: float = 10) -> None:
        self.job = job
        self.swings: list[str] = []
        self._tell = tell
        self._timeout = timeout
        self._parts: dict[str, Use] = {}
        self._failed: set[str] = set()

    def attach(self, name: str, use: Use) -> None:
        self._parts[name] = use

    def anchor(self, need: Need) -> str | None:
        """The best working part for a need."""
        return next((a for a in need.anchors if a in self._parts and a not in self._failed), None)

    def missing(self) -> list[Need]:
        return [n for n in self.job.needs if n.essential and self.anchor(n) is None]

    async def act(self, position: Position, only: str | None = None) -> None:
        """Use every ability the job has here, or only one. Each part gets a second try before we swing."""
        for need in self.job.needs:
            while (only in (None, need.ability)) and (name := self.anchor(need)):
                if await self._try(name, position) or await self._try(name, position):
                    break
                self._failed.add(name)
                following = self.anchor(need)
                if following is None and need.essential:
                    raise AbilityLost(f"{need.ability} lost: {name} failed and nothing else can do it")
                move = f"{need.ability}: {name} -> {following or 'going without'}"
                self.swings.append(move)
                self._tell(f"swing, {move}")

    async def _try(self, name: str, position: Position) -> bool:
        use = self._parts[name]
        try:
            async with asyncio.timeout(self._timeout):
                if inspect.iscoroutinefunction(use):
                    await use(position)
                else:
                    result = await asyncio.to_thread(use, position)
                    if inspect.isawaitable(result):
                        await result
        except Exception as e:  # a broken camera must never take the drone down with it
            self._tell(f"{name} failed: {type(e).__name__}: {e}"[:300])
            return False
        return True
