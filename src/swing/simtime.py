"""Runs a simulation as fast as the computer can, with the same code that flies in real time."""

from __future__ import annotations

import asyncio
import selectors
import time
from collections.abc import Coroutine
from typing import Any, TypeVar

T = TypeVar("T")


class _Selector(selectors.DefaultSelector):
    loop: VirtualLoop

    def select(self, timeout: float | None = None) -> Any:
        loop = self.loop
        # Real work outside the simulation, such as a model call, still takes real time.
        waiting = loop.outside > 0 or len(self.get_map()) > 1
        if timeout is not None and timeout > 0 and not waiting:
            loop.now += timeout
            return super().select(0)
        started = time.monotonic()
        ready = super().select(timeout)
        loop.now += time.monotonic() - started
        return ready


class VirtualLoop(asyncio.SelectorEventLoop):
    """An event loop whose clock jumps ahead instead of waiting."""

    def __init__(self) -> None:
        selector = _Selector()
        selector.loop = self
        self.now = 0.0
        self.outside = 0
        super().__init__(selector)

    def time(self) -> float:
        return self.now

    def run_in_executor(self, executor: Any, func: Any, *args: Any) -> Any:  # type: ignore[override]
        future = super().run_in_executor(executor, func, *args)
        self.outside += 1
        future.add_done_callback(self._back)
        return future

    def _back(self, _: Any) -> None:
        self.outside -= 1


def run(work: Coroutine[Any, Any, T]) -> T:
    with asyncio.Runner(loop_factory=VirtualLoop) as runner:
        try:
            return runner.run(work)
        finally:
            loop = runner.get_loop()
            assert isinstance(loop, VirtualLoop)
            loop.outside += 1  # closing down waits for real threads
