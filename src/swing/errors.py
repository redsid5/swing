"""Every error Swing raises on purpose."""

from __future__ import annotations

import difflib
from collections.abc import Iterable


class SwingError(Exception):
    """Base class. Catch this to catch them all."""


class ConfigError(SwingError):
    """The mission file is wrong."""


class PreflightError(SwingError):
    """The drone is not allowed to take off. `problems` lists every reason."""

    def __init__(self, problems: list[str]) -> None:
        super().__init__("not safe to take off:\n" + "\n".join(f"  - {p}" for p in problems))
        self.problems = problems


class Refused(SwingError):
    """A move or a command broke a safety or security rule."""


class DriverError(SwingError):
    """The vehicle did not do what it was told, or could not be reached."""


def did_you_mean(typed: str, known: Iterable[str]) -> str:
    """A hint to end an error message with, or nothing if no known word is close."""
    close = difflib.get_close_matches(typed, list(known), n=1)
    return f" Did you mean {close[0]}?" if close else ""
