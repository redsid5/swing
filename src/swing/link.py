"""Signed commands, so only people with a key can talk to a drone in flight.

Each message is signed with HMAC-SHA256, names the drone it is for, and carries a time
that must be recent and later than any message already seen from that key. That stops
forged, changed, repeated and redirected commands. It does not hide what is sent: use an
encrypted link if the contents are private.
"""

from __future__ import annotations

import hashlib
import hmac
import json
import os
import secrets
import stat
import time
from collections.abc import Callable, Iterable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from .errors import ConfigError, Refused

COMMANDS = frozenset({"status", "hold", "resume", "return", "land", "avoid"})
MAX_MESSAGE = 16_384
WINDOW_S = 5.0


@dataclass(frozen=True, slots=True)
class Key:
    """A secret and what its holder may do."""

    id: str
    secret: bytes = field(repr=False)
    may: frozenset[str] = COMMANDS

    def __post_init__(self) -> None:
        if len(self.secret) < 32:
            raise ConfigError("a key needs at least 32 bytes")
        if not self.id or not set(self.may) <= COMMANDS:
            raise ConfigError("a key needs an id and known commands")

    @classmethod
    def new(cls, id: str, may: Iterable[str] = COMMANDS) -> Key:
        return cls(id, secrets.token_bytes(32), frozenset(may))

    def save(self, path: str | Path) -> None:
        """Write to a new file only its owner can read."""
        text = json.dumps({"id": self.id, "secret": self.secret.hex(), "may": sorted(self.may)})
        with open(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w", encoding="utf-8") as f:
            f.write(text + "\n")

    @classmethod
    def load(cls, path: str | Path) -> Key:
        path = Path(path)
        try:
            if os.name == "posix" and stat.S_IMODE(path.stat().st_mode) & 0o077:
                raise ConfigError(f"other users can read {path}. Run: chmod 600 {path}")
            data = json.loads(path.read_text(encoding="utf-8"))
            return cls(data["id"], bytes.fromhex(data["secret"]), frozenset(data["may"]))
        except (OSError, ValueError, KeyError, TypeError) as e:
            raise ConfigError(f"cannot read key {path}") from e


@dataclass(frozen=True, slots=True)
class Order:
    key: str
    command: str
    args: dict[str, Any]


def _sign(secret: bytes, body: str) -> str:
    return hmac.new(secret, b"swing-command-v1\n" + body.encode(), hashlib.sha256).hexdigest()


class Remote:
    """The sending side. Give each person or program its own key."""

    def __init__(self, key: Key, drone: str) -> None:
        self._key = key
        self._drone = drone
        self._last = 0

    def message(self, command: str, **args: Any) -> bytes:
        self._last = max(self._last + 1, time.time_ns())
        body = json.dumps({"to": self._drone, "key": self._key.id, "at": self._last, "do": command, "args": args})
        return json.dumps({"body": body, "sig": _sign(self._key.secret, body)}).encode()


class Gate:
    """The receiving side. `open` returns an order or raises `Refused`."""

    def __init__(self, drone: str, keys: Iterable[Key], clock: Callable[[], int] = time.time_ns) -> None:
        self._drone = drone
        self._keys = {k.id: k for k in keys}
        self._clock = clock
        self._seen = dict.fromkeys(self._keys, clock())  # nothing from before we started

    def open(self, raw: bytes) -> Order:
        if len(raw) > MAX_MESSAGE:
            raise Refused("message too long")
        try:
            envelope = json.loads(raw)
            body, sig = envelope["body"], envelope["sig"]
            data = json.loads(body)
            key, at, command, args = self._keys[data["key"]], data["at"], data["do"], data["args"]
            genuine = hmac.compare_digest(_sign(key.secret, body).encode(), sig.encode())
        except (ValueError, KeyError, TypeError, AttributeError, RecursionError) as e:
            raise Refused("message not accepted") from e
        if not genuine or type(at) is not int or not isinstance(args, dict) or data.get("to") != self._drone:
            raise Refused("message not accepted")
        if abs(self._clock() - at) > WINDOW_S * 1e9 or at <= self._seen[key.id]:
            raise Refused("message is too old, too new, or a repeat")
        self._seen[key.id] = at
        if command not in key.may:
            raise Refused(f"this key may not use {command!r}")
        return Order(key.id, command, args)
