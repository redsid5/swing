"""The flight record: a GPS track and every decision, one JSON object per line.

Each line's hash covers the line before it, so an edit anywhere breaks the chain. With a
key the hashes can't be recomputed by someone else. Without one, the chain only catches
accidents and careless edits.
"""

from __future__ import annotations

import hashlib
import hmac
import json
import os
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from types import TracebackType
from typing import Any, Self
from xml.sax.saxutils import escape

from .errors import Refused

START = "swing-log-v1"


def _hash(previous: str, body: str, key: bytes | None) -> str:
    data = f"{previous}\n{body}".encode()
    return hmac.new(key, data, hashlib.sha256).hexdigest() if key else hashlib.sha256(data).hexdigest()


class Recorder:
    def __init__(self, path: str | Path, key: bytes | None = None) -> None:
        self.path = Path(path)
        self._key = key
        self._previous = START
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._file = open(os.open(self.path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w", encoding="utf-8")

    def write(self, kind: str, at: float, **data: Any) -> None:
        body = json.dumps({"kind": kind, "at": round(at, 3), **data}, sort_keys=True)
        self._previous = _hash(self._previous, body, self._key)
        self._file.write(json.dumps({"body": body, "hash": self._previous}) + "\n")
        self._file.flush()

    def __enter__(self) -> Self:
        return self

    def __exit__(self, kind: type[BaseException] | None, e: BaseException | None, tb: TracebackType | None) -> None:
        self._file.close()


@dataclass(frozen=True, slots=True)
class Flight:
    """A log that passed its check."""

    entries: tuple[dict[str, Any], ...]
    complete: bool  # False if the log stops before the flight ended

    @property
    def track(self) -> list[dict[str, Any]]:
        return [e for e in self.entries if e["kind"] == "track"]

    def gpx(self) -> str:
        """The GPS track for Google Earth, QGIS and most map tools."""
        name = escape(str(self.entries[0].get("name", "flight")))
        points = "\n".join(
            f'<trkpt lat="{p["lat"]:.7f}" lon="{p["lon"]:.7f}"><ele>{p["alt"]:.1f}</ele>'
            f"<time>{datetime.fromtimestamp(p['at'], UTC).strftime('%Y-%m-%dT%H:%M:%SZ')}</time></trkpt>"
            for p in self.track
        )
        return (
            '<?xml version="1.0" encoding="UTF-8"?>\n'
            '<gpx version="1.1" creator="swing" xmlns="http://www.topografix.com/GPX/1/1">\n'
            f"<trk><name>{name}</name><trkseg>\n{points}\n</trkseg></trk>\n</gpx>\n"
        )

    def geojson(self) -> str:
        line = [[p["lon"], p["lat"], p["alt"]] for p in self.track]
        properties = {"name": self.entries[0].get("name", "flight")}
        geometry = {"type": "LineString", "coordinates": line}
        return json.dumps({"type": "Feature", "properties": properties, "geometry": geometry})


def read(path: str | Path, key: bytes | None = None) -> Flight:
    """Read a log and check every line. Raises `Refused` if anything was changed."""
    entries, previous = [], START
    with open(path, encoding="utf-8") as f:
        for number, line in enumerate(f, 1):
            try:
                item = json.loads(line)
                body = item["body"]
                previous = _hash(previous, body, key)
                if not hmac.compare_digest(previous, item["hash"]):
                    raise ValueError
                entries.append(json.loads(body))
            except (ValueError, KeyError, TypeError) as e:
                raise Refused(f"{path}: line {number} was changed, or this is the wrong key") from e
    if not entries:
        raise Refused(f"{path} is empty")
    return Flight(tuple(entries), entries[-1]["kind"] == "end")
