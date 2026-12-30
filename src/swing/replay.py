"""Turns a flight log into one web page you can open anywhere. No network, no libraries."""

from __future__ import annotations

import json
from collections.abc import Sequence
from importlib.resources import files

from .log import Flight


def page(flights: Sequence[Flight]) -> str:
    kinds = {"start", "zone", "track", "visit", "note", "alarm", "end"}
    data = [[e for e in f.entries if e["kind"] in kinds] for f in flights]
    text = json.dumps(data, separators=(",", ":")).replace("<", "\\u003c")
    template = files(__package__).joinpath("replay.html").read_text(encoding="utf-8")
    return template.replace("/*DATA*/null", text)
