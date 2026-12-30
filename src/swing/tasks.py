"""Puts named tasks in a sensible order: what must come first, then priority, then distance."""

from __future__ import annotations

from collections.abc import Collection, Sequence
from dataclasses import dataclass
from graphlib import CycleError, TopologicalSorter

from .errors import ConfigError
from .geo import Position, ground_distance


@dataclass(frozen=True, slots=True)
class Task:
    """One thing to do at one place. `do` is an ability the job lists, such as "load"."""

    name: str
    at: Position
    do: str
    after: tuple[str, ...] = ()
    priority: float = 0


def check(tasks: Sequence[Task], abilities: Collection[str]) -> None:
    names = [t.name for t in tasks]
    if len(set(names)) != len(names):
        raise ConfigError("task names must be different")
    for t in tasks:
        if t.do not in abilities:
            raise ConfigError(f"task {t.name}: this job can't {t.do!r}. Choose from {', '.join(sorted(abilities))}")
        if missing := set(t.after) - set(names):
            raise ConfigError(f"task {t.name} waits for unknown {', '.join(sorted(missing))}")
    try:
        TopologicalSorter({t.name: t.after for t in tasks}).prepare()
    except CycleError as e:
        raise ConfigError(f"tasks wait for each other: {' -> '.join(e.args[1])}") from e


def order(tasks: Sequence[Task], start: Position) -> list[Task]:
    """Of the tasks that are ready, take the highest priority, and the nearest among equals."""
    graph = TopologicalSorter({t.name: t.after for t in tasks})
    graph.prepare()
    by_name = {t.name: t for t in tasks}
    ready: list[Task] = []
    out: list[Task] = []
    here = start
    while graph.is_active():
        ready += [by_name[n] for n in graph.get_ready()]
        chosen = min(ready, key=lambda t: (-t.priority, ground_distance(here, t.at), t.name))
        ready.remove(chosen)
        out.append(chosen)
        here = chosen.at
        graph.done(chosen.name)
    return out
