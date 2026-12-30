import asyncio
import json
from typing import Any

import pytest
from conftest import box, mission

from swing import simtime
from swing.config import parse
from swing.errors import Refused
from swing.plan import AIPlanner, Plan, read_plan

CONFIG = parse(mission(keep_out=[box(-10, 40, 10, 50)]))
GOOD = {"x": 0, "y": 30, "alt": 20}


def answer(*points: Any) -> str:
    return json.dumps({"waypoints": list(points)})


def test_reads_a_good_answer_inside_chatter() -> None:
    plan = read_plan(f"Sure!\n```json\n{answer(GOOD, {**GOOD, 'act': False})}\n```", CONFIG, CONFIG.site())
    assert plan.source == "ai" and [w.act for w in plan.waypoints] == [True, False]


@pytest.mark.parametrize(
    "text",
    [
        "",
        "no plan today",
        "{}",
        "[" * 100_000,
        "{" * 5000 + "}" * 5000,
        answer(),
        answer(*[GOOD] * 2001),
        answer("up"),
        answer({"x": 0, "y": 30}),
        answer({**GOOD, "disable_fence": True}),
        answer({**GOOD, "alt": 400}),
        answer({**GOOD, "alt": 0}),
        answer({**GOOD, "alt": -5}),
        answer({**GOOD, "x": 1e9}),
        answer({**GOOD, "x": "0"}),
        answer({**GOOD, "x": True}),
        answer({**GOOD, "act": "yes"}),
        answer({**GOOD, "x": 59.5}),  # inside the fence, too close to it
        answer({**GOOD, "y": 45}),  # in the keep_out zone
        answer({**GOOD, "y": 5}),  # acting outside the work area
        '{"waypoints": [{"x": NaN, "y": 30, "alt": 20}]}',
        '{"waypoints": [{"x": Infinity, "y": 30, "alt": 20}]}',
        "x" * 300_000,
    ],
)
def test_bad_answers_are_refused(text: str) -> None:
    with pytest.raises(Refused):
        read_plan(text, CONFIG, CONFIG.site())


def ask(function: Any, **options: Any) -> Plan:
    return simtime.run(AIPlanner(function, **options).plan(CONFIG, CONFIG.site()))


def test_tells_the_model_what_was_wrong_and_tries_again() -> None:
    prompts: list[str] = []

    def model(prompt: str) -> str:
        prompts.append(prompt)
        return answer({**GOOD, "alt": 900} if len(prompts) == 1 else GOOD)

    assert ask(model).source == "ai"
    assert "height must be" in prompts[1]


def test_falls_back_when_the_model_fails_or_hangs() -> None:
    def broken(_: str) -> str:
        raise ConnectionError("offline")

    async def slow(_: str) -> str:
        await asyncio.sleep(3600)
        return ""

    def silent(_: str) -> Any:
        return None

    for function in (broken, slow, silent):
        plan = ask(function)
        assert plan.source == "pattern" and plan.waypoints
        assert "AI plan not used" in plan.notes[-1]
