"""D-039 state echo: rolling depth history + last-close note.

Regression guard for the within-episode memory aid: the driver must keep a
deduplicated rolling record of the model's own depth reads and the last close
outcome, and inject them into act results as `state_notes` — so the model can
consult its own findings instead of re-probing (j5-class failures).
"""

from __future__ import annotations

import asyncio
import json
from types import SimpleNamespace

import pytest

from driver.llm_agent import TOOL_HANDLERS, _DriverContext, _handle_act, _handle_read_depth

pytestmark = pytest.mark.unit


def _ctx() -> _DriverContext:
    return _DriverContext(session=None, messages=[], log=lambda _e: None)


def test_note_depth_deduplicates_identical_reads():
    ctx = _ctx()
    read = {"center_3d": [0.1, 0.2, 0.9], "closest_3d": [0.1, 0.2, 0.95]}
    for _ in range(3):
        ctx.note_depth(1, "birdview", read["center_3d"], read["closest_3d"], None)
    assert len(ctx.depth_history) == 1
    ctx.note_depth(4, "birdview", [0.11, 0.2, 0.9], read["closest_3d"], None)
    assert len(ctx.depth_history) == 2
    assert ctx.depth_history[-1]["turn"] == 4


def test_note_depth_keeps_a_rolling_window():
    ctx = _ctx()
    for i in range(8):
        ctx.note_depth(i, "birdview", [0.1 + i * 0.01, 0.2, 0.9], None, None)
    assert len(ctx.depth_history) <= 4


def test_state_notes_empty_when_nothing_learned():
    ctx = _ctx()
    assert ctx.state_notes() == {}


def test_state_notes_include_depth_and_close():
    ctx = _ctx()
    ctx.note_depth(2, "birdview", [0.1, 0.2, 0.9], [0.1, 0.2, 0.95], None)
    ctx.last_close = {"turn": 3, "gripper_ratio": 0.12}
    notes = ctx.state_notes()
    assert notes["recent_depth_reads"][0]["camera"] == "birdview"
    assert notes["last_close"]["gripper_ratio"] == 0.12


def test_act_handler_injects_state_notes_into_result(monkeypatch):
    feedback = {
        "outcome": "completed",
        "arms": {"robot0": {"gripper_ratio": 0.5, "ee_pos": [0.0, 0.0, 1.0]}},
    }

    class _FakeSession:
        async def call_tool(self, name, args):
            assert name == "act"
            return SimpleNamespace(
                content=[SimpleNamespace(type="text", text=json.dumps(feedback))]
            )

    ctx = _ctx()
    ctx.session = _FakeSession()
    ctx.note_depth(1, "birdview", [0.1, 0.2, 0.9], None, None)
    ctx.messages.append({"role": "user", "content": "go"})

    async def run():
        return await _handle_act(
            ctx, "call1", {"arms": {"robot0": {"delta_pos": [0, 0, 0], "gripper": 1.0}}}
        )

    ended = asyncio.run(run())
    assert ended is False
    tool_msg = ctx.messages[-1]
    assert tool_msg["role"] == "tool"
    payload = json.loads(tool_msg["content"])
    assert "state_notes" in payload
    assert payload["state_notes"]["recent_depth_reads"][0]["center_3d"] == [0.1, 0.2, 0.9]
    # the close was tracked
    assert payload["state_notes"]["last_close"]["gripper_ratio"] == 0.5


def test_act_handler_without_notes_omits_the_key(monkeypatch):
    feedback = {"outcome": "completed", "arms": {"robot0": {"gripper_ratio": 0.5}}}

    class _FakeSession:
        async def call_tool(self, name, args):
            return SimpleNamespace(
                content=[SimpleNamespace(type="text", text=json.dumps(feedback))]
            )

    ctx = _ctx()
    ctx.session = _FakeSession()

    async def run():
        return await _handle_act(
            ctx, "call1", {"arms": {"robot0": {"delta_pos": [0, 0, 0], "gripper": 0.0}}}
        )

    asyncio.run(run())
    payload = json.loads(ctx.messages[-1]["content"])
    assert "state_notes" not in payload


def test_read_depth_handler_records_history(monkeypatch):
    depth_payload = {
        "outcome": "ok",
        "center_3d": [0.1, 0.2, 0.9],
        "closest_3d": [0.1, 0.2, 0.95],
        "rel": {},
    }

    class _FakeSession:
        async def call_tool(self, name, args):
            assert name == "read_depth"
            return SimpleNamespace(
                content=[SimpleNamespace(type="text", text=json.dumps(depth_payload))]
            )

    ctx = _ctx()
    ctx.session = _FakeSession()

    async def run():
        return await _handle_read_depth(
            ctx, "call1", {"camera": "birdview", "region": {"x0": 0, "y0": 0, "x1": 8, "y1": 8}}
        )

    asyncio.run(run())
    assert ctx.depth_history and ctx.depth_history[0]["camera"] == "birdview"
    # and every registered tool still has a handler (dispatch invariant intact)
    assert "read_depth" in TOOL_HANDLERS and "act" in TOOL_HANDLERS
