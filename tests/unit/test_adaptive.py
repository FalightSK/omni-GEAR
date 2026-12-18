"""Adaptive goals must expire and stop before another MCP motion."""
from __future__ import annotations

import time
from types import SimpleNamespace

import pytest

from cli.main import build_parser
from driver import adaptive
from driver.grounding import Grounding

pytestmark = pytest.mark.unit


@pytest.fixture
def ctx():
    ground = Grounding(limits={k: {"max_delta_pos_m": [0.04]*3} for k in ("a", "b")})
    ground.snapshot({"step": 17, "proprio": {"arms": {
        "a": {"ee_pos": [0, 0, 1.1], "ee_z_above_floor_m": 0.1},
        "b": {"ee_pos": [0, 0.5, 1.1], "ee_z_above_floor_m": 0.1},
    }}}, {})
    state = adaptive.State(time.monotonic()+50)
    state.refresh(ground)
    return SimpleNamespace(adaptive=state, grounding=ground, actions=0,
                           recovery=SimpleNamespace(remaining=7), tool_names=("read_depth",),
                           paired_regions={}, visual_regions={"X": {"x0": 2}})


def goal(**kw):
    return {"arm": "a", "offset": [0, 0, 0.07], "frame": 1, "max_actions": 4, **kw}


def test_only_current_snapshot_and_whole_exchanges_are_offered():
    log = [{"role": "system", "content": "task"}]
    for i in range(6):
        log.extend([
            {"role": "user", "content": [{"text": f"Current frame {i}."}, {"type": "image_url"}]},
            {"role": "assistant", "tool_calls": [{"id": i}]},
            {"role": "tool", "tool_call_id": i, "content": "done"},
        ])
    short = adaptive.history(log)
    assert [m for m in short if m["role"] == "user"] == [log[-3]]
    assert [m["tool_call_id"] for m in short if m["role"] == "tool"] == [3, 4, 5]
    assert [m["tool_calls"][0]["id"] for m in short if m["role"] == "assistant"] == [3, 4, 5]


@pytest.mark.parametrize("cmd,option", [("bench", "--out-root"), ("drive", "--out-dir")])
def test_policy_opt_in(cmd, option):
    parser = build_parser()
    args = [cmd, option, "result", "--env", "mock", "--task", "mock_pick_place"]
    assert parser.parse_args(args).policy == "assisted"
    assert parser.parse_args([*args, "--policy", "adaptive"]).policy == "adaptive"


@pytest.mark.parametrize("kw", [
    {"offset": [0, True, 0]}, {"offset": [0, float("nan"), 0]}, {"offset": [1, 2]},
    {"offset": [0, 0, -0.2]}, {"arm": "c"}, {"region": "?"}, {"max_actions": 8},
    {"max_actions": True}, {"frame": 0}, {"frame": True}, {"extra": 1},
])
async def test_invalid_before_motion(ctx, kw):
    with pytest.raises(adaptive.Interrupted):
        await adaptive.position(ctx, goal(**kw), None, None)


async def test_motion_uses_current_error_and_leaves_other_arm_still(ctx):
    commands = []

    async def act(c, cmd, phase):
        assert phase == "position"
        assert cmd["arms"]["b"] == {}
        _, _, dz = cmd["arms"]["a"]["delta_pos"]
        commands.append(dz)
        c.grounding.positions["a"][2] += 0.035
        c.actions += 1
        return {"outcome": "completed"}, False

    assert await adaptive.position(ctx, goal(), act, None) == ("reached", False)
    assert commands == pytest.approx([0.04, 0.035])


@pytest.mark.parametrize("event", ["cancel", "expiry", "stall", "timeout"])
async def test_interrupt_before_second_action(ctx, event):
    async def act(c, cmd, phase):
        c.actions += 1
        if event != "stall":
            c.grounding.positions["a"][2] += 0.02
        if event == "cancel":
            c.adaptive.cancel()
        if event == "timeout":
            c.adaptive.deadline = 0
        return {"outcome": "completed"}, False

    with pytest.raises(adaptive.Interrupted):
        await adaptive.position(ctx, goal(max_actions=1 if event == "expiry" else 3), act, None)
    assert ctx.actions == 1


async def test_expired_letter_and_stale_depth(ctx):
    async def sample(c, camera, patch):
        assert patch == {"x0": 2}
        return {"outcome": "completed", "step": 16, "center_3d": [0, 0, 1.02]}

    with pytest.raises(adaptive.Interrupted, match="depth"):
        await adaptive.position(ctx, goal(region="X"), None, sample)
    ctx.grounding.generation += 1
    with pytest.raises(adaptive.Interrupted, match="Expired frame"):
        await adaptive.position(ctx, goal(region="X"), None, None)
