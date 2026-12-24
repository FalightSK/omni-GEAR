"""Driver dispatch completeness (v1.2, D-021).

Regression guard: in v1.1 the inline `else: status` branch silently answered
read_depth calls with session status JSON — attempt 11's six depth queries
never reached the harness. These tests pin the two invariants that make that
class of bug impossible to reintroduce silently:

1. every tool the MCP server registers has a driver handler;
2. malformed read_depth arguments are corrected without an MCP call.
"""

from __future__ import annotations

import asyncio
import json
from types import SimpleNamespace

import pytest

from driver.llm_agent import (
    TOOL_HANDLERS,
    _DriverContext,
    _handle_observe,
    _handle_read_depth,
    observe_images_b64,
    unknown_tool_message,
)
from server.mcp_server import build_mcp

pytestmark = pytest.mark.unit


def _registered_tool_names(session_like: SimpleNamespace) -> set[str]:
    mcp = build_mcp(session_like)  # session object is only touched on calls
    listed = asyncio.run(mcp.list_tools())
    tools = getattr(listed, "tools", listed)  # FastMCP returns list[Tool]
    return {t.name for t in tools}


def test_every_registered_tool_has_a_handler():
    # the registered set differs by configuration (read_reference registers
    # only when a reference is configured — v1.3, D-025); the driver must
    # cover the UNION of both shapes
    missing: set[str] = set()
    for fake in (SimpleNamespace(reference=None), SimpleNamespace(
            reference={"steps": []}, backend=SimpleNamespace(supports_reachability=True))):
        missing |= _registered_tool_names(fake) - set(TOOL_HANDLERS)
    assert not missing, (
        f"driver lacks dispatch handlers for MCP tools: {sorted(missing)} — "
        f"v1.1's silent `else: status` fallback is what hid the read_depth bug"
    )


def test_read_reference_registers_only_when_configured():
    without = _registered_tool_names(SimpleNamespace(reference=None))
    assert "read_reference" not in without
    with_ref = _registered_tool_names(SimpleNamespace(reference={"steps": []}))
    assert "read_reference" in with_ref


def test_handler_map_has_no_stale_entries():
    enabled = SimpleNamespace(reference={"steps": []}, backend=SimpleNamespace(supports_reachability=True))
    extra = set(TOOL_HANDLERS) - _registered_tool_names(enabled)
    # allowed today: none — every driver handler must correspond to a live tool
    assert not extra, f"driver handlers without a registered MCP tool: {sorted(extra)}"


def test_unknown_tool_message_is_strict():
    msg = unknown_tool_message("teleport", ("observe", "act"))
    assert "unknown tool 'teleport'" in msg
    assert "observe, act" in msg
    # must never masquerade as a status answer
    assert "budgets" not in msg.lower()


async def test_read_depth_handler_rejects_malformed_args_without_mcp_call():
    log: list[dict] = []
    ctx = _DriverContext(session=None, messages=[], log=log.append, tool_names=("read_depth",))
    stop = await _handle_read_depth(ctx, "call_1", {"camera": None, "region": "bad"})
    assert not stop
    assert ctx.session is None  # proves no MCP call was attempted
    assert ctx.messages[0]["role"] == "tool"
    assert ctx.messages[0]["tool_call_id"] == "call_1"
    assert "error: read_depth requires" in ctx.messages[0]["content"]
    assert log[0]["outcome"] == "rejected" and log[0]["reason"] == "malformed_args"


class _FakeBlock:
    def __init__(self, kind: str, **kw):
        self.type = kind
        for k, v in kw.items():
            setattr(self, k, v)


class _FakeResult:
    def __init__(self, blocks):
        self.content = blocks
        self.isError = False


class _FakeSession:
    def __init__(self, result):
        self.result = result

    async def call_tool(self, name, args=None):
        assert name == "observe"
        return self.result


async def test_observe_handler_delivers_named_images_from_mcp_blocks():
    """D-023 regression: the driver's ONLY image path is the MCP ImageContent
    blocks. The v1.2-and-earlier handler dropped them silently — the model
    never received a single image across attempts 1-13."""
    meta = {
        "step": 0,
        "frame": "world",
        "proprio": {"arms": {"robot0": {"ee_pos": [0, 0, 0]}}},
        "cameras": {"third_person": "observations/a.png", "wrist": "observations/b.png"},
    }
    fake = _FakeResult(
        [
            _FakeBlock("image", data="QUFB", mimeType="image/png"),  # "AAA"
            _FakeBlock("image", data="QkJC", mimeType="image/png"),  # "BBB"
            _FakeBlock("text", text=json.dumps(meta)),
        ]
    )
    ctx = _DriverContext(session=_FakeSession(fake), messages=[], log=lambda e: None)
    stop = await _handle_observe(ctx, "call_obs", {})
    assert not stop
    user = ctx.messages[-1]
    assert user["role"] == "user"
    kinds = [c["type"] for c in user["content"]]
    assert kinds == ["text", "text", "image_url", "text", "image_url"]
    assert user["content"][1]["text"] == "camera: third_person"
    assert user["content"][3]["text"] == "camera: wrist"
    assert user["content"][2]["image_url"]["url"].endswith("base64,QUFB")
    assert user["content"][4]["image_url"]["url"].endswith("base64,QkJC")


def test_observe_images_extraction_matches_blocks_to_camera_names():
    meta = {"cameras": {"agentview": "f1", "birdview": "f2", "wrist": "f3"}}
    fake = _FakeResult(
        [
            _FakeBlock("image", data="AAA"),
            _FakeBlock("text", text="ignored"),
            _FakeBlock("image", data="BBB"),
            _FakeBlock("image", data="CCC"),
        ]
    )
    images = observe_images_b64(fake, meta)
    assert images == {"agentview": "AAA", "birdview": "BBB", "wrist": "CCC"}
    # names may also arrive as a plain list (driver-facing meta shape)
    images_list = observe_images_b64(fake, {"cameras": ["agentview", "birdview", "wrist"]})
    assert images_list == images


def test_observe_handler_meta_cameras_are_names_not_paths():
    meta = {
        "step": 0,
        "frame": "world",
        "proprio": {"arms": {"robot0": {"ee_pos": [0, 0, 0]}}},
        "cameras": {"third_person": "observations/step_000000_third_person.png"},
    }
    fake = _FakeResult(
        [_FakeBlock("image", data="QUFB"), _FakeBlock("text", text=json.dumps(meta))]
    )
    ctx = _DriverContext(session=_FakeSession(fake), messages=[], log=lambda e: None)
    asyncio.run(_handle_observe(ctx, "c", {}))
    obs_text = ctx.messages[-1]["content"][0]["text"]
    assert '"cameras": ["third_person"]' in obs_text
    assert "observations/" not in obs_text  # file paths never reach the model
