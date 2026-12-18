"""Tier 2 (e2e_mock): read_depth + get_briefing through real MCP (v1.2).

Also pins the v1.2 driver dispatch fix (D-021): the driver's read_depth
handler must FORWARD the call and return the real payload — in v1.1 it was
silently swallowed by the `else: status` fallback (attempt 11's bug).
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest
from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

from driver.llm_agent import _DriverContext, _handle_read_depth
from driver.replay import json_text

pytestmark = pytest.mark.e2e_mock

REPO_ROOT = Path(__file__).resolve().parents[2]


def _server_args(out: Path) -> list[str]:
    return [
        sys.executable,
        "-m",
        "cli.main",
        "mcp",
        "--env",
        "mock",
        "--task",
        "mock_pick_place",
        "--seed",
        "0",
        "--transport",
        "stdio",
        "--out-dir",
        str(out),
    ]


async def test_read_depth_and_briefing_via_mcp(tmp_path):
    out = tmp_path / "episode"
    args = _server_args(out)
    async with stdio_client(StdioServerParameters(command=args[0], args=args[1:])) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()

            tools = await session.list_tools()
            names = {t.name for t in tools.tools}
            assert {"observe", "act", "status", "finish", "read_depth", "get_briefing"} <= names

            briefing = json_text(await session.call_tool("get_briefing", {}))
            assert briefing["briefing"] and "robot" in briefing["briefing"]
            assert "action_principle" in briefing["briefing"]

            obs = json_text(await session.call_tool("observe", {}))
            assert obs["step"] == 0

            # the scripted scene starts the cube near (0.25, 0.05) — query there
            depth = json_text(
                await session.call_tool(
                    "read_depth",
                    {"camera": "third_person", "region": {"x0": 75, "y0": 28, "x1": 87, "y1": 40}},
                )
            )
            assert depth["outcome"] == "completed"
            assert "center_3d" in depth and len(depth["center_3d"]) == 3
            assert 0 < len(depth["points"]) <= 16
            assert depth["budgets"]["depth_queries"]["used"] == 1
            # v1.2 (D-021): EE-relative companion block through real MCP
            rel = depth["rel"]
            assert rel["frame"] == "ee_snapshot" and rel["arm"] == "robot0"
            assert len(rel["center_3d_rel_ee"]) == 3 and len(rel["closest_3d_rel_ee"]) == 3
            ee_snap = rel["ee_at_snapshot"]["robot0"]
            assert rel["center_3d_rel_ee"] == pytest.approx(
                [depth["center_3d"][i] - ee_snap[i] for i in range(3)], abs=1e-6
            )

            # full-frame query must be rejected and must not consume budget
            big = json_text(
                await session.call_tool(
                    "read_depth",
                    {"camera": "third_person", "region": {"x0": 0, "y0": 0, "x1": 100, "y1": 100}},
                )
            )
            assert big["outcome"] == "rejected" and big["reason"] == "region_too_large"
            st = json_text(await session.call_tool("status", {}))
            assert st["budgets"]["depth_queries"]["used"] == 1

    lines = [
        json.loads(line)
        for line in (out / "decisions.jsonl").read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    assert any(e["type"] == "depth_query" for e in lines)


async def test_driver_read_depth_handler_forwards_via_real_mcp(tmp_path):
    """D-021 regression: the handler forwards args and returns the REAL payload."""
    out = tmp_path / "episode_fwd"
    args = _server_args(out)
    async with stdio_client(StdioServerParameters(command=args[0], args=args[1:])) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()
            await session.call_tool("observe", {})

            log: list[dict] = []
            ctx = _DriverContext(
                session=session, messages=[], log=log.append, tool_names=("read_depth",)
            )
            stop = await _handle_read_depth(
                ctx,
                "call_fwd",
                {"camera": "third_person", "region": {"x0": 75, "y0": 28, "x1": 87, "y1": 40}},
            )
            assert not stop
            # the model-visible tool message must be the actual depth payload
            payload = json.loads(ctx.messages[0]["content"])
            assert payload["outcome"] == "completed"
            assert "center_3d" in payload and "rel" in payload
            # the transcript must carry the real 3D points, not status JSON
            assert log[0]["type"] == "depth_result"
            assert log[0]["center_3d"] == payload["center_3d"]
            assert log[0]["rel"] == payload["rel"]
