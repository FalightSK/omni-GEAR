"""Tier 2 (e2e_mock): read_reference via real MCP (v1.3, D-025)."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest
from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

from driver.replay import json_text

pytestmark = pytest.mark.e2e_mock


def _server_args(out: Path, reference: Path) -> list[str]:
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
        "--reference",
        str(reference),
        "--transport",
        "stdio",
        "--out-dir",
        str(out),
    ]


def _mock_reference(tmp_path: Path) -> Path:
    package = {
        "schema_version": "pai-reference-v1",
        "task": "mock_pick_place",
        "kind": "text_steps",
        "steps": [
            {"title": "hover over the cube", "detail": "move above the cube first"},
            {"title": "descend and close", "detail": "lower then set gripper=1.0"},
            {"title": "carry to the target", "detail": "move above the green pad"},
            {"title": "open", "detail": "set gripper=0.0 near the surface"},
        ],
        "notes": ["budget is 40 acts"],
    }
    path = tmp_path / "mock_pick_place.json"
    path.write_text(json.dumps(package), encoding="utf-8")
    return path


async def test_reference_one_time_via_real_mcp(tmp_path):
    reference = _mock_reference(tmp_path)
    out = tmp_path / "episode"
    args = _server_args(out, reference)
    async with stdio_client(StdioServerParameters(command=args[0], args=args[1:])) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()

            tools = await session.list_tools()
            names = {t.name for t in tools.tools}
            assert "read_reference" in names

            # briefing carries computed camera parameters (D-024)
            briefing = json_text(await session.call_tool("get_briefing", {}))
            cp = briefing["briefing"]["scene"]["camera_parameters"]
            assert "third_person" in cp and "image_up_world" in cp["third_person"]

            first = json_text(await session.call_tool("read_reference", {}))
            assert first["outcome"] == "completed"
            assert first["reference"]["task"] == "mock_pick_place"
            assert len(first["reference"]["steps"]) == 4

            second = json_text(await session.call_tool("read_reference", {}))
            assert second["outcome"] == "rejected"
            assert second["reason"] == "reference_already_delivered"

            await session.call_tool("finish", {"reason": "reference_test"})

    lines = [
        json.loads(line)
        for line in (out / "decisions.jsonl").read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    delivered = [e for e in lines if e["type"] == "reference_delivered"]
    assert any(e["payload"].get("outcome") == "completed" for e in delivered)


async def test_no_reference_tool_when_unconfigured(tmp_path):
    out = tmp_path / "episode_noref"
    args = [
        sys.executable, "-m", "cli.main", "mcp", "--env", "mock", "--task", "mock_pick_place",
        "--seed", "0", "--transport", "stdio", "--out-dir", str(out),
    ]
    async with stdio_client(StdioServerParameters(command=args[0], args=args[1:])) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()
            tools = await session.list_tools()
            names = {t.name for t in tools.tools}
            assert "read_reference" not in names
