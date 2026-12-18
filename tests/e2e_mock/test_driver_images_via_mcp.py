"""Tier 2 (e2e_mock): the driver's image path through real MCP (D-023).

Regression for the campaign-defining bug: the MCP server always sent camera
images as ImageContent blocks, but the driver's observe handler only parsed
the text meta — so the model never received a single image across attempts
1-13. This test pins the fix: the handler must deliver named images from the
real MCP server's image blocks.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest
from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

from driver.llm_agent import _DriverContext, _handle_observe

pytestmark = pytest.mark.e2e_mock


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


async def test_driver_observe_delivers_named_images_via_real_mcp(tmp_path):
    out = tmp_path / "episode_img"
    args = _server_args(out)
    async with stdio_client(StdioServerParameters(command=args[0], args=args[1:])) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()

            log: list[dict] = []
            ctx = _DriverContext(session=session, messages=[], log=log.append, tool_names=("observe",))
            stop = await _handle_observe(ctx, "call_img", {})
            assert not stop

            entry = log[0]
            assert entry["type"] == "observe_result"
            # the mock declares two cameras; BOTH must reach the model now
            assert set(entry["image_bytes"]) == {"third_person", "wrist"}
            assert all(n > 0 for n in entry["image_bytes"].values())

            user = ctx.messages[-1]
            assert user["role"] == "user"
            image_entries = [c for c in user["content"] if c["type"] == "image_url"]
            assert len(image_entries) == 2
            for c in image_entries:
                url = c["image_url"]["url"]
                assert url.startswith("data:image/png;base64,")
                # a real rendered frame (the mock wrist renders small; >200
                # chars of base64 rules out an empty/stub payload)
                assert len(url) > 200
