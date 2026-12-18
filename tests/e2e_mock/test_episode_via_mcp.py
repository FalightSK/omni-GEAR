"""Tier 2 (e2e_mock): scripted client drives a full episode via MCP.

This is the Phase 0 exit criterion: a real MCP client (official SDK) connects
to the server as a stdio subprocess, completes the mock pick-place task, and
the recorded artifacts (result.json, decisions.jsonl, observations/) are valid.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest
from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

from driver.replay import json_text, run_scripted_episode

pytestmark = pytest.mark.e2e_mock

REPO_ROOT = Path(__file__).resolve().parents[2]
CONFIG_ROOT = REPO_ROOT / "configs"


def _server_args(out: Path, extra: list[str] | None = None) -> list[str]:
    args = [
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
    return args + (extra or [])


def _read_result(out: Path) -> dict:
    return json.loads((out / "result.json").read_text(encoding="utf-8"))


async def test_full_mock_episode_via_mcp(tmp_path):
    out = tmp_path / "episode"
    summary = await run_scripted_episode(_server_args(out))

    assert summary["success"] is True, summary
    # the mock environment judges success during the act, so the environment
    # itself ends the episode before the client's finish call
    assert summary["stop_reason"] == "environment_ended"
    assert summary["model_actions_used"] <= summary["model_actions_limit"]

    result = _read_result(out)
    assert result["success"] is True
    assert result["reason"] == "task_complete"
    assert result["stop_reason"] == "environment_ended"
    assert result["budgets"]["model_actions"]["used"] == result["counts"]["act_accepted"]

    # decisions.jsonl: valid JSON lines, more events than accepted actions
    raw = (out / "decisions.jsonl").read_text(encoding="utf-8")
    lines = [line for line in raw.splitlines() if line.strip()]
    parsed = [json.loads(line) for line in lines]
    assert len(parsed) >= result["counts"]["act_accepted"] + 3  # session_start, observations, result...
    types = [e["type"] for e in parsed]
    assert types[0] == "session_start"
    assert "result" in types

    # observations persisted
    obs_files = list((out / "observations").iterdir())
    assert obs_files, "no observation frames recorded"
    assert all(f.stat().st_size > 0 for f in obs_files)

    # handshake snapshot matches the frozen protocol version
    handshake = json.loads((out / "handshake.json").read_text(encoding="utf-8"))
    assert handshake["protocol_version"] == "pai-control-v1"
    assert handshake["budgets"]["model_actions"] == 40
    assert handshake["budgets"]["native_steps"] == 600
    assert handshake["budgets"]["wall_seconds"] == 600
    assert handshake["budgets"]["depth_queries"] == 40


async def test_out_of_bounds_action_rejected_via_mcp(tmp_path):
    out = tmp_path / "episode"
    async with stdio_client(
        StdioServerParameters(command=_server_args(out)[0], args=_server_args(out)[1:])
    ) as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()

            obs = json_text(await session.call_tool("observe", {}))
            assert obs["step"] == 0
            assert obs["frame"] == "world"
            assert "ee_pos" in obs["proprio"]["arms"]["robot0"]

            bad = json_text(
                await session.call_tool("act", {"arms": {"robot0": {"delta_pos": [0.5, 0.0, 0.0]}}})
            )
            assert bad["outcome"] == "rejected"
            assert "bound" in bad["reason"]

            st = json_text(await session.call_tool("status", {}))
            assert st["budgets"]["model_actions"]["used"] == 0  # rejection consumed nothing
            assert st["handshake"]["protocol_version"] == "pai-control-v1"

            ok = json_text(await session.call_tool("act", {"arms": {"robot0": {}}}))
            assert ok["outcome"] == "completed"
            st = json_text(await session.call_tool("status", {}))
            assert st["budgets"]["model_actions"]["used"] == 1

            fin = json_text(await session.call_tool("finish", {"reason": "rejection_test_done"}))
            assert fin["ended"] is True
    result = _read_result(out)
    assert result["stop_reason"] == "finished_by_client"
    assert result["client_reason"] == "rejection_test_done"
    assert result["counts"]["act_rejected"] == 1
