"""Offline transfer probes. These are negative controls, not task success trials."""

import json
import sys

import pytest

from driver import llm_agent

pytestmark = pytest.mark.sim


@pytest.mark.parametrize("state", [3, 4, 5])
@pytest.mark.parametrize(
    "task,intent",
    [
        ("libero_object/8", "transport"),
        ("libero_goal/6", "transport"),
        ("libero_goal/5", "push"),
        ("libero_goal/0", "pull"),
    ],
)
async def test_stationary_patch_is_not_success(task, intent, state, tmp_path, monkeypatch):
    """Move in free space. Neither closing nor moving proves the observed patch moved."""
    out = tmp_path / "offline"
    server = [
        sys.executable,
        "-m",
        "cli.main",
        "mcp",
        "--transport",
        "stdio",
        "--env",
        "libero",
        "--task",
        task,
        "--seed",
        "0",
        "--init-state-index",
        str(state),
        "--max-model-actions",
        "4",
        "--out-dir",
        str(out),
        "--depth-images",
    ]
    probe = {
        "camera": "birdview",
        "region": {"x0": 40, "y0": 40, "x1": 46, "y1": 46},
        "label": "stationary reference patch",
    }
    motion = {"delta_pos": [0.0, 0.0, 0.035]}
    if intent == "transport":
        motion["gripper"] = 1.0
    batches = [
        [("read_depth", {**probe, "intent": intent}), ("read_depth", probe)],
        [("act", {"arms": {"robot0": motion}})],
        [("read_depth", probe)],
        [("finish", {"reason": "negative control complete"})],
    ]
    requests = []

    async def scripted(client, url, model, key, messages, tools, **kwargs):
        index = len(requests)
        requests.append(index)
        schemas = {entry["function"]["name"]: entry["function"] for entry in tools}
        assert "intent" in schemas["read_depth"]["parameters"]["properties"]
        replies = [json.loads(m["content"]) for m in messages if m["role"] == "tool"]
        for reply in replies:
            for hidden in ("scene_gt", "center_geom", "closest_geom"):
                assert hidden not in reply
        if index == 1:
            assert replies[-1]["cached"]
            assert replies[-1]["surface"]["state"] == "measured"
            assert replies[-1]["effect"]["state"] == "localized"
            assert any(m["role"] == "user" and "Detail from" in str(m["content"]) for m in messages)
        if index == 3:
            assert not replies[-1].get("cached")
            assert replies[-1]["effect"]["state"] in {"empty", "source_stationary", "uncertain"}
            assert replies[-1]["recovery"]["next"]
        calls = [
            {
                "id": f"{index}-{i}",
                "type": "function",
                "function": {"name": name, "arguments": json.dumps(args)},
            }
            for i, (name, args) in enumerate(batches[index])
        ]
        return {"usage": {"total_tokens": 100}, "choices": [{"message": {"tool_calls": calls}}]}

    monkeypatch.setattr(llm_agent, "_chat", scripted)
    monkeypatch.setenv("PAI_LLM_EPISODE_TOKENS", "250000")
    summary = await llm_agent.run_llm_episode(server, "", "gpt-6-luna", "", max_turns=4, max_image_obs=1)
    result = json.loads((out / "result.json").read_text())
    assert result["identity"]["init_state_index"] == state
    assert result["identity"]["task"] == task
    assert result["budgets"]["depth_queries"]["used"] == 2
    assert summary["turns"] == 4 and summary["model_actions_used"] == 1
    assert not summary["native_success"] and not summary["rejected_actions"]
    assert sum(summary["phase_tokens"].values()) == 400
