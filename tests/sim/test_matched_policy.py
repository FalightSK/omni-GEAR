"""Exercise the paid benchmark path offline, including camera and cost pairing."""
import json
from pathlib import Path

import pytest

from cli import main
from driver import llm_agent
from driver.comparison import compare
from driver.receipts import archive

pytestmark = pytest.mark.sim


@pytest.mark.parametrize("env,task", [("t701", "t701_sort_pads"), ("libero", "libero_spatial/0")])
def test_all_policies_can_be_paired_without_qualifying(env, task, monkeypatch, tmp_path):
    seen = []

    async def reply(client, url, model, key, messages, tools, *, max_tokens):
        names = {t["function"]["name"] for t in tools}
        assert key == "offline" and model == "gpt-6-luna"
        assert not any(value in json.dumps(messages) for value in (
            "scene_gt", "cube_right", "goal_states", "center_geom", "task_name",
            "cue_side", "required_side", "first_violation_step", "native_success",
        ))
        seen.append(max_tokens)
        if names == {"prepare_transfer"}:
            call = {"name": "prepare_transfer", "arguments": '{"grasp":"manual","inclined":false}'}
        else:
            assert "finish" in names
            call = {"name": "finish", "arguments": '{"reason":"offline check"}'}
        action = {"id": str(len(seen)), "type": "function", "function": call}
        return {"usage": {"total_tokens": 500}, "choices": [{"message": {"tool_calls": [action]}}]}

    monkeypatch.setattr(llm_agent, "_chat", reply)
    monkeypatch.setenv("PAI_OFFLINE_TEST", "offline")
    monkeypatch.delenv("PAI_LLM_PROVIDER_PREFIX", raising=False)
    for key, value in {"MAX_TOKENS": "4096", "IMAGE_WINDOW": "1", "EPISODE_TOKENS": "75000"}.items():
        monkeypatch.setenv("PAI_LLM_" + key, value)
    policies = ["adaptive", "minimal", "assisted"]
    for policy in policies:
        flags = ["--depth-images"] if env == "libero" else []
        args = main.build_parser().parse_args([
            "bench", "--env", env, "--task", task, "--vary-states", "--out-root", str(tmp_path / policy),
            "--api-key-env", "PAI_OFFLINE_TEST", "--model", "gpt-6-luna", "--policy", policy,
            "--seed", "0", "--legs", "3", "--max-model-actions", "40", "--max-wall-seconds", "180",
            *flags,
        ])
        assert main.cmd_bench(args) == 0
    expected = 12 if env == "libero" else 9
    assert len(seen) == expected and all(0 < cap <= 4096 for cap in seen)

    evidence = tmp_path / "reports"
    evidence.mkdir()
    ledger = "paid-episodes.csv"
    header = (Path(__file__).resolve().parents[2] / "docs/evidence" / ledger).read_bytes().splitlines()[0]
    (evidence / ledger).write_bytes(header+b"\n")
    saved = archive([tmp_path / p for p in policies], "test", evidence, "mock")
    assert saved == dict(new=9, episodes=9, total_tokens=expected*500)
    protocol = dict(
        revision="mock", states=[0, 1, 2], policies=policies, model="gpt-6-luna",
        cases=[dict(env=env, task=task, role="primary", depth_images=env == "libero", max_model_actions=40)],
        seed=0, max_wall_seconds=180, episode_tokens=75000, completion_limit=4096, image_window=1,
        depth_reads=24, max_initial_mae=0.05,
    )
    result = compare(protocol, [evidence / "test" / p for p in policies], pixels=True)
    assert not result["primary_passed"] and not result["savings_gate"]
    assert sum(row["tokens"] for row in result["summary"].values()) == expected*500
    assert not any(row["successes"] for row in result["summary"].values())
