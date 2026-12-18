"""Step 4 unit tests: multi-task pai bench aggregation (SR, tokens, vlm_ms, sim_ms)."""

from __future__ import annotations

import json

import pytest

from cli import main
from cli.main import aggregate_bench_legs

pytestmark = pytest.mark.unit


def test_aggregate_bench_legs_single_and_multitask():
    legs = [
        {
            "leg": 1,
            "task": "libero_spatial/0",
            "success": True,
            "stop_reason": "environment_ended",
            "model_actions": 20,
            "wall_seconds": 30.0,
            "total_tokens": 4000,
            "mean_vlm_ms": 800.0,
            "mean_sim_ms": 40.0,
        },
        {
            "leg": 2,
            "task": "libero_spatial/1",
            "success": False,
            "stop_reason": "model_action_budget_exhausted",
            "model_actions": 40,
            "wall_seconds": 50.0,
            "total_tokens": 8000,
            "mean_vlm_ms": 1000.0,
            "mean_sim_ms": 60.0,
        },
    ]
    summary = aggregate_bench_legs(legs, {"task": ["libero_spatial/0", "libero_spatial/1"]})
    assert summary["legs"] == 2
    assert summary["successes"] == 1
    assert summary["success_rate"] == 0.5
    assert summary["mean_model_actions"] == 30.0
    assert summary["mean_tokens"] == 6000.0
    assert summary["mean_vlm_ms"] == 900.0
    assert summary["mean_sim_ms"] == 50.0
    assert summary["total_wall_seconds"] == 80.0
    assert summary["stop_reasons"] == {
        "environment_ended": 1,
        "model_action_budget_exhausted": 1,
    }
    assert set(summary["by_task"]) == {"libero_spatial/0", "libero_spatial/1"}
    assert summary["by_task"]["libero_spatial/0"]["success_rate"] == 1.0
    assert summary["by_task"]["libero_spatial/1"]["success_rate"] == 0.0


def test_bench_records_policy_and_caps(monkeypatch, tmp_path):
    def fake_drive(args, out):
        assert args.policy == "minimal" and args.max_wall_seconds == 180
        out.mkdir()
        (out / "driver_metrics.json").write_text(json.dumps({"driver_stop_reason": "token_budget_exhausted"}))
        return {"success": False}

    monkeypatch.setattr(main, "_drive_leg", fake_drive)
    monkeypatch.setenv("PAI_LLM_EPISODE_TOKENS", "150000")
    root = tmp_path / "bench"
    args = main.build_parser().parse_args(
        [
            "bench",
            "--tasks",
            "a,b",
            "--out-root",
            str(root),
            "--legs",
            "1",
            "--policy",
            "minimal",
            "--max-wall-seconds",
            "180",
            "--max-model-actions",
            "40",
        ]
    )
    assert main.cmd_bench(args) == 0
    summary = json.loads((root / "bench_summary.json").read_text())
    assert summary["policy"] == "minimal" and summary["episode_tokens"] == 150000
    assert summary["max_wall_seconds"] == 180 and summary["max_model_actions"] == 40
    assert summary["stop_reasons"] == {"token_budget_exhausted": 2}


def test_three_scene_bench(monkeypatch, tmp_path):
    seen = []

    def drive(args, out):
        seen.append((args.task, args.init_state_index))
        return {"success": False}

    monkeypatch.setattr(main, "_drive_leg", drive)
    args = main.build_parser().parse_args(
        ["bench", "--env", "libero", "--three-scenes", "--out-root", str(tmp_path / "out")]
    )
    assert main.cmd_bench(args) == 0
    assert seen == [(task, i) for task in main.LIBERO_THREE_SCENES for i in range(3)]


def test_phase_metrics_do_not_count_missing_records():
    result = aggregate_bench_legs([
        {"phase_actions": {"motion": 2}, "phase_turns": {"mixed": 1}, "phase_tokens": {"mixed": 120}},
        {"phase_actions": {"motion": 1, "close": 2}},
        {"phase_actions": None},
    ], {})
    assert result["phase_actions"] == {"motion": 3, "close": 2}
    assert result["phase_tokens"] == {"mixed": 120}
    assert result["phase_turns"] == {"mixed": 1}


def test_streak_requires_native_results_in_order(monkeypatch, tmp_path):
    seen = []

    def drive(args, out):
        seen.append((args.task, args.init_state_index))
        out.mkdir()
        identity = {"task": args.task, "init_state_index": args.init_state_index, "seed": 0}
        if args.task == "b" and fail:
            identity["init_state_index"] = 99
        (out / "result.json").write_text(json.dumps({"success": True, "identity": identity}))
        return {"success": True}

    monkeypatch.setattr(main, "_drive_leg", drive)
    for fail in (True, False):
        seen.clear()
        root = tmp_path / str(fail)
        args = main.build_parser().parse_args([
            "bench", "--tasks", "a,b", "--require-streak", "--out-root", str(root)
        ])
        assert main.cmd_bench(args) == int(fail)
        expected = [(task, i) for task in ("a", "b") for i in range(3)]
        assert seen == (expected[:4] if fail else expected)
        report = json.loads((root / "bench_summary.json").read_text())
        assert report["streak_passed"] == (not fail)
        assert report["required_per_task"] == 3
