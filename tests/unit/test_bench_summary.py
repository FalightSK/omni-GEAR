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


def test_review_is_offline_and_costs_split_at_selection():
    from driver.evaluation import selection_audit

    events = [
        {"type": "act_result", "phase": "motion"},
        {"type": "assistant", "turn": 1, "usage": {"total_tokens": 5}, "tool_calls": [
            {"name": "transfer", "arguments": json.dumps({"source": "C", "destination": "A"})}
        ]},
        {"type": "grasp_choice", "suggested": "side", "selected": "top"},
        {"type": "act_result", "phase": "release"},
        {"type": "assistant", "turn": 2, "usage": {"total_tokens": 7}},
    ]
    assert selection_audit(events, False)["selection_review"] == "unknown"
    audit = selection_audit(events, False, review={"pair": ["C", "A"], "assessment": "wrong_source"})
    assert audit["selection_review"] == "wrong_source"
    assert audit["attempts"][0]["grasp"]["selected"] == "top"
    assert audit["tokens_through_request"] == 5 and audit["tokens_after_request"] == 7
    assert audit["actions_before_request"] == audit["actions_from_request"] == audit["release_actions"] == 1


@pytest.mark.parametrize("failure", [None, 5, 12, 1])
def test_conditional_sol_is_separate_and_only_once(tmp_path, monkeypatch, failure):
    seen = []

    def run(args, out):
        seen.append((args.model, args.task, args.init_state_index, args.episode_tokens))
        out.mkdir()
        identity = {"task": args.task, "init_state_index": args.init_state_index, "seed": args.seed}
        native = {"success": len(seen) != failure, "identity": identity}
        (out / "result.json").write_text(json.dumps(native))
        tokens = 0 if failure == 1 else 4000
        (out / "driver_metrics.json").write_text(json.dumps({"total_tokens": tokens, "model": args.model}))
        return native

    monkeypatch.setattr(main, "_drive_leg", run)
    monkeypatch.setenv("PAI_LLM_EPISODE_TOKENS", "75000")
    monkeypatch.setenv("PAI_LLM_IMAGE_WINDOW", "1")
    monkeypatch.delenv("PAI_LLM_PROVIDER_PREFIX", raising=False)
    root = tmp_path / "gate"
    args = main.build_parser().parse_args([
        "bench", "--out-root", str(root), "--env", "libero", "--depth-images", "--model", "gpt-6-luna",
        "--tasks", ",".join(["holdout", *main.LIBERO_THREE_SCENES]), "--require-streak", "--verify-sol",
        "--max-model-actions", "40", "--max-wall-seconds", "180",
    ])
    assert main.cmd_bench(args) == int(failure is not None)
    report = json.loads((root / "bench_summary.json").read_text())
    assert report["streak_passed"] is (failure is None)
    assert len(report["legs_detail"]) == (failure or 12)
    if failure == 1:
        assert len(seen) == 1 and "skipped" in report["sol_check"]
        return
    assert len(seen) == (failure or 12) + 1
    assert all(r[0] == "gpt-6-luna" and r[3] == 75000 for r in seen[:-1])
    target = seen[-2] if failure else seen[0]
    assert seen[-1] == ("gpt-6.1-sol", target[1], target[2], 150000)
    assert report["sol_check"]["leg"]["success"]


@pytest.fixture
def capped_gate(tmp_path, monkeypatch):
    seen = []
    root = tmp_path / "gate"
    failure_at = []

    def run(args, out):
        seen.append((args.model, args.task, args.init_state_index))
        out.mkdir()
        identity = dict(task=args.task, init_state_index=args.init_state_index, seed=args.seed)
        result = dict(identity=identity, success=len(seen) not in failure_at)
        (out / "result.json").write_text(json.dumps(result))
        metrics = dict(total_tokens=2000, model=args.model)
        (out / "driver_metrics.json").write_text(json.dumps(metrics))
        return result

    monkeypatch.setattr(main, "_drive_leg", run)
    monkeypatch.setenv("PAI_LLM_EPISODE_TOKENS", "75000")
    monkeypatch.setenv("PAI_LLM_IMAGE_WINDOW", "1")
    monkeypatch.delenv("PAI_LLM_PROVIDER_PREFIX", raising=False)

    def drive(limit, resume=False):
        args = main.build_parser().parse_args([
            "bench", "--out-root", str(root), "--env", "libero", "--depth-images", "--model", "gpt-6-luna",
            "--tasks", ",".join(["holdout", *main.LIBERO_THREE_SCENES]), "--require-streak", "--verify-sol",
            "--max-model-actions", "40", "--max-wall-seconds", "180", "--max-episodes", str(limit),
            *(["--resume-capped"] if resume else []),
        ])
        return main.cmd_bench(args)

    return root, drive, seen, failure_at


@pytest.mark.parametrize("failure", [None, 1, 10, 11, 12])
def test_aggregate_limit_reserves_one_diagnostic_and_never_repeats_luna(capped_gate, failure):
    root, drive, seen, failure_at = capped_gate
    failure_at.append(failure)
    result = drive(11)
    if failure is None or failure > 10:
        assert result == 3 and len(seen) == 10
        report = json.loads((root / "bench_summary.json").read_text())
        assert report["streak_passed"] is False and report["legs"] == 10
        assert "skipped" in report["sol_check"]
        assert all(model == "gpt-6-luna" for model, *_ in seen)
        result = drive(13, True)
    assert result == int(failure is not None)
    report = json.loads((root / "bench_summary.json").read_text())
    assert "budget_pause" not in report
    assert report["streak_passed"] is (failure is None)
    assert report["legs"] == (failure or 12)
    expected = [(task, i) for task in ("holdout", *main.LIBERO_THREE_SCENES) for i in range(3)]
    assert seen[:-1] == [("gpt-6-luna", *pair) for pair in expected[:failure]]
    assert seen[-1] == ("gpt-6.1-sol", *expected[failure-1 if failure else 0])
    with pytest.raises(SystemExit):
        drive(13, True)
    assert len(seen) == (failure or 12) + 1


@pytest.mark.parametrize("change", ["receipt", "runtime", "extra", "same_limit", "leg", "code"])
def test_capped_resume_rejects_drift_before_spending(capped_gate, monkeypatch, change):
    root, drive, seen, _ = capped_gate
    assert drive(3) == 3 and len(seen) == 2
    if change == "receipt":
        (root / "holdout_leg_01" / "result.json").write_text("{}")
    elif change == "runtime":
        monkeypatch.setenv("PAI_LLM_MAX_TOKENS", "10001")
    elif change == "extra":
        (root / "unexpected_episode").mkdir()
    elif change == "leg":
        path = root / "bench_summary.json"
        report = json.loads(path.read_text())
        report["legs_detail"][1]["init_state_index"] = 0
        path.write_text(json.dumps(report))
    elif change == "code":
        monkeypatch.setattr(main, "gate_signature", lambda _: "changed-source-digest")
    with pytest.raises(SystemExit):
        drive(3 if change == "same_limit" else 13, True)
    assert len(seen) == 2


def test_capped_gate_rejects_unusable_limits(capped_gate):
    root, drive, seen, _ = capped_gate
    for limit in (0, 1, 14):
        with pytest.raises(SystemExit):
            drive(limit)
    with pytest.raises(SystemExit):
        drive(13, True)
    assert not root.exists() and not seen


def test_unconfirmed_usage_stops_even_a_native_success(capped_gate, monkeypatch):
    root, drive, seen, _ = capped_gate
    run = main._drive_leg

    def lost_usage(args, out):
        result = run(args, out)
        (out / "driver_metrics.json").write_text("{}")
        return result

    monkeypatch.setattr(main, "_drive_leg", lost_usage)
    assert drive(11) == 1 and len(seen) == 1
    report = json.loads((root / "bench_summary.json").read_text())
    assert not report["streak_passed"] and "budget_pause" not in report
    assert report["legs_detail"][0]["native_success"] and not report["legs_detail"][0]["success"]
    assert "skipped" in report["sol_check"]


def test_inspection_evidence_applies_only_to_subsequent_selection():
    from driver.evaluation import selection_audit

    calls = [{"name": "transfer", "arguments": json.dumps({"source": "Z", "destination": "B"})}]
    events = [
        {"type": "prepared", "step": 8, "visibility": {"Q": "visible"}},
        {"type": "assistant", "turn": 1, "tool_calls": calls},
        {"type": "inspection", "step": 8, "visibility": {"Q": "visible", "Z": "visible"}},
        {"type": "assistant", "turn": 2, "tool_calls": calls},
    ]
    first, second = selection_audit(events, False)["attempts"]
    assert "Z" not in first["visibility"]
    assert second["visibility"]["Z"] == "visible"


@pytest.mark.parametrize("invalid", [None, "state", "usage", "model", "over", "http"])
def test_vary_states_retains_failures_and_stops_on_invalid_evidence(monkeypatch, tmp_path, invalid):
    seen = []

    def fake_drive(args, out):
        seen.append((args.task, args.init_state_index))
        out.mkdir()
        bad = invalid if len(seen) == 2 else None
        state = 42 if bad == "state" else args.init_state_index
        result = {"success": len(seen) % 2 == 0,
                  "identity": {"task": args.task, "seed": args.seed, "init_state_index": state}}
        (out / "result.json").write_text(json.dumps(result))
        metrics = {"model": "other" if bad == "model" else args.model,
                   "total_tokens": {"usage": None, "over": 501}.get(bad, 400),
                   "driver_stop_reason": "chat_http_429" if bad == "http" else "finished"}
        (out / "driver_metrics.json").write_text(json.dumps(metrics))
        return result

    monkeypatch.setattr(main, "_drive_leg", fake_drive)
    monkeypatch.setenv("PAI_LLM_EPISODE_TOKENS", "500")
    root = tmp_path / "out"
    args = main.build_parser().parse_args([
        "bench", "--tasks", "one,two", "--vary-states", "--out-root", str(root),
        "--model", "test", "--init-state-index", "3", "--legs", "3",
    ])
    assert main.cmd_bench(args) == int(bool(invalid))
    report = json.loads((root / "bench_summary.json").read_bytes())
    assert report["vary_states"] and "streak_passed" not in report
    assert report["states_complete"] is (not invalid)
    assert report["successes"] == (0 if invalid else 3)
    ordered = [(task, state) for task in ("one", "two") for state in (3, 4, 5)]
    assert seen == (ordered[:2] if invalid else ordered)
    if invalid:
        assert report["invalid_record"] == 2 and report["legs_detail"][1]["native_success"]


@pytest.mark.parametrize("extra", [["--require-streak"], ["--instruction", "override"],
                                  ["--reference", "x"], ["--init-state-index", "-1"]])
def test_vary_states_preconditions(extra, tmp_path):
    out = tmp_path / "out"
    with pytest.raises(SystemExit):
        main.cmd_bench(main.build_parser().parse_args([
            "bench", "--task", "x", "--out-root", str(out), "--model", "fake", "--vary-states", *extra,
        ]))
    assert not out.exists()
