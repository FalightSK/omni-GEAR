"""Check published results without needing a simulator, API credentials or local outputs."""

import csv
import hashlib
import json
from pathlib import Path

import pytest

pytestmark = pytest.mark.unit

EVIDENCE = Path(__file__).resolve().parents[2] / "docs" / "evidence"


def test_paid_ledger_reconciles_once_per_benchmark_episode():
    receipts = {}
    for path in EVIDENCE.rglob("*.json"):
        report = json.loads(path.read_bytes())
        if not isinstance(report, dict) or "legs_detail" not in report:
            continue
        # SOL has its own report. Counting an embedded sol_check would double charge it.
        for leg in report["legs_detail"]:
            key = (path.relative_to(EVIDENCE).as_posix(), leg["leg"])
            assert key not in receipts
            receipts[key] = report["model"], leg

    total = 0
    seen = set()
    with (EVIDENCE / "paid-episodes.csv").open(encoding="utf-8", newline="") as f:
        for i, row in enumerate(csv.DictReader(f), 1):
            assert int(row["episode"]) == i
            model, leg = receipts.pop((row["summary"], int(row["leg"])))
            assert leg["dir"] not in seen
            seen.add(leg["dir"])
            assert row["model"] == model
            assert row["task"] == leg["task"]
            assert int(row["init_state_index"]) == leg["init_state_index"]
            assert row["native_success"] == str(leg.get("native_success", leg["success"])).lower()
            assert row["stop_reason"] == leg["stop_reason"]
            for key in ("total_tokens", "model_actions", "native_steps"):
                assert int(row[key]) == leg[key]
            for key in ("wall_seconds", "mean_vlm_ms", "mean_sim_ms"):
                assert (float(row[key]) if row[key] else None) == leg[key]
            assert int(row["release_actions"]) == leg["phase_actions"].get("release", 0)
            total += leg["total_tokens"]
            assert int(row["cumulative_tokens"]) == total
    assert seen and not receipts


def test_selection_reviews_and_heights_match_recorded_steps():
    campaign = EVIDENCE / "19i"
    review = json.loads((campaign / "selection-review.json").read_bytes())
    for path in (campaign / "luna-and-check.json", campaign / "sol/bench_summary.json"):
        records = json.loads((path.parent / "sensor-checks.json").read_bytes())["results"]
        report = json.loads(path.read_bytes())
        legs = report["legs_detail"]
        for leg, record in zip(legs, records, strict=True):
            assert (record["leg"], record["task"], record["state"]) == (
                leg["leg"], leg["task"], leg["init_state_index"]
            )
            selection = leg["selection"]
            first = selection["attempts"][0]
            reviewed = review["/".join(Path(leg["dir"]).parts[-2:])]
            assert reviewed["pair"] == [first["source"], first["destination"]]
            assert reviewed["assessment"] == record["review"]
            assert record["review"] == "correct" and record["rejected"] == 0
            assert (record["final_gripper_ratio"] < 0.12) == bool(record["release_actions"])
            assert len(selection["requests"]) == record["requests"]
            assert selection["release_actions"] == record["release_actions"]
            assert record["actions"] == leg["model_actions"]
            requests = {r["turn"]: r for r in selection["requests"]}
            for turn, key in [(1, "observed_initial_z_m"), (first["turn"], "observed_selection_z_m")]:
                h = requests[turn]["height_reference"]["robot0"]
                assert record[key] == pytest.approx(h["ee_z_world_m"], abs=0.0001)
                height = record[key] - h["floor_z_world_m"]
                assert height == pytest.approx(h["ee_z_above_floor_m"], abs=0.0002)


def test_completed_luna_streak_keeps_the_prefix_and_sol_separate():
    folder = EVIDENCE / "19i"
    gate = json.loads((folder / "luna-and-check.json").read_bytes())
    protocol = json.loads((folder / "protocol.json").read_bytes())
    resume = json.loads((folder / "resume.json").read_bytes())
    legs = gate["legs_detail"]
    assert gate["streak_passed"] and "budget_pause" not in gate
    assert gate["successes"] == len(legs) == 12
    assert [(leg["task"], leg["init_state_index"]) for leg in legs] == [
        (task, state) for task in protocol["tasks"] for state in protocol["init_state_indices"]
    ]
    assert gate["max_episodes"] == resume["resumed_max_episodes"] == len(legs) + 1
    split = resume["preserved_legs"]
    assert split == resume["budget_pause"]["max_episodes"] - 1 == 10
    prefix = json.dumps(legs[:split], sort_keys=True).encode()
    assert hashlib.sha256(prefix).hexdigest() == resume["ordered_legs_sha256"]
    assert [leg["init_state_index"] for leg in legs[split:]] == resume["added_luna_states"]
    sol = json.loads((folder / "sol/bench_summary.json").read_bytes())
    (diagnostic,) = sol["legs_detail"]
    assert gate["sol_check"]["trigger"] == resume["diagnostic_trigger"] == "luna_12_of_12"
    assert gate["sol_check"]["leg"] == diagnostic
    assert diagnostic["task"] == legs[0]["task"] and diagnostic["init_state_index"] == 0
    for role, rows in [("primary", legs), ("diagnostic", [diagnostic])]:
        for leg in rows:
            assert leg["success"] and leg["identity_ok"]
            assert leg["model_used"] == protocol[role]["model"]
            assert 0 < leg["total_tokens"] <= protocol[role]["episode_tokens"]
            assert leg["model_actions"] <= protocol["max_model_actions"]
            assert leg["wall_seconds"] <= protocol["max_wall_seconds"]


def test_replay_evidence_covers_the_reported_actions_and_outcomes():
    folder = EVIDENCE / "19i"
    gate = json.loads((folder / "luna-and-check.json").read_bytes())
    tray = json.loads((folder / "scripted-t701.json").read_bytes())
    expected = {
        (leg["task"], leg["init_state_index"], leg["dir"]): (leg["model_actions"], leg["success"])
        for leg in [*gate["legs_detail"], gate["sol_check"]["leg"]]
    }
    expected.update({
        (tray["task"], row["state"], None): (row["actions"], row["native_success"])
        for row in tray["results"]
    })
    paths = [folder / f"{name}-replay.json" for name in ("milk", "bowl", "cheese", "wine", "tray")]
    for path in [*paths, folder / "sol/replay.json"]:
        for event in json.loads(path.read_bytes()):
            identity = event["identity"]
            recording = event["recording"] if identity["benchmark"] == "libero" else None
            actions, success = expected.pop((identity["task"], identity["init_state_index"], recording))
            assert event["matched"] and event["config_match"] and not event["legacy_measured_gripper"]
            assert event["contact_differences"] == 0
            assert event["recorded_actions"] == event["replayed_actions"] == actions
            assert event["recorded_success"] == event["replayed_success"] == success
    assert not expected


def test_recorded_tool_replies_match_reviewed_luna_choices():
    folder = EVIDENCE / "19i"
    cases = json.loads((folder / "recorded-choices.json").read_bytes())
    legs = json.loads((folder / "luna-and-check.json").read_bytes())["legs_detail"]
    assert cases
    for case, leg in zip(cases, (row for row in legs if row["success"]), strict=True):
        assert (case["leg"], case["task"], case["state"]) == (
            leg["leg"], leg["task"], leg["init_state_index"]
        )
        selection = leg["selection"]
        assert sum(r["total_tokens"] for r in selection["requests"]) == leg["total_tokens"]
        assert len(selection["requests"]) == 2
        (attempt,) = selection["attempts"]
        assert case["prepare_transfer"]["grasp"] == attempt["grasp"]["suggested"]
        for key in ("source", "destination", "cue", "alternative", "contrast", "support_cue"):
            assert case["transfer"].get(key) == attempt.get(key)
        assert len(bytes.fromhex(case["actions_sha256"])) == 32


def test_sorting_receipts_match_model_calls_and_supported_releases():
    folder = EVIDENCE / "20"
    gate = json.loads((folder / "bench_summary.json").read_bytes())
    protocol = json.loads((folder / "protocol.json").read_bytes())
    checks = json.loads((folder / "sensor-checks.json").read_bytes())
    choices = json.loads((folder / "recorded-choices.json").read_bytes())
    assert gate["streak_passed"] and gate["model"] == protocol["primary"]["model"]
    assert gate["successes"] == gate["required_per_task"] == protocol["primary"]["max_episodes"] == 3
    assert gate["episode_tokens"] == protocol["primary"]["episode_tokens"]
    assert sum(leg["total_tokens"] for leg in gate["legs_detail"]) <= protocol["primary"]["max_tokens"]
    for state, leg, check, case in zip(
        protocol["init_state_indices"], gate["legs_detail"], checks["results"], choices, strict=True
    ):
        assert state == leg["init_state_index"] == check["state"] == case["state"]
        assert protocol["task"] == leg["task"] == check["task"]
        assert check["native_success"] and leg["identity_ok"] and leg["success"]
        assert check["rejected"] == 0 and check["actions"] == leg["model_actions"] <= 40
        assert 0 < leg["wall_seconds"] <= protocol["max_wall_seconds"]
        assert 0 < leg["total_tokens"] <= gate["episode_tokens"]
        requests = leg["selection"]["requests"]
        assert sum(r["total_tokens"] for r in requests) == leg["total_tokens"]
        assert len(requests) == len(case["turns"]) == sum(leg["phase_turns"].values())
        assert len(bytes.fromhex(case["actions_sha256"])) == 32
        (move,) = case["turns"][-1]
        (attempt,) = leg["selection"]["attempts"]
        assert move["name"] == "coordinated_transfer"
        assert move["arguments"]["moves"] == check["moves"] == attempt["moves"]
        assert check["lift"] == attempt["lift"] and set(check["lift"]) == set(checks["arm_order"])
        assert all(arm["wrist_match"] for arm in check["lift"].values())
        assert check["release"] == leg["selection"]["release_actions"] == 1
        assert 0 < check["settle"] == leg["phase_actions"]["settle"] <= 4
        assert len(check["final_gripper_ratio"]) == 2
        assert max(check["final_gripper_ratio"]) <= protocol["criteria"]["max_gripper_ratio"]
        scene = check["scene_gt"]
        assert scene["cubes_lifted"] == 2 and scene["supported_steps"] >= scene["required_steps"]
        assert scene["required_steps"] * checks["simulator_step_ms"] == (
            protocol["criteria"]["continuous_support_ms"]
        )


@pytest.mark.parametrize("sensor,replay", [
    ("scripted.json", "scripted-replay.json"), ("sensor-checks.json", "replay.json"),
])
def test_dual_arm_replay_preserves_outcomes_and_camera_provenance(sensor, replay):
    folder = EVIDENCE / "20"
    records = json.loads((folder / sensor).read_bytes())["results"]
    results = json.loads((folder / replay).read_bytes())
    superseded = []
    for row, result in zip(records, results, strict=True):
        assert result["identity"]["task"] == row["task"]
        assert result["identity"]["init_state_index"] == row["state"]
        assert result["matched"] and result["config_match"] and result["contact_differences"] == 0
        assert result["recorded_actions"] == result["replayed_actions"] == row["actions"]
        assert result["recorded_success"] == result["replayed_success"] == row["native_success"]
        cameras = result["initial_cameras"]
        assert len(cameras) == 4
        superseded.append(sum(bool(cam.get("superseded")) for cam in cameras.values()))
        for frame in cameras.values():
            if frame.get("superseded"):
                assert not frame["saved"] and "pixel_mae" not in frame
                assert frame["initial_sha256"] != frame["same_step_sha256"]
            else:
                assert frame["saved"] and frame["available"]
    assert superseded == ([4, 3, 0] if replay == "replay.json" else [0, 0, 0])


def test_first_stack_gate_keeps_the_stop_and_failed_camera_check():
    folder = EVIDENCE / "23"
    protocol = json.loads((folder / "protocol.json").read_bytes())
    gate = json.loads((folder / "bench_summary.json").read_bytes())
    choices = json.loads((folder / "recorded-choices.json").read_bytes())
    checks = json.loads((folder / "sensor-checks.json").read_bytes())
    replays = json.loads((folder / "replay.json").read_bytes())
    assert not gate["streak_passed"] and gate["successes"] == 1
    assert gate["legs"] == 2 < gate["required_per_task"] == len(protocol["layouts"])
    assert gate["episode_tokens"] == protocol["primary"]["episode_tokens"]
    assert gate["max_model_actions"] == protocol["max_model_actions"] == 50
    for layout, leg, case, check, replay in zip(
        protocol["layouts"][:2], gate["legs_detail"], choices, checks["results"], replays, strict=True
    ):
        assert layout["state"] == leg["init_state_index"] == case["state"] == check["state"]
        assert layout["base"] == check["scene_gt"]["base_color"]
        assert leg["identity_ok"] and leg["model_used"] == protocol["primary"]["model"]
        assert leg["success"] == check["native_success"] == replay["replayed_success"]
        assert leg["model_actions"] == check["actions"] == replay["replayed_actions"]
        assert replay["recording"] == leg["dir"] and replay["config_match"]
        assert replay["contact_checks"] == 2 and not replay["contact_differences"]
        requests = leg["selection"]["requests"]
        assert len(requests) == len(case["turns"])
        assert sum(r["total_tokens"] for r in requests) == leg["total_tokens"] <= gate["episode_tokens"]
        assert leg["wall_seconds"] <= protocol["max_wall_seconds"]
    first, stopped = checks["results"]
    scene = first["scene_gt"]
    commands = json.loads((EVIDENCE / "24/state-0-actions.json").read_bytes())
    encoded = json.dumps(commands, sort_keys=True, separators=(",", ":")).encode()
    assert len(commands) == first["actions"]
    assert hashlib.sha256(encoded).hexdigest() == choices[0]["actions_sha256"]
    controls = json.loads((EVIDENCE / "24/fixed-controls.json").read_bytes())
    assert controls["actions_sha256"] == choices[0]["actions_sha256"]
    assert [(r["state"], r["native_success"]) for r in controls["results"]] == [
        (0, True), (2, False), (4, False), (5, False)
    ]
    assert first["attempt"]["moves"][0]["arm"] == protocol["layouts"][0]["base_arm"]
    assert first["release"] == 2 and replays[0]["matched"]
    assert not scene["wrong_order"] and 0 < scene["base_ready_at"] < scene["top_lifted_at"]
    assert scene["supported_steps"] >= scene["required_steps"]
    assert scene["required_steps"] * checks["simulator_step_ms"] == (
        protocol["criteria"]["stack_continuous_support_ms"]
    )
    assert gate["legs_detail"][1]["stop_reason"] == "token_budget_exhausted"
    assert stopped["actions"] == 0 and stopped["attempt"] is None
    assert choices[1]["depth_rejected_too_large"] == 3
    assert replays[1]["depth_checks"] == stopped["depth_queries"] == 2
    assert not replays[1]["matched"] and replays[1]["first_difference"]["reason"] == "initial cameras"


def test_compact_selection_rechecks_the_full_stack_grid():
    matrix = json.loads((EVIDENCE / "23/offline.json").read_bytes())
    paired = json.loads((EVIDENCE / "24/paired-replay.json").read_bytes())
    expected = {(seed, state) for seed in (0, 17, 29, 41, 53) for state in range(8 if seed == 0 else 4)}
    rows = paired["results"]
    assert len({(r["task"], r["seed"], r["state"]) for r in rows}) == paired["matched_episodes"] == 36
    assert sum(r["matched_actions"] for r in rows) == paired["matched_commands"] == 1527
    assert paired["tools_after"] == ["observe", "finish", "coordinated_transfer"]
    stacks = {(r["seed"], r["state"]): r for r in rows if r["task"] == "t701_box_on_box"}
    assert set(stacks) == expected and len(matrix["runs"]) == len(expected)
    for run in matrix["runs"]:
        row = stacks.pop((run["seed"], run["state"]))
        assert run["success"] and not run["early_interaction"] and not run["rejected"]
        assert 0 < run["base_ready_step"] < run["top_lift_step"]
        assert run["stable_steps"] >= run["required_steps"] and run["center_gap_mm_approx"] <= 10
        assert row["matched_actions"] == run["actions"] <= 50
        assert row["reserve_after"] == 24073 < row["reserve_before"] == 30082
        assert len(bytes.fromhex(row["actions_sha256"])) == 32
    assert not stacks


def test_assisted_stack_failure_and_sol_share_the_same_initial_choice():
    root = EVIDENCE / "25"
    protocol = json.loads((root / "protocol.json").read_bytes())
    for sub, model, success in [("", "gpt-6-luna", False), ("sol", "gpt-6.1-sol", True)]:
        report = json.loads((root / sub / "bench_summary.json").read_bytes())
        leg, = report["legs_detail"]
        assert leg["identity_ok"] and leg["init_state_index"] == 0
        assert leg["model_used"] == model and leg["success"] == success
        requests = leg["selection"]["requests"]
        assert sum(r["total_tokens"] for r in requests) == leg["total_tokens"]
        assert requests[0]["prompt_sha256"] == protocol["first_prompt_sha256_by_state"][0]
        assert requests[0]["views"] == protocol["camera_roles"]
        attempts = leg["selection"]["attempts"]
        if success:
            assert len(requests) == 1 and attempts[0]["arrangement"] == "stack"
            assert leg["phase_actions"]["release"] == 2
        else:
            assert len(attempts) == 2 and all(a["arrangement"] == "separate" for a in attempts)
            assert leg["model_actions"] == 0 and leg["stop_reason"] == "token_budget_exhausted"


def test_stack_height_trials_match_the_original_layouts():
    folder = EVIDENCE / "24"
    protocol = json.loads((folder / "height-protocol.json").read_bytes())
    checks = json.loads((folder / "height-transfer.json").read_bytes())
    paired = json.loads((folder / "paired-replay.json").read_bytes())
    baseline = {r["state"]: r for r in paired["results"]
                if r["task"] == protocol["comparison"] and r["seed"] == protocol["seed"]}
    heights = [row[2] for row in protocol["dimensions_mm"]]
    assert checks["seed"] == protocol["seed"] and heights == [32, 48]
    for state, trial in zip(protocol["init_state_indices"], checks["results"], strict=True):
        original, changed = trial["original"], trial["changed"]
        assert state == trial["state"]
        assert original["actions_sha256"] == baseline[state]["actions_sha256"]
        assert changed["actions_sha256"] != original["actions_sha256"]
        assert changed["first_arm"] == original["first_arm"]
        base = checks["arm_order"].index(changed["first_arm"])
        assert changed["measured_top_z_mm"] == pytest.approx(heights, abs=0.3)
        assert changed["measured_moved_support_z_mm"] == pytest.approx(
            changed["measured_marker_z_mm"] + heights[base], abs=0.3
        )
        for row in (original, changed):
            assert row["native_success"] and row["releases"] == 2
            assert 0 < row["base_ready_at"] < row["top_lifted_at"]
            assert row["stable_ms"] >= 120 and row["center_gap_mm_approx"] <= 10
            assert 0 < row["actions"] <= protocol["limits"]["model_actions"]
