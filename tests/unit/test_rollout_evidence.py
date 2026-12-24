"""Check published results without needing a simulator, API credentials or local outputs."""

import csv
import hashlib
import json
from pathlib import Path

import pytest

from recorded_data import ROOT, campaigns, recorded

pytestmark = pytest.mark.unit

EVIDENCE = campaigns()


def test_reviewed_drawers_are_separate_from_the_frozen_model_comparison():
    from driver.receipts import digest

    root = EVIDENCE / "47"
    base = json.loads((root / "snapshot.json").read_bytes())
    results = json.loads((root / "followup.json").read_bytes())
    for step, name in (("step49", "transfer"), ("step50", "clearance")):
        protocol = json.loads((root / f"{name}-protocol.json").read_bytes())
        assert protocol["parent"] == base["revision"]
        sources = {**base["lf_sha256"], **protocol["changed_lf_sha256"]}
        assert "src-sha256-" + digest(sources) == protocol["revision"] == results[step]["revision"]
    earlier = results["step49"]["attempts"]
    timeout, repeat, collision = earlier[2:]
    assert not timeout["native"] and not timeout["actions"] and not timeout["choice"]
    assert timeout["labelled_frames_sha256"] == repeat["labelled_frames_sha256"]
    assert not collision["native"] and collision["approach_contact_actions"] == 1
    rows = results["step50"]["attempts"]
    expected = [(case["task"], state) for case in protocol["cases"] for state in case["states"]]
    assert [(r["task"], r["layout"]) for r in rows] == expected
    assert len(set(expected)) == len(rows) == 9
    assert len({r["commands_sha256"] for r in rows}) == 9
    assert sum(r["actions"] for r in rows) == 203
    for row in rows:
        assert row["seed"] == 0 and row["choice"]["frame"] == 1
        assert row["actions"] <= 40 and row["depth_reads"] <= 24 and row["seconds"] <= 180
        assert row["tactile_checks"] == row["actions"] + 1
        assert row["native"] and row["matched"] and row["retained"] and all(row["checks"].values())
        assert row["policy_travel_m"] >= 0.02 and row["withdrawal_m"] >= 0.045
        assert row["hold_seconds"] >= 1 and row["max_change_m"] <= 0.005
        assert not row["approach_contact_actions"]
        assert row["parts"] and all("finger" in p for p in row["parts"])


def test_placement_followup_retains_each_signal_rule_and_both_wine_layouts():
    rows = json.loads((EVIDENCE / "47/followup.json").read_bytes())["step49"]["placement_audits"]
    expected = {(name, i) for name in (
        "t701_sort_pads", "t701_box_on_box", "regression/shifted_pads",
        "t701_signal_select", "regression/matching_signal",
    ) for i in range(3)}
    expected.update({("libero_goal/9", 0), ("libero_goal/9", 1), ("t701_box_on_box", 4)})
    assert len(rows) == len(expected) and {(r["task"], r["layout"]) for r in rows} == expected
    for r in rows:
        assert r["native"] and r["matched"] and r["released"] and r["verified"]
        assert r["hold_seconds"] >= 0.75 and r["max_drift_m"] <= 0.005 and r["max_turn_deg"] <= 5
        assert r["supports"] and all(r["supports"].values())


def test_scripted_physical_regression_coverage():
    rows = json.loads((EVIDENCE / "43/regression.json").read_bytes())["attempts"]
    expected = {(task, state) for task in (
        "libero_spatial/0", "libero_object/1", "libero_90/27",
        "t701_sort_pads", "t701_box_on_box", "regression/shifted_pads",
    ) for state in range(3)}
    expected.add(("t701_box_on_box", 4))
    assert {(r["task"], r["layout"]) for r in rows} == expected and len(rows) == len(expected)
    for r in rows:
        assert r["native"] and r["passed"] and r["config_match"] and r["replayed"]
        assert r["same_commands_with_full_contact_scan"] and len(r["commands_sha256"]) == 64
        assert r["policy_released"] and all(r["checks"].values())
        assert r["hold_seconds"] >= 0.75 and r["min_withdrawal_m"] >= 0.045
        assert r["max_drift_m"] <= 0.005 and r["max_turn_deg"] <= 5
        assert r["supports"] and all(r["supports"].values())
        if first := r.get("initial_audit"):
            assert first["min_withdrawal_m"] < 0.045 and not first["checks"]["open_and_clear"]


def test_controller_followup_uses_the_archived_choices_and_matching_physical_audits():
    from driver.receipts import digest

    root = EVIDENCE / "47"
    data = json.loads((root / "followup.json").read_bytes())
    latest = data["step52"]
    snapshot = json.loads((root / "snapshot.json").read_bytes())
    earlier = json.loads((root / "clearance-protocol.json").read_bytes())
    assert latest["parent"] == earlier["revision"]
    files = {**snapshot["lf_sha256"], **earlier["changed_lf_sha256"], **latest["changed_lf_sha256"]}
    assert latest["revision"] == "src-sha256-" + digest(files)
    audits = {"43": json.loads((EVIDENCE / "43/regression.json").read_bytes())["attempts"],
              "49": data["step49"]["placement_audits"], "51": data["step51"]["physical_audits"]}
    rows = latest["recorded_choices"]
    assert len(rows) == len({(r["task"], r["layout"]) for r in rows}) == 21
    assert sum(r["actions"] for r in rows) == 731 and sum(r["turns"] for r in rows) == 36
    assert sum(r["same_commands"] for r in rows) == 14
    for r in rows:
        path = EVIDENCE / "39" / ("gate39_" + r["case"]) / "choices.json"
        original = json.loads(path.read_bytes())["records"][r["layout"]]
        assert (original["task"], original["state"]) == (r["task"], r["layout"])
        assert r["native"] and r["turns"] == len(original["turns"])
        assert (original["actions_sha256"] == r["commands_sha256"]) == r["same_commands"]
        audit, = (v for v in audits[r["matching_audit_step"]] if
                  (v["task"], v["layout"], v["commands_sha256"]) ==
                  (r["task"], r["layout"], r["commands_sha256"]))
        assert audit["native"] and audit["actions"] == r["actions"]
        assert audit.get("passed", audit.get("verified")) and audit.get("replayed", audit.get("matched"))
        assert r["depth_reads"] <= 24 and r["actions"] <= (50 if r["case"] == "box" else 40)
        if r["case"] == "drift":
            assert r["destination_interrupt"]
    commands = {(r["task"], r["layout"]): r["commands_sha256"] for r in data["step50"]["attempts"]}
    buttons = json.loads((root / "buttons_luna/choices.json").read_bytes())["records"]
    commands.update({(r["task"], r["state"]): r["actions_sha256"] for r in buttons})
    contacts = latest["contact_regressions"]
    assert len(contacts) == len(commands) == 12 and all(r["native"] for r in contacts)
    assert {(r["task"], r["layout"]): r["commands_sha256"] for r in contacts} == commands


def test_paid_ledger_reconciles_once_per_benchmark_episode():
    history = json.loads((EVIDENCE / "historical-receipts.json").read_bytes())
    receipts = {(name, leg["leg"]): (data["model"], leg)
                for name, data in history.items() for leg in data["legs_detail"]}
    assert len(receipts) == sum(len(r["legs_detail"]) for r in history.values()) == 414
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
            if leg["phase_actions"] is None:
                # The RGB pilot has no scripted release phase.
                assert row["summary"].startswith("outputs/rgb-pilot/")
                assert int(row["release_actions"]) == 0
            else:
                assert int(row["release_actions"]) == leg["phase_actions"].get("release", 0)
            total += leg["total_tokens"]
            assert int(row["cumulative_tokens"]) == total
    assert seen and not receipts
    from driver.receipts import recorded_directories

    with (EVIDENCE / "paid-episodes.csv").open(encoding="utf-8", newline="") as f:
        live = Path(__file__).resolve().parents[2] / "docs/evidence"
        assert recorded_directories(live, csv.DictReader(f)) == seen


def test_selection_reviews_and_heights_match_recorded_steps():
    campaign = ROOT / "19i"
    review = recorded(campaign / "selection-review.json")
    for path in (campaign / "luna-and-check.json", campaign / "sol/bench_summary.json"):
        records = recorded(path.parent / "sensor-checks.json")["results"]
        report = recorded(path)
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
    folder = ROOT / "19i"
    gate = recorded(folder / "luna-and-check.json")
    protocol = recorded(folder / "protocol.json")
    resume = recorded(folder / "resume.json")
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
    sol = recorded(folder / "sol/bench_summary.json")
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
    folder = ROOT / "19i"
    gate = recorded(folder / "luna-and-check.json")
    tray = recorded(folder / "scripted-t701.json")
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
        for event in recorded(path):
            identity = event["identity"]
            recording = event["recording"] if identity["benchmark"] == "libero" else None
            actions, success = expected.pop((identity["task"], identity["init_state_index"], recording))
            assert event["matched"] and event["config_match"] and not event["legacy_measured_gripper"]
            assert event["contact_differences"] == 0
            assert event["recorded_actions"] == event["replayed_actions"] == actions
            assert event["recorded_success"] == event["replayed_success"] == success
    assert not expected


def test_recorded_tool_replies_match_reviewed_luna_choices():
    folder = ROOT / "19i"
    cases = recorded(folder / "recorded-choices.json")
    legs = recorded(folder / "luna-and-check.json")["legs_detail"]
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
    folder = ROOT / "20"
    gate = recorded(folder / "bench_summary.json")
    protocol = recorded(folder / "protocol.json")
    checks = recorded(folder / "sensor-checks.json")
    choices = recorded(folder / "recorded-choices.json")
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
    folder = ROOT / "20"
    records = recorded(folder / sensor)["results"]
    results = recorded(folder / replay)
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
    folder = ROOT / "23"
    protocol = recorded(folder / "protocol.json")
    gate = recorded(folder / "bench_summary.json")
    choices = recorded(folder / "recorded-choices.json")
    checks = recorded(folder / "sensor-checks.json")
    replays = recorded(folder / "replay.json")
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
    commands = recorded(ROOT / "24/state-0-actions.json")
    encoded = json.dumps(commands, sort_keys=True, separators=(",", ":")).encode()
    assert len(commands) == first["actions"]
    assert hashlib.sha256(encoded).hexdigest() == choices[0]["actions_sha256"]
    controls = recorded(ROOT / "24/fixed-controls.json")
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
    matrix = recorded(ROOT / "23/offline.json")
    paired = recorded(ROOT / "24/paired-replay.json")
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
    root = ROOT / "25"
    protocol = recorded(root / "protocol.json")
    for sub, model, success in [("", "gpt-6-luna", False), ("sol", "gpt-6.1-sol", True)]:
        report = recorded(root / sub / "bench_summary.json")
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
    folder = ROOT / "24"
    protocol = recorded(folder / "height-protocol.json")
    checks = recorded(folder / "height-transfer.json")
    paired = recorded(folder / "paired-replay.json")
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
