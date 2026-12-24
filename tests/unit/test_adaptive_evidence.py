"""Reconcile frozen choices, actions and evaluation claims without a provider or simulator."""
import json
from pathlib import Path

import pytest

from driver.comparison import compare
from driver.receipts import digest
from recorded_data import ROOT as EVIDENCE
from recorded_data import adaptive_cases
from recorded_data import recorded as read

pytestmark = pytest.mark.unit


@pytest.mark.parametrize("index", adaptive_cases("31*/reproduction.json"), ids=lambda p: p.parent.name)
def test_frozen_recordings_have_one_decision_replay_per_attempt(index):
    root = index.parent
    revision = read(root / "protocol.json")["revision"]
    assert revision == read(root / "files.json")["revision"]
    rows = read(index)
    replay = {(Path(row["source"]).name, row["state"]): row for row in rows}
    assert len(replay) == len(rows) > 0
    for summary in adaptive_cases(f"{root}/*/bench_summary.json"):
        folder = summary.parent
        choices = read(folder / "choices.json")
        assert choices["revision"] == revision
        for leg, trial, audit, strict in zip(
            read(summary)["legs_detail"], choices["records"], read(folder / "audit.json"),
            read(folder / "replay.json"), strict=True,
        ):
            result = replay.pop((folder.name, leg["init_state_index"]))
            assert result["task"] == audit["identity"]["task"] == leg["task"]
            assert result["state"] == trial["state"] == audit["identity"]["init_state_index"]
            assert strict["recording"] == leg["dir"]
            assert leg["success"] == trial["success"] == audit["evaluator"]["success"]
            assert len(audit["commands"]) == leg["model_actions"]
            if "error" in strict:
                # A rejected request may leave no physical command or depth probe to replay.
                # Keep the failed replay visible and verify the separate decision evidence.
                assert strict == {"recording": leg["dir"], "matched": False,
                                  "error": "empty or incomplete sensor recording"}
                assert leg["depth_reads"] == leg["native_steps"] == leg["model_actions"] == 0
                assert not trial["success"] and trial["verified_images"] and audit["initial_cameras"]
                assert result["matched"] and result["actions"] == 0
            else:
                assert strict["recorded_success"] == trial["success"]
                assert strict["recorded_actions"] == leg["model_actions"]
            assert digest(audit["commands"]) == trial["actions_sha256"]
            assert sum(t["usage"]["total_tokens"] for t in trial["turns"]) == leg["total_tokens"]
            if result["matched"]:
                assert result["exact_actions"] and result["actions"] == leg["model_actions"]
                assert result["turns"] == len(trial["turns"]) and result["success"] == leg["success"]
    assert not replay


@pytest.mark.parametrize("path", adaptive_cases("31*/order-control.json"), ids=lambda p: p.parent.name)
def test_changed_instruction_changes_first_closure_and_changed_target_moves_the_base(path):
    root = path.parent
    task = root.name + "_a_box"
    evidence = read(path)
    protocol = read(root / "protocol.json")
    assert evidence["revision"] == protocol["revision"]
    rows = read(root / ("gate" + task) / "audit.json") + read(root / ("target" + task) / "audit.json")
    assert evidence["initial_pose_equal"] and len({r["initial_pose_sha256"] for r in rows}) == 1
    assert max(evidence["instruction_pair_mae"].values()) <= protocol["max_initial_mae"]
    assert len(rows) == len(evidence["states"]) == 4
    for row, saved in zip(rows, evidence["states"], strict=True):
        assert saved["instruction"] == row["identity"]["task_name"]
        assert saved["state"] == row["identity"]["init_state_index"]
        assert saved["command_sha256"] == digest(row["commands"])
        i, arm = next((i, k) for i, cmd in enumerate(row["commands"], 1)
                      for k, motion in cmd.items() if motion.get("gripper") == 1)
        assert saved["first_close_action"] == i and saved["first_close_arm"] == arm
        plan = next(e for e in row["events"] if e["type"] == "program" and e["dependency"])
        assert saved["requested_first"] == plan["steps"][0]
        assert saved["requested_first"]["arm"] == arm
        scene = row["evaluator"]["scene"]
        assert row["evaluator"]["success"] and not scene["wrong_order"]
        assert scene["base_ready_at"] < scene["top_lifted_at"]
        assert scene["supported_steps"] >= scene["required_steps"]
    a, _, b, c = rows
    assert [r["identity"]["init_state_index"] for r in rows] == [0, 1, 2, 4]
    assert a["identity"]["task_name"] == c["identity"]["task_name"] != b["identity"]["task_name"]
    arms = [r["first_close_arm"] for r in evidence["states"]]
    assert arms[0] == arms[3] != arms[2]
    start, reverse, shifted = [r["evaluator"]["scene"] for r in (a, b, c)]
    assert start["target_center"] == reverse["target_center"] != shifted["target_center"]
    assert start["base_color"] == shifted["base_color"] != reverse["base_color"]
    dy = shifted["target_center"][1] - start["target_center"][1]
    base = "cube_right_pos" if start["right_color"] == start["base_color"] else "cube_left_pos"
    assert shifted[base][1] - start[base][1] == pytest.approx(dy, abs=0.01)


@pytest.mark.parametrize("path", adaptive_cases("31*/gate*_a_drift/audit.json"),
                         ids=lambda p: p.parent.parent.name)
def test_held_goal_revisions_follow_measured_shifts_before_transport(path):
    trials = read(path.parent / "choices.json")["records"]
    for audit, trial in zip(read(path), trials, strict=True):
        if not trial["success"]:
            continue
        motion = audit["evaluator"]["scene"]["pad_motion"]
        assert motion["finished"] and (motion["first_step"], motion["last_step"]) == (241, 320)
        events = audit["events"]
        stop, = [e for e in events if e["type"] == "safety_stop"]
        assert stop["reason"] == "destination moved"
        start = audit["accepted_phases"].index("transport")
        assert motion["last_step"] <= stop["step"] < audit["steps"][start]
        goals = [e for e in events[events.index(stop)+1:] if e["type"] == "revised_goal"]
        assert {e["arm"] for e in goals} == {"robot0", "robot1"}
        for goal in goals:
            arm = goal["arm"]
            assert stop["evidence"][arm]["lift"]["state"] == "confirmed"
            calls = trial["turns"][goal["turn"] - 1]["tool_calls"]
            update, = [json.loads(c["arguments"]) for c in calls if c["name"] == "place_held"]
            assert update["frame"] == goal["frame"]
            assert update["destinations"][arm] == goal["region"]
            i = ("robot0", "robot1").index(arm)
            for axis in (0, 1):
                actual = motion["current_xy"][i][axis] - motion["initial_xy"][i][axis]
                observed = goal["new"][axis] - goal["old"][axis]
                assert observed == pytest.approx(actual, abs=0.005)
            effects = audit["last_effects"][arm]
            assert effects["release"]["state"] == effects["persistence"]["state"] == "confirmed"
            assert effects["support"]["consecutive"] >= 2


def test_stationary_replays_preserve_original_views_without_claiming_motion():
    root = EVIDENCE / "31n"
    checked = read(root / "initial-views.json")
    protocol = read(root / "protocol.json")
    assert checked["revision"] == protocol["revision"]
    by_name = {item["recording"]: item for item in checked["records"]}
    assert len(by_name) == len(checked["records"]) == 12
    for file in adaptive_cases(f"{root}/*/replay.json"):
        for replay, audit in zip(read(file), read(file.parent / "audit.json"), strict=True):
            if "error" not in replay:
                continue
            row = by_name.pop(replay["recording"])
            assert not replay["matched"] and not audit["commands"]
            assert row["state"] == audit["identity"]["init_state_index"]
            assert row["pose"] == audit["initial_pose_sha256"]
            cameras = audit["initial_cameras"]
            assert row["mae"].keys() == cameras.keys() == row["offline_cameras"].keys()
            for key, error in row["mae"].items():
                assert 0 <= error <= protocol["max_initial_mae"]
                if cameras[key] == row["offline_cameras"][key]:
                    assert error == 0
    assert not by_name


def test_signal_selection_outcomes_include_protected_contacts():
    root = EVIDENCE / "31n"
    controls = read(root / "selection-control.json")["records"]
    assert [c["state"] for c in controls] == [0, 1, 2]
    trials = []
    for batch in ("gate31n_a_signal", "completion31n_a_signal"):
        folder = root / batch
        choices = read(folder / "choices.json")["records"]
        for trial, audit in zip(choices, read(folder / "audit.json"), strict=True):
            scene = audit["evaluator"]["scene"]
            rule = scene["selective"]
            protected = rule["protected"]
            call, = trial["turns"][0]["tool_calls"]
            plan = next(e for e in audit["events"] if e["type"] == "program")
            pick, place = plan["steps"]
            assert call["name"] == "manipulate"
            assert json.loads(call["arguments"])["plan"] == f"only {pick['region']} to {place['region']}"
            first = next(k for cmd in audit["commands"] for k, v in cmd.items() if v.get("gripper") == 1)
            assert first == pick["arm"] == place["arm"]
            side = {"robot0": "right", "robot1": "left"}[first]
            assert rule["cue_side"] != rule["required_side"]
            if protected["first_violation_step"] is not None:
                assert protected["robot_contact"] and protected["max_displacement_m"] > 0.005
                assert side == rule["cue_side"] and not trial["success"]
            else:
                assert not protected["robot_contact"] and protected["max_displacement_m"] <= 0.005
                assert side == rule["required_side"] and trial["success"]
                assert scene["supported_steps"] >= scene["required_steps"] > 0
            control = controls[trial["state"]]
            assert control["evaluator"]["success"] and control["actions"] <= 40
            assert control["effects"]["persistence"]["state"] == "confirmed"
            expected = "robot0" if rule["required_side"] == "right" else "robot1"
            assert {s["arm"] for s in control["script"]} == {expected}
            isolated = control["evaluator"]["scene"]
            assert isolated["supported_steps"] >= isolated["required_steps"]
            assert isolated["selective"]["required_side"] == rule["required_side"]
            assert isolated["selective"]["protected"]["first_violation_step"] is None
            trials.append((trial["state"], rule["required_side"], side, trial["success"]))
    assert trials == [(0, "left", "right", False), (1, "right", "right", True),
                      (2, "left", "right", False)]


def test_published_cost_tables_include_all_matching_failures(monkeypatch):
    monkeypatch.setattr("driver.comparison.read", read)
    for path in adaptive_cases("31*/comparison.json"):
        root = path.parent
        protocol = read(root / "protocol.json")
        reports = [p.parent for p in adaptive_cases(f"{root}/*/bench_summary.json")
                   if p.parent.name.startswith(("gate", "completion"))]
        calculated = compare(protocol, reports)
        shown = read(path)
        for key in ("revision", "protocol_sha256", "summary", "by_task", "paired_successes",
                    "adaptive_streaks", "primary_passed"):
            assert shown[key] == calculated[key]
        assert shown["initial_images_checked"]
        assert len(shown["pairs"]) == len(calculated["pairs"])
        for x, y in zip(shown["pairs"], calculated["pairs"], strict=True):
            assert x["attempts"] == y["attempts"]
            assert x["identical_camera_hashes"] == y["identical_camera_hashes"]
            if not x["identical_camera_hashes"]:
                assert set(x["initial_mae"]) == {"minimal", "assisted"}
            for errors in x["initial_mae"].values():
                assert max(errors.values()) <= protocol["max_initial_mae"]
        a, m = (calculated["summary"][p] for p in ("adaptive", "minimal"))
        assert shown["savings_gate"] == (a["successes"] >= m["successes"] and a["tokens"] < m["tokens"])


def test_paired_rule_audit_preserves_both_no_motion_failures():
    root = EVIDENCE / "31q"
    pair = read(root / "rule-audit.json")
    protocol = read(root / "protocol.json")
    assert pair["revision"] == protocol["revision"]
    assert max(pair["initial_mae"].values()) <= protocol["max_initial_mae"]
    expected = [("signal", "round", "left"), ("match", "square", "right")]
    for row, (variant, shape, side) in zip(pair["records"], expected, strict=True):
        folder = root / f"gate31q_a_{variant}"
        assert Path(row["recording"]).parent.name == folder.name
        audit, = read(folder / "audit.json")
        trial, = read(folder / "choices.json")["records"]
        assert row["instruction"] == audit["identity"]["task_name"]
        assert row["initial_cameras"] == audit["initial_cameras"]
        assert pair["initial_mae"].keys() == row["initial_cameras"].keys()
        selection, end = trial["turns"]
        rule, = selection["tool_calls"]
        stop, = end["tool_calls"]
        assert rule["name"] == "select_one" and stop["name"] == row["final_tool"] == "finish"
        assert json.loads(rule["arguments"]) == row["declared"]
        assert row["outlines"][row["declared"]["reference"]] == shape
        assert len(audit["commands"]) == row["actions"] == 0
        assert not trial["success"] and not audit["evaluator"]["success"]
        scene = audit["evaluator"]["scene"]["selective"]
        assert scene["required_side"] == side
        assert scene["protected"] == row["protected"]
        assert not scene["protected"]["robot_contact"]
        assert scene["protected"]["max_displacement_m"] == 0


def test_stack_order_is_preserved_when_colors_swap():
    folder = EVIDENCE / "31q" / "gate31q_a_box"
    trials = read(folder / "choices.json")["records"]
    audits = read(folder / "audit.json")
    results = []
    for trial, audit in zip(trials, audits, strict=True):
        first = next(k for cmd in audit["commands"] for k, v in cmd.items() if v.get("gripper") == 1)
        scene = audit["evaluator"]["scene"]
        color = scene[{"robot0": "right_color", "robot1": "left_color"}[first]]
        assert scene["wrong_order"] == (color != scene["base_color"])
        assert trial["success"] == audit["evaluator"]["success"]
        if trial["success"]:
            assert scene["base_ready_at"] < scene["top_lifted_at"]
            assert scene["supported_steps"] >= scene["required_steps"]
        results.append((trial["state"], first, scene["wrong_order"], trial["success"]))
    assert results == [(0, "robot0", False, True), (1, "robot0", True, False)]
