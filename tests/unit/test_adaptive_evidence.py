"""Reconcile frozen choices, actions and evaluation claims without a provider or simulator."""
from pathlib import Path

import pytest

from driver.comparison import compare
from driver.receipts import digest, read

pytestmark = pytest.mark.unit
EVIDENCE = Path(__file__).resolve().parents[2] / "docs" / "evidence"


@pytest.mark.parametrize("index", sorted(EVIDENCE.glob("31*/reproduction.json")), ids=lambda p: p.parent.name)
def test_frozen_recordings_have_one_decision_replay_per_attempt(index):
    root = index.parent
    revision = read(root / "protocol.json")["revision"]
    assert revision == read(root / "files.json")["revision"]
    rows = read(index)
    replay = {(Path(row["source"]).name, row["state"]): row for row in rows}
    assert len(replay) == len(rows) > 0
    for summary in root.glob("*/bench_summary.json"):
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
            assert strict["recorded_success"] == trial["success"] == audit["evaluator"]["success"]
            assert strict["recorded_actions"] == len(audit["commands"]) == leg["model_actions"]
            assert digest(audit["commands"]) == trial["actions_sha256"]
            assert sum(t["usage"]["total_tokens"] for t in trial["turns"]) == leg["total_tokens"]
            if result["matched"]:
                assert result["exact_actions"] and result["actions"] == leg["model_actions"]
                assert result["turns"] == len(trial["turns"]) and result["success"] == leg["success"]
    assert not replay


@pytest.mark.parametrize("path", sorted(EVIDENCE.glob("31*/order-control.json")), ids=lambda p: p.parent.name)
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


def test_published_cost_tables_include_all_matching_failures():
    for path in EVIDENCE.glob("31*/comparison.json"):
        root = path.parent
        protocol = read(root / "protocol.json")
        reports = [p.parent for p in root.glob("*/bench_summary.json")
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
