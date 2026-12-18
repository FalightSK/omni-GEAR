"""Check published results without needing a simulator, API credentials or local outputs."""

import csv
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
    paths = sorted(EVIDENCE.glob("*/sensor-checks.json"))
    assert paths
    for path in paths:
        records = json.loads(path.read_bytes())["results"]
        review = json.loads((path.parent / "selection-review.json").read_bytes())
        report = json.loads((path.parent / "luna-and-check.json").read_bytes())
        legs = report["legs_detail"]
        for leg, record in zip(legs, records, strict=True):
            assert (record["leg"], record["task"], record["state"]) == (
                leg["leg"], leg["task"], leg["init_state_index"]
            )
            selection = leg["selection"]
            first = selection["attempts"][0]
            reviewed = review[Path(leg["dir"]).relative_to("outputs").as_posix()]
            assert reviewed["pair"] == [first["source"], first["destination"]]
            assert reviewed["assessment"] == record["review"]
            assert len(selection["requests"]) == record["requests"]
            assert selection["release_actions"] == record["release_actions"]
            assert record["actions"] == leg["model_actions"]
            requests = {r["turn"]: r for r in selection["requests"]}
            for turn, key in [(1, "observed_initial_z_m"), (first["turn"], "observed_selection_z_m")]:
                h = requests[turn]["height_reference"]["robot0"]
                assert record[key] == pytest.approx(h["ee_z_world_m"], abs=0.0001)
                height = record[key] - h["floor_z_world_m"]
                assert height == pytest.approx(h["ee_z_above_floor_m"], abs=0.0002)
        if "budget_pause" in report:
            assert len(legs) == report["max_episodes"] - 1
            assert report["streak_passed"] is False
            assert "leg" not in report["sol_check"]


def test_replay_evidence_covers_the_reported_actions_and_outcomes():
    folder = EVIDENCE / "19i"
    gate = json.loads((folder / "luna-and-check.json").read_bytes())
    tray = json.loads((folder / "scripted-t701.json").read_bytes())
    expected = {
        (leg["task"], leg["init_state_index"]): (leg["model_actions"], leg["success"])
        for leg in gate["legs_detail"]
    }
    expected.update({
        (tray["task"], row["state"]): (row["actions"], row["native_success"])
        for row in tray["results"]
    })
    for name in ("milk", "bowl", "cheese", "wine", "tray"):
        for event in json.loads((folder / f"{name}-replay.json").read_bytes()):
            identity = event["identity"]
            actions, success = expected.pop((identity["task"], identity["init_state_index"]))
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
