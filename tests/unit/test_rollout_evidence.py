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
