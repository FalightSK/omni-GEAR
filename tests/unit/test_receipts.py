import hashlib
import json
from pathlib import Path

import pytest

from driver.receipts import commands, digest, receipt

pytestmark = pytest.mark.unit


def test_recording_audit_rejects_camera_change_and_escape(tmp_path):
    image = tmp_path / "frame.png"
    image.write_bytes(b"raw")
    ref = {"file": "frame.png", "sha256": hashlib.sha256(b"raw").hexdigest()}
    events = [{"type": "observed", "payload": {"cameras": {"cam": ref}}},
              {"type": "act_accepted", "payload": {"action": {"arms": {"arm": {}}}}}]
    path = tmp_path / "decisions.jsonl"
    path.write_text("\n".join(map(json.dumps, events)))
    assert commands(tmp_path) == ([{"arms": {"arm": {}}}], 1)
    image.write_bytes(b"changed")
    with pytest.raises(ValueError, match="digest"):
        commands(tmp_path)
    ref["file"] = "../escape"
    path.write_text(json.dumps(events[0]))
    with pytest.raises(ValueError, match="reference"):
        commands(tmp_path)


def test_count_no_motion_and_reject_missing_tokens(tmp_path):
    meta = dict(seed=2, task="case", init_state_index=1, benchmark="mock")
    metrics = dict(policy="adaptive", model="fake", native_success=False, total_tokens=3,
                   image_window=1, completion_limit=10, driver_stop_reason="token_budget_exhausted")
    turn = dict(type="assistant", usage={"total_tokens": 3}, tool_calls=[], content="unsure")
    for key, data in {"handshake": {"identity": meta}, "result": {"success": False},
                      "driver_metrics": metrics, "transcript": [turn]}.items():
        (tmp_path / f"{key}.json").write_text(json.dumps(data))
    (tmp_path / "decisions.jsonl").touch()
    leg = dict(task="case", init_state_index=1, identity_ok=True, model_used="fake",
               success=False, model_actions=0, total_tokens=3)
    report = dict(seed=2, policy="adaptive", episode_tokens=100, max_model_actions=40)
    assert receipt(leg, report, tmp_path)["actions_sha256"] == digest([])
    (tmp_path / "transcript.json").write_text("[]")
    with pytest.raises(ValueError, match="Unreconciled"):
        receipt(leg, report, tmp_path)


def test_recorded_replies_balance_paid_usage():
    root = Path(__file__).resolve().parents[2] / "docs/evidence"
    for file in root.glob("*/*/choices.json"):
        choices = json.loads(file.read_bytes())
        report = json.loads(file.with_name("bench_summary.json").read_bytes())
        for leg, case in zip(report["legs_detail"], choices["records"], strict=True):
            assert case["state"] == leg["init_state_index"] and case["task"] == leg["task"]
            assert case["success"] == leg.get("native_success", leg["success"])
            assert case["verified_images"] and len(bytes.fromhex(case["actions_sha256"])) == 32
            assert sum(t["usage"]["total_tokens"] for t in case["turns"]) == leg["total_tokens"]


def test_audit_keeps_post_episode_truth_out_of_choices(tmp_path):
    from driver.receipts import audit_trial

    actions = {"robot0": {"delta_pos": [0, 0, 0.002]}}
    log = [{"type": "observation", "payload": {"proprio": {}, "cameras": {"eye": {"sha256": "abc"}}}},
           {"type": "act_accepted", "payload": {"step": 2, "action": actions}}]
    (tmp_path / "decisions.jsonl").write_text("\n".join(json.dumps(e) for e in log))
    transcript = [{"type": "act_result", "phase": "close", "outcome": "rejected"},
                  {"type": "act_result", "phase": "motion", "outcome": "completed"},
                  {"type": "safety_stop", "reason": "visible change"},
                  {"type": "adaptive_event", "effects": {"arm": "uncertain"}}]
    for name, data in {"handshake": {"identity": {}, "budgets": {}}, "runtime": {},
                       "transcript": transcript, "driver_metrics": {"rejected_actions": 1},
                       "result": {"success": False, "scene_gt": {"truth": 42}}}.items():
        (tmp_path / f"{name}.json").write_text(json.dumps(data))
    trial = audit_trial(tmp_path)
    assert trial["commands"] == [actions] and trial["accepted_phases"] == ["motion"]
    assert trial["steps"] == [2] and trial["events"] == [transcript[2]]
    assert trial["last_effects"] == {"arm": "uncertain"}
    assert trial.pop("evaluator") == {"success": False, "scene": {"truth": 42}}
    assert "truth" not in json.dumps(trial)
