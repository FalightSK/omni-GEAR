"""A paired comparison must reconcile evidence, exits and all model charges."""
import json
from copy import deepcopy

import pytest

from driver.model_comparison import _physical, compare
from recorded_data import campaigns

pytestmark = pytest.mark.unit


def test_protected_transfer_requires_no_prior_contact():
    protected = dict(max_displacement_m=.002, first_violation_step=None, robot_contact=False)
    scene = dict(cubes_lifted=1, supported_steps=32, required_steps=30,
                 selective={"protected": protected})
    assert _physical("protected_transfer", {}, scene)
    for field, bad in (("robot_contact", True), ("first_violation_step", 0), ("max_displacement_m", .006)):
        changed = dict(scene, selective={"protected": dict(protected, **{field: bad})})
        assert not _physical("protected_transfer", {}, changed)


def test_transfer_evidence_requires_lift_support_order_and_disturbance():
    scene = dict(cubes_lifted=2, required_steps=30, supported_steps=30)
    assert _physical("supported", {}, scene)
    assert not _physical("supported", {}, dict(scene, supported_steps=29))
    assert not _physical("shifted", {}, scene)
    motion = dict(finished=True, initial_xy=[[0, 0]], current_xy=[[0, 1]])
    assert _physical("shifted", {}, dict(scene, pad_motion=motion))
    assert not _physical("ordered_stack", {}, scene)
    stack = dict(scene, base_lifted=True, base_ready_at=12, top_lifted_at=14, wrong_order=False)
    assert _physical("ordered_stack", {}, stack)
    assert not _physical("ordered_stack", {}, dict(stack, top_lifted_at=11))


def test_archived_comparison_rebuilds_from_all_runs_and_counts_the_actual_router():
    root = campaigns() / "47"
    summary = compare(root)
    assert summary == json.loads((root / "comparison.json").read_bytes())
    total = summary["all_attempts"]
    assert (total["attempts"], total["verified"], total["tokens"]) == (12, 9, 26829)
    assert summary["paired"]["sol-luna"]["calls"] == {"gpt-6.1-sol": 6}
    drawer = summary["tasks"]["libero_90/0"]
    assert all(r["skipped"] == [1, 2] and not r["passed"] for r in drawer["by_model"].values())
    assert all(r["passed"] for r in summary["tasks"]["t701_button_sequence"]["by_model"].values())


def test_contact_sequence_cannot_be_shortened_or_swapped():
    record = {"order": ["red", "blue"], "press_steps": 30, "return_steps": 25,
              "peak_travel_m": {"red": 0.008, "blue": 0.009}, "violation": None,
              "events": [{"pressed": "red", "step": 40}, {"released": "red", "step": 70},
                         {"pressed": "blue", "step": 109}, {"released": "blue", "step": 154}]}
    assert _physical("spring_return", {}, {"switches": record})
    for index, bad in ((0, {"pressed": "blue"}), (1, {"step": 60}), (2, {"step": 90})):
        invalid = deepcopy(record)
        invalid["events"][index].update(bad)
        assert not _physical("spring_return", {}, {"switches": invalid})
    assert not _physical("spring_return", {}, {"switches": {**record, "violation": {"step": 4}}})


def campaign(root):
    # Use captured receipts for their real schema. The simulated second policy
    # loses the first layout. It may not inherit the other policy's later wins.
    saved = campaigns() / "39/gate39_sort"
    models = {"sol-luna": ["gpt-6.1-sol"], "other": ["gpt-6.1-sol"]}
    revisions = set()
    for model, n in zip(models, (3, 1), strict=True):
        out = root / model
        out.mkdir()
        for filename in ("choices", "audit", "replay", "bench_summary"):
            obj = json.loads((saved / f"{filename}.json").read_bytes())
            if filename == "choices":
                obj["records"] = obj["records"][:n]
                revisions.add(obj["revision"])
                if n == 1:
                    obj["records"][0]["success"] = False
            elif filename == "audit":
                obj = obj[:n]
                if n == 1:
                    obj[0]["evaluator"]["success"] = False
            elif filename == "replay":
                obj = obj[:n]
                for rep in obj:
                    rep["placement"] = {"status": "measured", "passed": True, "checks": {"clear": True}}
                if n == 1:
                    obj[0]["recorded_success"] = obj[0]["replayed_success"] = False
                    obj[0]["recording"] = "separate"
            else:
                obj["model"] = model
                obj["legs_detail"] = obj["legs_detail"][:n]
                if n == 1:
                    obj["legs_detail"][0].update(model_used=model, success=False, dir="separate")
                    obj.update(legs=1, successes=0, streak_passed=False)
            (out / f"{filename}.json").write_text(json.dumps(obj))
    protocol = {"cases": [{"task": "t701_sort_pads", "env": "t701", "depth_images": False,
                           "runs": {k: k for k in models}, "audit": "placement"}],
                "seed": 0, "states": [0, 1, 2], "models": models, "revision": revisions.pop(),
                "max_model_actions": 40, "max_wall_seconds": 180, "depth_reads": 24,
                "image_window": 1, "completion_limit": 4096, "episode_tokens": 75000, "policy": "adaptive",
                "maximum_episodes": 6, "maximum_new_tokens": 450000}
    (root / "protocol.json").write_text(json.dumps(protocol))


def test_comparison_counts_unpaired_cost_but_excludes_unpaired_scores(tmp_path):
    campaign(tmp_path)
    results = compare(tmp_path)
    assert results["all_attempts"]["attempts"] == 4
    assert results["all_attempts"]["tokens"] == 6152
    assert results["all_attempts"]["input_tokens"] + results["all_attempts"]["output_tokens"] == 6152
    assert results["paired"]["other"]["tokens_per_verified"] is None
    assert results["paired"]["sol-luna"]["verified"] == 1
    task = results["tasks"]["t701_sort_pads"]
    assert task["common_states"] == [0] and task["by_model"]["other"]["skipped"] == [1, 2]
    # The original Step 39 replay diverged on state 1. Credit only the two matches.
    assert not task["by_model"]["sol-luna"]["passed"]
    assert task["by_model"]["sol-luna"]["verified"] == 2
    replay = tmp_path / "sol-luna/replay.json"
    fixed = json.loads((campaigns() / "39/headless_sort.json").read_bytes())
    for row, archived in zip(fixed, json.loads(replay.read_bytes()), strict=True):
        row["placement"] = archived["placement"]
    replay.write_text(json.dumps(fixed))
    assert compare(tmp_path)["tasks"]["t701_sort_pads"]["by_model"]["sol-luna"]["passed"]


@pytest.mark.parametrize("field", ["initial_cameras", "initial_pose_sha256", "commands"])
def test_changed_evidence_rejected(tmp_path, field):
    campaign(tmp_path)
    path = tmp_path / "other/audit.json"
    obj = json.loads(path.read_bytes())
    obj[0][field] = "changed"
    path.write_text(json.dumps(obj))
    with pytest.raises(ValueError):
        compare(tmp_path)
