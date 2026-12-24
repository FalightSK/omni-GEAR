import hashlib
import json
import math
from pathlib import Path

import pytest

from cli.baseline import first_difference, partition, verified
from driver.evaluation import initial_pair, reviewed_pair, score_pair, score_roles
from driver.receipts import read

pytestmark = pytest.mark.unit


def test_patch_pair_is_bound_to_reviewed_image_bytes(tmp_path):
    stage = {"A": dict(camera="eye", xywh=[0, 0, 3, 3]), "B": dict(camera="eye", xywh=[4, 4, 3, 3])}
    steps = [dict(op="pick", region="A"), dict(op="place", region="B")]
    call = dict(name="manipulate", arguments=json.dumps(dict(frame=1, steps=steps)))
    pair = initial_pair([dict(type="adaptive_event", skill="track_patches", stage=stage),
                         dict(type="assistant", tool_calls=[call])])
    digest = hashlib.sha256(b"original").hexdigest()
    review = dict(initial_cameras={"eye": digest}, source={"eye": [1, 1, 1, 1]},
                  destination={"eye": [5, 5, 5, 5]})
    ref = dict(file="eye.png", sha256=digest)
    event = dict(type="observation", payload=dict(cameras={"eye": ref}))
    (tmp_path/"decisions.jsonl").write_text(json.dumps(event))
    (tmp_path/"eye.png").write_bytes(b"original")
    assert reviewed_pair(tmp_path, pair, review) == "correct"
    (tmp_path/"eye.png").write_bytes(b"changed")
    with pytest.raises(ValueError, match="Changed camera"):
        reviewed_pair(tmp_path, pair, review)


def test_initial_pair_never_scores_post_motion_or_changed_frames():
    call = dict(type="assistant", tool_calls=[dict(name="relocate", arguments=
                '{"frame":1,"source":[0,0,2,2],"destination":[4,4,6,6]}')])
    pair = initial_pair([call])
    hashes = {"birdview": "digest"}
    review = dict(initial_cameras=hashes, source={"birdview": [0, 0, 2, 2]},
                  destination={"birdview": [4, 4, 6, 6]})
    assert score_pair(pair, review, hashes) == "correct"
    assert score_pair(pair[::-1], review, hashes) == "wrong_source"
    assert score_pair(pair, dict(review, destination={}), hashes) == "uncertain"
    hidden = dict(review, source={})
    assert score_roles(pair[::-1], hidden, hashes) == {"source": "uncertain", "destination": "wrong"}
    assert score_pair(pair[::-1], hidden, hashes) == "wrong_destination"
    assert initial_pair([dict(type="act_result", outcome="partial"), call]) is None
    with pytest.raises(ValueError):
        score_pair(pair, review, {"birdview": "changed"})


def test_reserve_excludes_either_overlap_and_keeps_members_private():
    tasks = {"old": ("a", "x", "slide"), "same_scene": ("a", "y", "placement"),
             "same_goal": ("b", "x", "slide"), "new": ("c", "z", "placement"),
             "duplicate": ("c", "z", "placement")}
    result = partition(tasks, {"old"})
    assert result["reserved"] == 1 and "duplicate" not in str(result)
    assert result == partition(dict(reversed(list(tasks.items()))), {"old"})


def test_first_difference_includes_truncated_sequences():
    assert first_difference([1], [1]) is None
    assert first_difference([1, 2], [1]) == first_difference([1], [1, 2]) == 2
    assert first_difference([1, 2], [3, 2]) == 1


def test_custom_goal_still_needs_matching_replay():
    report = dict(matched=True, config_match=True, pads={"passed": True}, placement={"passed": True})
    assert verified(report, "pads") and not verified(report, "placement")
    report.update(recorded_success=True, replayed_success=True)
    assert verified(report, "placement")
    report["config_match"] = False
    assert not verified(report, "pads") and not verified(report, "placement")


def test_phase_c_counts_contact_free_progress_separately_from_arrival():
    root = Path(__file__).resolve().parents[2] / "docs/evidence/86"
    spec = read(root / "protocol.json")["offline"]
    routes = read(root / "offline.json")
    assert set(routes) == {"6", "8", "43", "55", "57", "60", "66", "19", "37"}
    for key, row in routes.items():
        assert row["task"] == "libero_90/" + key
        assert row["state"] == int(key == "19")
        assert row["endpoint_ik"]["reachable"] and not row["endpoint_ik"]["collision_checked"]
        assert row["baseline"]["None"]["actions"] == 0
        assert row["probes"][0]["camera"] == spec["views"][0]
        remaining = math.hypot(*row["feedback"]["residual_xyz_m"])
        progress = math.dist(row["origin"], row["target"]) - remaining
        assert row["progress_m"] == pytest.approx(progress, abs=.000002)
        assert row["feedback"]["within_tolerance"] == (remaining < spec["tolerance_m"])
        assert len(row["contacts"]) == row["actions"]
        clean = not row["prior_contacts"] and not any(row["contacts"])
        assert row["contact_free_progress"] == (clean and progress > spec["progress_m"])
    assert sum(r["contact_free_progress"] for r in routes.values()) >= spec["required"] == 6


@pytest.mark.parametrize(
    "step", "84 85 86 87 88 91 92 93 94 95 96 97 98 99 100 101 102 103 104 106 108 109 110".split())
def test_frozen_commands_probes_and_costs(step):
    root = Path(__file__).resolve().parents[2] / "docs/evidence" / step
    frozen = read(root / "protocol.json")
    if step in {"84", "85", "86", "87", "88", "91", "92"}:
        offline = read(root / ("coordinate-errors.json" if step == "92" else "offline.json"))
    if step == "84":
        assert len({(r["task"], r["state"]) for r in offline}) == len(offline) == 40
    elif step == "110":
        prior = root.parent / "109"
        original = read(prior / "protocol.json")
        for k in ("cases", "tokens", "seconds", "actions", "completion", "window", "policy"):
            assert frozen[k] == original[k]
        assert frozen["model"] == "gpt-6.1-sol"
        scores = read(root / "scorecard.json")
        for case in frozen["cases"]:
            n = case["name"]
            run, = read(root / n / "choices.json")["records"]
            assert run["turns"] and all(t["model"] == "gpt-6.1-sol" and t["reasoning_effort"] == "low"
                                        and t["route"] == "vision_control" for t in run["turns"])
            left, right = (read(base / n / "audit.json")[0] for base in (prior, root))
            for key in ("initial_cameras", "initial_pose_sha256"):
                assert left[key] and left[key] == right[key]
            score = scores[n]
            assert score["planning_tokens"] == 0 and score["control_tokens"] == score["tokens"]
            assert score["initial_schema"] == score["baseline_control_schema"]
            assert score["initial_system"] == score["baseline_control_system"]
            assert set(score["control_tools"]) == {"act", "observe", "finish", "read_depth"}
    elif step == "109":
        assert frozen["policy"] == "gear" and frozen["model"] == "luna-sol"
        assert len(frozen["cases"]) == 3 and frozen["tokens"] == 100_000
        for case in frozen["cases"]:
            run, = read(root / case["name"] / "choices.json")["records"]
            plan, *control = run["turns"]
            assert plan["model"] == "gpt-6-luna" and plan["reasoning_effort"] == "xhigh"
            assert not plan["tool_calls"] and plan["content"].strip() and plan["route"] == "plan"
            assert control and all(t["model"] == "gpt-6.1-sol" and t["reasoning_effort"] == "low"
                                   and t["route"] == "vision_control" for t in control)
            score = read(root / "scorecard.json")[case["name"]]
            assert set(score["control_tools"]) == {"act", "observe", "finish", "read_depth"}
            assert score["planning_tokens"] + score["control_tokens"] == score["tokens"]
    elif step in {"104", "106", "108"}:
        if step == "108":
            prior = read(root.parent / "106/protocol.json")
            assert frozen["cases"] == prior["cases"] and frozen["source"] != prior["source"]
            assert frozen["tokens"] == 100_000 and frozen["actions"] == 40 and frozen["seconds"] == 180
            assert frozen["depth_queries"] and not frozen["libero_depth"]
            results = read(root / "scorecard.json")
            incomplete = [name for name, row in results.items() if not row["matched"]]
            assert incomplete == ["close-0-principles"]
            folder = root / incomplete[0]
            assert read(folder / "choices.json")["records"][0]["quarantined"]
            assert read(folder / "result.json")["counts"]["act_accepted"] == 16
            assert len(read(folder / "audit.json")[0]["commands"]) == 17
            assert not results[incomplete[0]]["verified"]
            for row in results.values():
                assert row["views"] and all("_depth" not in view for view in row["views"])
                assert "max_delta_pos_m" in row["instructions"]
        if step == "106":
            assert frozen["tokens"] == 100_000
            assert frozen["cases"] == read(root.parent / "104/protocol.json")["cases"]
            replay = read(root / "offline.json")
            assert set(replay) == {c["name"] for c in frozen["cases"]}
            for k, v in replay.items():
                assert v["exact_actions"] and v["tool_bytes"][1] < v["tool_bytes"][0]
                if k == "close-0-raw":
                    assert v["matched"] and v["stop"] == "unchanged_observation"
                else:
                    assert v["exhausted"] and v["budget"]["remaining"] > v["budget"]["reserve"]
        assert len(frozen["cases"]) == 6
        assert frozen["reasoning_effort"] == "provider default (omitted)"
        scores = read(root / "scorecard.json")
        for a, b in zip(frozen["cases"][::2], frozen["cases"][1::2], strict=True):
            assert {a["policy"], b["policy"]} == {"raw", "principles"}
            assert dict(a, name=b["name"], policy=b["policy"]) == b
            left, right = (read(root / c["name"] / "audit.json")[0] for c in (a, b))
            for key in ("initial_cameras", "initial_pose_sha256"):
                assert left[key] and left[key] == right[key]
            x, y = (scores[c["name"]] for c in (a, b))
            assert x["initial_schema"] == y["initial_schema"]
            assert x["initial_system"] != y["initial_system"]
    elif step == "103":
        prior = read(root.parent / "102/protocol.json")
        assert frozen["source"] != prior["source"]
        assert frozen["cases"] == [dict(c, requires=None) for c in prior["cases"]
                                   if c["name"] in {"mug-0", "identity-1"}]
    elif step == "102":
        assert frozen["source"] == read(root.parent / "101/protocol.json")["source"]
        assert len(frozen["cases"]) == 21
        for i, c in enumerate(frozen["cases"]):
            assert c["state"] == (30 if c["pad_goal"] else 21) + i % 3
            assert c["requires"] == (frozen["cases"][i-1]["name"] if i % 3 else None)
    elif step == "101":
        assert [c["state"] for c in frozen["cases"]] == [20]
    elif step == "100":
        assert [c["state"] for c in frozen["cases"]] == [15, 18, 19, 20]
        assert read(root / "scorecard.json")["object-anchor-3"]["wrong_object_contact"]
    elif step == "99":
        assert [c["state"] for c in frozen["cases"]] == [15, 18, 19, 20]
    elif step == "98":
        assert [c["state"] for c in frozen["cases"]] == [13, 15, 16, 17]
    elif step == "97":
        assert [c["state"] for c in frozen["cases"]] == [10, 12, 13, 14, 7, 9, 10, 11]
    elif step == "96":
        assert [c["state"] for c in frozen["cases"]] == [7, 9, 10, 11]*2
    elif step == "95":
        assert frozen["source"] == read(root.parent / "94/protocol.json")["source"]
        assert len(frozen["cases"]) == 15
        for i, c in enumerate(frozen["cases"]):
            assert c["state"] == (26 if c["pad_goal"] else 6) + i % 3
            assert c["requires"] == (frozen["cases"][i-1]["name"] if i % 3 else None)
    elif step == "94":
        assert frozen["cases"] == [c for c in read(root.parent / "93/protocol.json")["cases"]
                                   if c["name"] in {"clutter", "object-anchor"}]
    elif step == "93":
        assert frozen["cases"] == [c for c in read(root.parent / "92/protocol.json")["cases"]
                                   if not c["pad_goal"]]
    elif step == "92":
        assert len(offline) == 8
        assert all(21 <= value <= 26 for pair in offline.values() for value in pair)
    elif step == "91":
        assert [r["reach"]["depth_left"] for r in offline] == [5, 9]
        assert all(not r["reach"]["within_tolerance"] for r in offline)
        prior = read(root.parent / "87/protocol.json")["cases"]
        assert len(frozen["cases"]) == 6 and all(c in prior for c in frozen["cases"])
    elif step == "88":
        prior = read(root.parent / "87/protocol.json")["cases"]
        assert frozen["cases"] == [c for c in prior if c["name"] == "clutter"]
        assert len(offline) == 6
        for turn in (2, 4, 5):
            original, candidate = [r for r in offline if r["turn"] == turn]
            assert original["guard"] == "original" and candidate["guard"] == "candidate"
            assert not original["goal"] and candidate["goal"] == (turn != 5)
            if turn == 5:
                assert original["end_xyz"] == candidate["end_xyz"]
            else:
                assert candidate["end_xyz"][2] - original["end_xyz"][2] > .035
    elif step == "87":
        assert frozen["cases"] == read(root.parent / "85/protocol.json")["cases"]
        assert len(offline) == 8
        for case in ("transfer", "side"):
            group = [r for r in offline if r["case"] == case]
            assert {(r["yaw_rad"], r["friction"]) for r in group} == {
                (0, 1.8), (.12, 1.8), (0, 2.2), (-.12, 2.2)}
            for r in group:
                assert (r["original_hold_steps"] == 500) == (case == "transfer")
                assert r["candidate_hold_steps"] == r["idle_hold_steps"] == 500
                assert abs(r["candidate_rise_m"] - .09) <= .004
                assert (abs(r["idle_rise_m"] - .09) <= .004) == (case == "transfer")
    elif step == "85":
        assert frozen["cases"] == read(root.parent / "84/protocol.json")["cases"]
    else:
        prior = read(root.parent / "85/protocol.json")["cases"]
        assert len(frozen["cases"]) == 7 and all(c in prior for c in frozen["cases"])
    results = read(root / "scorecard.json")
    assert set(results) == {c["name"] for c in frozen["cases"]}
    spent = 0
    for c in frozen["cases"]:
        folder = root / c["name"]
        row = results[c["name"]]
        if "skip" in row:
            assert ((c["requires"] and not results[c["requires"]].get("verified"))
                    or spent + frozen["tokens"] > frozen["allocation"])
            continue
        assert spent + frozen["tokens"] <= frozen["allocation"]
        report = read(folder / "bench_summary.json")
        leg, = report["legs_detail"]
        audit, = read(folder / "replay.json")
        choices = read(folder / "choices.json")
        assert choices["revision"] == frozen["source"]
        assert report["model"] == leg["model_used"] == frozen["model"]
        assert report["policy"] == c.get("policy", frozen["policy"])
        assert report["max_wall_seconds"] == frozen["seconds"]
        assert report["max_model_actions"] == frozen["actions"]
        assert report["episode_tokens"] == frozen["tokens"]
        assert report["instruction"] == c["instruction"]
        assert report["seed"] == c["seed"]
        assert audit["recording"] == leg["dir"]
        assert leg["task"] == c["task"] and leg["init_state_index"] == c["state"]
        if c["pad_goal"] and not leg["model_actions"]:
            assert audit["replayed_actions"] == 0
            assert audit["pads"] == {"passed": False, "reason": "ineligible"}
        elif c["pad_goal"]:
            assert audit["pads"]["goal"] == c["pad_goal"]
        assert row["verified"] == verified(audit, c["probe"])
        if step == "97":
            assert row["protocol_match"] is False
            assert row["configured_completion_limit"] == frozen["completion"] + 1
            assert row["max_completion_used"] <= frozen["completion"]
        if step in {"85", "86", "87", "88", "91", "92", "93", "94"} and c["probe"] != "retention":
            review = read(root.parent / "85/review.json")[c["name"]+"/leg_01"]
            hashes = read(folder / "audit.json")[0]["initial_cameras"]
            assert row["roles"] == score_roles(row["pair"], review, hashes)
            if step == "92" and row["pair"] and not c["pad_goal"]:
                for role, box in zip(("source", "destination"), row["pair"], strict=True):
                    expected = review[role][box[0]]
                    assert offline[c["name"] + "/" + role] == [
                        (box[i+1]+box[i+3]-expected[i]-expected[i+2])/2 for i in range(2)]
            assert row["corrected_grounding"] == score_pair(row["pair"], review, hashes)
            assert leg["selection"]["initial_pair"] == row["pair"]
        assert row["tokens"] == leg["total_tokens"]
        assert row["actions"] == leg["model_actions"]
        spent += row["tokens"]
    assert spent <= frozen["allocation"]


def test_grounding_reviews_match_archived_frames_and_control_replays():
    evidence = Path(__file__).resolve().parents[2] / "docs/evidence"
    root = evidence / "85"
    manifest = read(root / "protocol.json")
    annotations = root / "review.json"
    digest = hashlib.sha256(annotations.read_bytes().replace(b"\r\n", b"\n")).hexdigest()
    assert digest == manifest["review_sha256"]
    review = read(annotations)
    assert set(review) == {c["name"]+"/leg_01" for c in manifest["cases"] if c["probe"] != "retention"}
    for key, item in review.items():
        audit, = read(evidence / "84" / key.split("/")[0] / "audit.json")
        assert score_pair(item["pair"], item, audit["initial_cameras"]) == item["result"]
    replays = read(root / "offline.json")
    assert len(replays) == 10
    assert all(r["matched"] and r["exact_actions"] and not r["exhausted"] for r in replays.values())
    for case in ("clutter", "scene", "open"):
        assert any("Unverified pixels" in stage and "Depth left" in stage
                   for stage in replays[case]["unverified_routes"])
