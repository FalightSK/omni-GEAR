"""All fixtures are invented small receipts. No simulator or provider is accessed."""
import json

import pytest

from driver.comparison import compare, stats
from driver.receipts import digest, read
from recording.events import write_json_atomic

pytestmark = pytest.mark.unit


@pytest.fixture
def experiment(tmp_path):
    policies = ["adaptive", "assisted", "minimal"]
    case = {"task": "one", "env": "demo", "depth_images": True, "max_model_actions": 40, "role": "primary"}
    protocol = dict(states=[0, 1, 2], policies=policies, cases=[case], revision="frozen", model="luna",
                    max_wall_seconds=180, episode_tokens=100, depth_reads=24,
                    completion_limit=20, image_window=1, seed=0, max_initial_mae=0.05)
    roots = []
    for i, policy in enumerate(policies):
        root = tmp_path / policy
        roots.append(root)
        report = dict(task="one", model="luna", seed=0, init_state_index=0, reference=None, depth_images=True,
                      policy=policy, max_model_actions=40, max_wall_seconds=180, episode_tokens=100,
                      legs_detail=[])
        if i:
            report.update(vary_states=True, states_complete=True)
        else:
            report.update(required_per_task=3, streak_passed=True)
        audit, choices = [], []
        for state in protocol["states"]:
            success = i == 0 or (i == 1 and state == 2)
            tokens = (10, 20, 30)[i]
            request = {"total_tokens": tokens, "schemas_sha256": "1"*64}
            stop = "native" if success else "failure"
            leg = dict(task="one", success=success, init_state_index=state, identity_ok=True,
                       model_used="luna", model_actions=0, total_tokens=tokens, requests=1, depth_reads=0,
                       selection={"requests": [request]}, stop_reason=stop, mean_vlm_ms=700,
                       mean_sim_ms=None, wall_seconds=1, dir=str(root / str(state)))
            report["legs_detail"].append(leg)
            choices.append(dict(task="one", state=state, success=success, verified_images=1, stop=stop,
                                env="demo", turns=[{"usage": {"total_tokens": tokens}}], completion_limit=20,
                                image_window=1, actions_sha256=digest([])))
            limits = {"wall_seconds": 180, "model_actions": 40, "depth_queries": 24}
            identity = {"benchmark": "demo", "task": "one", "seed": 0, "init_state_index": state}
            audit.append(dict(runtime={"config_sha256": "same"}, initial_cameras={"cam": "same"},
                              initial_pose_sha256="identical", identity=identity, commands=[],
                              accepted_phases=[], evaluator={"success": success}, limits=limits))
        write_json_atomic(root / "bench_summary.json", report)
        write_json_atomic(root / "choices.json", {"revision": "frozen", "records": choices})
        write_json_atomic(root / "audit.json", audit)
    return protocol, roots


def test_cost_includes_failures_streak_and_overlap_are_separate(experiment):
    report = compare(*experiment)
    assert report["primary_passed"] and report["savings_gate"]
    assert report["summary"]["minimal"]["tokens_per_success"] is None
    assert report["summary"]["assisted"]["tokens_per_success"] == 60
    assert report["paired_successes"]["assisted"]["assisted"]["tokens_per_success"] == 20
    assert report["paired_successes"]["minimal"]["adaptive"]["attempts"] == 0
    assert report["summary"]["assisted"]["mean_sim_ms"] is None
    assert report["token_reduction_fraction"] == pytest.approx(2/3, abs=1e-6)
    assert stats([])["tokens_per_attempt"] is None


@pytest.mark.parametrize("drift", ["missing", "duplicate", "revision", "runtime", "seed", "duplicate_state",
                                   "usage", "command", "native", "state", "cap", "streak", "incomplete"])
def test_no_claim_from_incomplete_or_corrupted_pairs(experiment, drift):
    protocol, roots = experiment
    root = roots[1]
    audit, trial, report = (read(root / f) for f in ("audit.json", "choices.json", "bench_summary.json"))
    if drift == "missing":
        roots.pop()
    elif drift == "duplicate":
        roots.append(root)
    elif drift == "revision":
        trial["revision"] = "other"
    elif drift == "runtime":
        audit[0]["runtime"] = {}
    elif drift == "seed":
        audit[0]["identity"]["seed"] = 11
    elif drift == "usage":
        trial["records"][0]["turns"][0]["usage"]["total_tokens"] += 1
    elif drift == "command":
        audit[0]["commands"].append({})
    elif drift == "native":
        audit[1]["evaluator"]["success"] = True
    elif drift == "cap":
        report["episode_tokens"] += 1
    elif drift == "state":
        trial["records"][0]["state"] = 7
    elif drift == "duplicate_state":
        report["legs_detail"][1]["init_state_index"] = 0
    elif drift == "streak":
        report["streak_passed"] = True
    elif drift == "incomplete":
        report["states_complete"] = False
    for path, data in [("audit.json", audit), ("choices.json", trial), ("bench_summary.json", report)]:
        write_json_atomic(root / path, data)
    with pytest.raises(ValueError):
        compare(protocol, roots)


def test_pixel_drift_requires_direct_check_before_savings(experiment):
    import hashlib

    from PIL import Image

    protocol, roots = experiment
    for i, root in enumerate(roots):
        evidence = read(root / "audit.json")
        for state in range(3):
            out = root / str(state)
            out.mkdir()
            frame = out / "view.png"
            image = Image.new("RGB", (16, 16))
            image.putpixel((0, 0), (i, i, i))
            image.save(frame)
            evidence[state]["initial_cameras"] = {"cam": hashlib.sha256(frame.read_bytes()).hexdigest()}
            event = {"type": "observation", "payload": {"cameras": {"cam": {"file": "view.png"}}}}
            (out / "decisions.jsonl").write_text(json.dumps(event))
        write_json_atomic(root / "audit.json", evidence)
    assert compare(*experiment)["savings_gate"] is None
    assert compare(*experiment, pixels=True)["savings_gate"]
    with pytest.raises(ValueError, match="image discrepancy"):
        compare(dict(protocol, max_initial_mae=0), roots, pixels=True)
    frame.write_bytes(b"different")
    with pytest.raises(ValueError, match="Unverified"):
        compare(*experiment, pixels=True)


def test_explicit_finish_requires_corresponding_recorder_stop(experiment):
    _, roots = experiment
    folder = roots[1]
    trial = read(folder / "choices.json")
    report = read(folder / "bench_summary.json")
    audit = read(folder / "audit.json")
    trial["records"][0]["stop"] = None
    report["legs_detail"][0]["stop_reason"] = "finished_by_client"
    write_json_atomic(folder / "choices.json", trial)
    write_json_atomic(folder / "bench_summary.json", report)
    with pytest.raises(ValueError, match="Invalid evidence"):
        compare(*experiment)
    audit[0]["recorder_stop"] = "finished_by_client"
    write_json_atomic(folder / "audit.json", audit)
    assert compare(*experiment)["summary"]["assisted"]["stops"]["finished_by_client"] == 1
