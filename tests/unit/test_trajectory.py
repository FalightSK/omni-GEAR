"""Regression replay must preserve failed episodes and expose physical drift."""

import hashlib
import json

import pytest

from cli.main import main
from driver.trajectory import _rotation_deg, replay_recording

pytestmark = pytest.mark.unit


@pytest.fixture
def recording(session, tmp_path):
    session.observe()
    session.act({"arms": {"robot0": {"delta_pos": [0.01, 0, 0]}}})
    session.observe()
    session.finish("test")
    session.sink.close()
    return tmp_path / "out"


def test_failed_outcome_is_valid_replay(recording, tmp_path):
    report = tmp_path / "report.json"
    assert main(["replay", str(recording), "--report", str(report)]) == 0
    (data,) = json.loads(report.read_text())
    assert data["matched"] and not data["replayed_success"]
    assert data["replayed_actions"] == 1
    assert all(row["pixel_mae"] == 0 for row in data["initial_cameras"].values())
    assert main(["replay", str(recording), "--report", str(report)]) == 2


def test_drift_detected_even_when_outcome_unchanged(recording):
    path = recording / "decisions.jsonl"
    events = [json.loads(line) for line in path.read_text().splitlines()]
    event = next(e for e in events if e["type"] == "act_accepted")
    event["payload"]["arms"]["robot0"]["ee_pos"][0] += 0.02
    path.write_text("".join(json.dumps(e) + "\n" for e in events))
    report = replay_recording(recording)
    assert not report["matched"]
    assert report["first_difference"] == {"after_actions": 1, "reason": "robot0 position_m"}


def test_missing_frames_are_unknown(recording):
    for image in (recording / "observations").glob("*.png"):
        image.unlink()
    report = replay_recording(recording)
    assert report["matched"]
    assert all(not row["saved"] for row in report["initial_cameras"].values())


@pytest.fixture
def repeated_view(session, tmp_path):
    """Render a slightly different image at the same step, as can happen with EGL."""
    session.observe()
    render = session.renderer

    def changed(frames):
        images = dict(frames)
        images["third_person"] = images["third_person"].copy()
        images["third_person"][0, 0, 0] ^= 1
        return render(images)

    session.renderer = changed
    session.observe()
    session.act({"arms": {"robot0": {"delta_pos": [0.01, 0, 0]}}})
    session.finish("test")
    session.sink.close()
    root = tmp_path / "out"
    events = [json.loads(line) for line in (root / "decisions.jsonl").read_text().splitlines()]
    first, second = [e["payload"] for e in events if e["type"] == "observation"]
    assert first["step"] == second["step"] == 0
    return root, events, first, second


def test_repeated_view_preserves_both_camera_digests(repeated_view):
    root, _, first, second = repeated_view
    a, b = (view["cameras"]["third_person"] for view in (first, second))
    assert a["file"] == "observations/step_000000_third_person.png"
    assert a["file"] != b["file"] and a["sha256"] != b["sha256"]
    for meta in (a, b):
        assert hashlib.sha256((root / meta["file"]).read_bytes()).hexdigest() == meta["sha256"]
    report = replay_recording(root)
    assert report["matched"] and report["initial_cameras"]["third_person"]["pixel_mae"] == 0


@pytest.mark.parametrize("invalid", [None, "bytes", "step", "path", "size", "after_motion"])
def test_replay_distinguishes_legacy_recapture_from_corruption(repeated_view, invalid):
    root, events, first, second = repeated_view
    a, b = (view["cameras"]["third_person"] for view in (first, second))
    data = (root / b["file"]).read_bytes()
    (root / a["file"]).write_bytes(data + (b"bad" if invalid == "bytes" else b""))
    if invalid != "path":
        b["file"] = a["file"]
    if invalid == "step":
        second["step"] += 1
    if invalid == "size":
        b["size"] += 1
    if invalid == "after_motion":
        index = next(i for i, event in enumerate(events) if event["payload"] is second)
        events.append(events.pop(index))
    (root / "decisions.jsonl").write_text("".join(json.dumps(e) + "\n" for e in events))
    if invalid:
        with pytest.raises(ValueError, match="corrupt recorded image"):
            replay_recording(root)
        return
    report = replay_recording(root)
    row = report["initial_cameras"]["third_person"]
    assert report["matched"] and row["superseded"] and not row["saved"]
    assert row["initial_sha256"] == a["sha256"] and row["same_step_sha256"] == b["sha256"]
    assert "pixel_mae" not in row


def test_replay_without_motion_requires_matching_camera_and_depth(session, tmp_path):
    session.observe()
    patch = dict(x0=20, y0=20, x1=24, y1=24)
    reading = session.read_depth("third_person", patch)
    session.finish("abstain")
    session.sink.close()
    root = tmp_path / "out"
    transcript = root / "transcript.json"
    reading.update(type="depth_result", cached=False)
    transcript.write_text(json.dumps([reading, dict(reading, cached=True)]))
    report = replay_recording(root)
    assert report["scope"] == "observation_and_depth" and report["depth_checks"] == 1
    assert report["matched"] and not report["replayed_success"] and report["replayed_actions"] == 0
    reading["center_3d"][2] += 0.02
    transcript.write_text(json.dumps([reading]))
    changed = replay_recording(root)
    assert changed["first_difference"]["reason"] == "depth center_3d" and not changed["matched"]
    transcript.write_text(json.dumps([dict(reading, region={})]))
    with pytest.raises(ValueError, match="disagree"):
        replay_recording(root)
    transcript.write_text("[]")
    with pytest.raises(ValueError, match="missing recorded depth"):
        replay_recording(root)


def test_replay_rejects_an_empty_session(session, tmp_path):
    session.observe()
    session.finish("abstain")
    session.sink.close()
    with pytest.raises(ValueError, match="empty or incomplete"):
        replay_recording(tmp_path / "out")


def test_quaternion_sign_is_equivalent():
    assert _rotation_deg([1, 0, 0, 0], [-1, 0, 0, 0]) == 0


def test_legacy_gripper_substitutes_only_omissions(session, tmp_path, monkeypatch):
    from session.session import Session

    session.observe()
    session.act({"arms": {"robot0": {"gripper": 0.6}}})
    session.act({"arms": {"robot0": {}}})
    session.finish()
    session.sink.close()
    original = Session.act
    commands = []

    def capture(self, action):
        commands.append((action["arms"]["robot0"], self.last_observation.proprio["arms"]["robot0"]))
        return original(self, action)

    monkeypatch.setattr(Session, "act", capture)
    replay_recording(tmp_path / "out", legacy_measured_gripper=True)
    assert commands[0][0]["gripper"] == 0.6
    assert commands[1][0]["gripper"] == commands[1][1]["gripper_ratio"]
    replay_recording(tmp_path / "out")
    assert "gripper" not in commands[-1][0]
