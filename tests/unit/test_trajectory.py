"""Regression replay must preserve failed episodes and expose physical drift."""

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
