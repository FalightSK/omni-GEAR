"""Reference packages (v1.3, D-025): loading, validation, formatting."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from environments.backend import ConfigError
from session.reference import (
    format_reference_text,
    load_reference,
    validate_reference,
)

pytestmark = pytest.mark.unit

REPO_ROOT = Path(__file__).resolve().parents[2]
REFERENCE_ROOT = REPO_ROOT / "configs" / "references"


def _package(task: str = "libero_spatial/0") -> dict:
    return {
        "schema_version": "pai-reference-v1",
        "task": task,
        "kind": "text_steps",
        "steps": [{"title": "a", "detail": "do a"}, {"title": "b", "detail": "do b"}],
        "notes": ["note one"],
    }


def test_load_shipped_reference_for_matching_task():
    pkg = load_reference("libero_spatial-0", "libero_spatial/0", reference_root=REFERENCE_ROOT)
    assert pkg["kind"] == "text_steps+trajectory"
    assert len(pkg["steps"]) >= 5
    assert all(s["title"] and s["detail"] for s in pkg["steps"])
    # the trajectory modality: world-frame waypoints with a gripper column
    assert len(pkg["trajectory"]) >= 5
    for wp in pkg["trajectory"]:
        assert len(wp["target"]) == 3
        assert wp.get("gripper") in (0.0, 1.0, None)
    formatted = format_reference_text(pkg)
    assert "Demonstrated waypoints" in formatted
    assert "W1:" in formatted


def test_load_reference_rejects_task_mismatch(tmp_path):
    bad = tmp_path / "wrong_task.json"
    bad.write_text(json.dumps(_package(task="other/task")), encoding="utf-8")
    with pytest.raises(ConfigError, match="mismatched reference"):
        load_reference(str(bad), "libero_spatial/0")


def test_load_reference_missing_file(tmp_path):
    with pytest.raises(ConfigError, match="not found"):
        load_reference(str(tmp_path / "nope.json"), "libero_spatial/0")


def test_validate_rejects_bad_shapes():
    with pytest.raises(ConfigError):
        validate_reference({"schema_version": "x"}, "t")  # not a package
    pkg = _package()
    with pytest.raises(ConfigError):
        validate_reference({**pkg, "steps": []}, "libero_spatial/0")  # empty steps
    with pytest.raises(ConfigError):
        validate_reference({**pkg, "steps": [{"title": "x"}]}, "libero_spatial/0")  # no detail
    with pytest.raises(ConfigError):
        validate_reference({**pkg, "kind": "video"}, "libero_spatial/0")  # wrong kind


def test_format_reference_text_numbered_with_notes():
    text = format_reference_text(_package())
    lines = text.splitlines()
    assert lines[0].startswith("1. a — do a")
    assert lines[1].startswith("2. b — do b")
    assert lines[-1] == "Note: note one"


# -- session semantics --------------------------------------------------------


def _session_with(bundle, tmp_path, reference=None):
    from recording.artifacts import RecordingSink
    from recording.events import EventEmitter
    from session.session import Budgets, Session

    emitter = EventEmitter()
    sink = RecordingSink(tmp_path / "out")
    emitter.subscribe(sink.on_event)
    return Session(
        backend=bundle.backend,
        budgets=Budgets(model_actions=40, native_steps=600, wall_seconds=600, depth_queries=10),
        emitter=emitter,
        sink=sink,
        briefing=bundle.briefing,
        reference=reference,
    )


def test_read_reference_one_time_delivery(bundle, tmp_path):
    s = _session_with(bundle, tmp_path, reference=_package())
    first = s.read_reference()
    assert first["outcome"] == "completed"
    assert first["reference"]["steps"]
    second = s.read_reference()
    assert second["outcome"] == "rejected"
    assert second["reason"] == "reference_already_delivered"


def test_read_reference_not_configured(bundle, tmp_path):
    s = _session_with(bundle, tmp_path, reference=None)
    out = s.read_reference()
    assert out["outcome"] == "rejected" and out["reason"] == "reference_not_configured"


def test_briefing_merges_computed_camera_parameters(bundle, tmp_path):
    s = _session_with(bundle, tmp_path)
    cp = (s.briefing or {}).get("scene", {}).get("camera_parameters")
    assert cp is not None
    # computed from the live mock backend, not hand-maintained
    assert set(cp) == {"third_person", "wrist"}
    assert cp["third_person"]["image_right_world"] == [1.0, 0.0, 0.0]
    assert "moves with the gripper" in cp["wrist"]["pose"]
