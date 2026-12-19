"""Holdout discovery reads identifiers and hashes, never task solutions."""
import zipfile

import pytest

from cli import protocol

pytestmark = pytest.mark.unit


def test_inventory_normalizes_old_paths_and_archive_formats(tmp_path):
    name = "libero_" + "goal"
    (tmp_path / "receipt.json").write_text(f"{name}/00 {name}-01")
    (tmp_path / "decisions.jsonl").write_text(f"{name}_2\n{name}_3")
    (tmp_path / "test.py").write_text(f"prefix_{name}/4")
    (tmp_path / "observations").mkdir()
    (tmp_path / "observations/index.json").write_text(f"{name}/7")
    with zipfile.ZipFile(tmp_path / "run.zip", "w") as out:
        out.writestr("log/fixture.csv", f"{name}/5")
        out.writestr("log/decisions.jsonl", f"{name}_6\n{name}/8")
        out.writestr("log/archive.png", f"{name}/9")
    info = protocol.inventory(tmp_path)
    assert info == {"files": 5, "ids": [f"{name}/{i}" for i in (0, 1, 2, 4, 5, 6)]}


def test_fingerprint_normalizes_line_endings(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(protocol.subprocess, "check_output", lambda args: b"source.py\x00")
    (tmp_path / "source.py").write_bytes(b"line\r\n")
    assert protocol.files() == {"source.py": protocol.sha(b"line\n")}


def test_signal_config_matches_reserved_rule():
    import json
    from pathlib import Path

    import yaml

    root = Path(__file__).resolve().parents[2]
    reserved = json.loads((root / "docs/evidence/31/signal-reservation.json").read_bytes())
    selected = min(reserved["variants"], key=lambda entry: entry["sha256"])
    for entry in reserved["variants"]:
        assert entry["sha256"] == protocol.sha((reserved["scorer_revision"]+"/"+entry["id"]).encode())
    cfg = yaml.safe_load((root / "configs/tasks/t701_signal_select.yaml").read_bytes())
    cue = selected["first"]
    assert cfg["signal"]["match"] == (selected["rule"] == "match")
    assert cfg["signal"]["layouts"] == [[0, cue], [0, 1-cue], [1, 1-cue]]


def test_matching_signal_reverses_only_the_instruction_and_required_side():
    from pathlib import Path

    import yaml

    from environments.t701.signal import Signal

    tasks = Path(__file__).resolve().parents[2] / "configs/tasks"
    original = yaml.safe_load((tasks / "t701_signal_select.yaml").read_bytes())
    flipped = yaml.safe_load((tasks / "regression/matching_signal.yaml").read_bytes())
    assert original.pop("task") != flipped.pop("task")
    assert "different" in original.pop("description") and "same" in flipped.pop("description")
    for state in range(3):
        a, b = (Signal.load(config["signal"], state) for config in (original, flipped))
        assert a.scene == b.scene and a.cue == b.cue == b.active != a.active
    assert original["signal"].pop("match") is False and flipped["signal"].pop("match") is True
    assert original == flipped
