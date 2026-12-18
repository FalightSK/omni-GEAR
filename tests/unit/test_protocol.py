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
