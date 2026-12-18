"""Tests for the .env loader."""

from __future__ import annotations

import os
from pathlib import Path

import pytest

from cli.envfile import load_env_file

pytestmark = pytest.mark.unit


def test_loads_values_and_quotes(tmp_path, monkeypatch):
    f = tmp_path / ".env"
    f.write_text(
        "# comment\n"
        "PAI_LLM_BASE_URL=https://api.example.com/v1\n"
        'PAI_LLM_MODEL="m-1"\n'
        "\n"
        "PAI_TEST_QUOTED='v v'\n",
        encoding="utf-8",
    )
    monkeypatch.delenv("PAI_LLM_BASE_URL", raising=False)
    monkeypatch.delenv("PAI_LLM_MODEL", raising=False)
    monkeypatch.delenv("PAI_TEST_QUOTED", raising=False)
    loaded = load_env_file(f)
    assert loaded["PAI_LLM_BASE_URL"] == "https://api.example.com/v1"
    assert os.environ["PAI_LLM_BASE_URL"] == "https://api.example.com/v1"
    assert os.environ["PAI_LLM_MODEL"] == "m-1"
    assert os.environ["PAI_TEST_QUOTED"] == "v v"


def test_existing_env_wins(tmp_path, monkeypatch):
    f = tmp_path / ".env"
    f.write_text("PAI_LLM_MODEL=from_file\n", encoding="utf-8")
    monkeypatch.setenv("PAI_LLM_MODEL", "from_env")
    loaded = load_env_file(f)
    assert loaded == {}  # nothing new loaded
    assert os.environ["PAI_LLM_MODEL"] == "from_env"


def test_missing_file_is_noop(tmp_path):
    loaded = load_env_file(Path(tmp_path) / "nonexistent.env")
    assert loaded == {}
