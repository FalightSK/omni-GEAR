"""Shared fixtures for the harness test suite.

Markers (pyproject.toml): unit, e2e_mock, sim, smoke_llm — see docs/testing.md.
"""

from __future__ import annotations

from pathlib import Path

import pytest

from environments.registry import load_episode
from recording.artifacts import RecordingSink
from recording.events import EventEmitter
from recording.frames import frames_to_png
from session.session import Budgets, Session

REPO_ROOT = Path(__file__).resolve().parents[1]
CONFIG_ROOT = REPO_ROOT / "configs"


@pytest.fixture
def bundle():
    return load_episode("mock", "mock_pick_place", seed=0, config_root=CONFIG_ROOT)


@pytest.fixture
def session(bundle, tmp_path):
    emitter = EventEmitter()
    sink = RecordingSink(tmp_path / "out")
    emitter.subscribe(sink.on_event)
    return Session(
        backend=bundle.backend,
        budgets=Budgets(
            model_actions=int(bundle.budgets["model_actions"]),
            native_steps=int(bundle.budgets["native_steps"]),
            wall_seconds=float(bundle.budgets["wall_seconds"]),
            depth_queries=int(bundle.budgets.get("depth_queries", 0)),
        ),
        emitter=emitter,
        sink=sink,
        renderer=frames_to_png,
        briefing=bundle.briefing,
    )
