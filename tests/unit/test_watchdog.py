"""Step 3 unit tests: deterministic EpisodeWatchdog and sim_ms telemetry."""

from __future__ import annotations

import json
import time

import pytest

from environments.registry import load_episode
from recording.artifacts import RecordingSink
from recording.events import EventEmitter
from recording.frames import frames_to_png
from session.session import STOP_WATCHDOG, Budgets, Session
from session.watchdog import EpisodeWatchdog

pytestmark = pytest.mark.unit


def _make_session(tmp_path):
    bundle = load_episode("mock", "mock_pick_place", seed=0)
    emitter = EventEmitter()
    sink = RecordingSink(tmp_path / "out")
    emitter.subscribe(sink.on_event)
    s = Session(
        backend=bundle.backend,
        budgets=Budgets(model_actions=20, native_steps=200, wall_seconds=30.0, depth_queries=5),
        emitter=emitter,
        sink=sink,
        renderer=frames_to_png,
        briefing=bundle.briefing,
    )
    return s, tmp_path / "out"


def test_watchdog_aborts_on_idle_timeout_and_writes_result(tmp_path):
    s, out = _make_session(tmp_path)
    wd = EpisodeWatchdog(s, wall_seconds=10.0, idle_timeout_s=0.06, poll_interval_s=0.01)
    s.attach_watchdog(wd)
    wd.start()

    deadline = time.monotonic() + 2.0
    while s.active and time.monotonic() < deadline:
        time.sleep(0.02)

    assert not s.active
    assert s.stop_reason == STOP_WATCHDOG
    result = json.loads((out / "result.json").read_text(encoding="utf-8"))
    assert result["stop_reason"] == STOP_WATCHDOG
    assert result["success"] is False


def test_normal_finish_stops_watchdog_and_records_sim_ms(tmp_path):
    s, out = _make_session(tmp_path)
    wd = EpisodeWatchdog(s, wall_seconds=10.0, idle_timeout_s=0.5, poll_interval_s=0.02)
    s.attach_watchdog(wd)
    wd.start()

    s.observe()
    fb = s.act({"arms": {"robot0": {"delta_pos": [0.01, 0.0, 0.0]}}})
    assert "sim_ms" in fb and fb["sim_ms"] >= 0.0
    s.finish("done")

    assert s.stop_reason == "finished_by_client"
    result = json.loads((out / "result.json").read_text(encoding="utf-8"))
    assert result["telemetry"]["acts"] == 1
    assert result["telemetry"]["mean_sim_ms"] >= 0.0


def test_watchdog_during_action_reconciles_accepted_count(tmp_path, monkeypatch):
    import threading

    session, root = _make_session(tmp_path)
    session.observe()
    execute = session.backend.execute
    started = threading.Event()

    def expire():
        started.set()
        session.abort()

    timer = threading.Thread(target=expire)

    def delayed(targets):
        timer.start()
        assert started.wait(1)
        timer.join(.2)
        return execute(targets)

    monkeypatch.setattr(session.backend, "execute", delayed)
    session.act({"arms": {"robot0": {"delta_pos": [.01, 0., 0.]}}})
    timer.join(3)
    assert not timer.is_alive()
    result = json.loads((root / "result.json").read_bytes())
    events = [json.loads(line) for line in (root / "decisions.jsonl").read_bytes().splitlines()]
    assert result["stop_reason"] == STOP_WATCHDOG
    assert result["counts"]["act_accepted"] == sum(e["type"] == "act_accepted" for e in events) == 1
    assert result["budgets"]["model_actions"]["used"] == 1
