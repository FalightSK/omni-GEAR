"""Session behavior: observe-before-act, budgets, events, result assembly."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from recording.artifacts import RecordingSink
from recording.events import EventEmitter
from session.session import Budgets, Session

pytestmark = pytest.mark.unit


def _read_result(out: Path) -> dict:
    return json.loads((out / "result.json").read_text(encoding="utf-8"))


def _read_events(out: Path) -> list[dict]:
    path = out / "decisions.jsonl"
    lines = [line for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
    return [json.loads(line) for line in lines]


def test_act_requires_observe_first(session, tmp_path):
    feedback = session.act({"arms": {"robot0": {}}})
    assert feedback["outcome"] == "rejected"
    assert feedback["reason"] == "observe_first"
    assert session.model_actions_used == 0
    types = [e["type"] for e in _read_events(tmp_path / "out")]
    assert "session_start" in types
    assert types[-1] == "act_rejected"


def test_observe_persists_frames(session, tmp_path):
    payload = session.observe()
    assert payload["step"] == 0
    assert payload["frame"] == "world"
    out = tmp_path / "out"
    files = list((out / "observations").iterdir())
    assert len(files) == len(payload["cameras"]) == 2
    for fname in payload["cameras"].values():
        assert (out / fname).exists()


def test_hold_act_consumes_exactly_one_action(session):
    session.observe()
    feedback = session.act({"arms": {"robot0": {}}})
    assert feedback["outcome"] == "completed"
    assert session.model_actions_used == 1
    assert session.native_steps_used == 1
    assert feedback["observation"]["step"] == 1


def test_rejected_action_does_not_consume_budget(session):
    session.observe()
    feedback = session.act({"arms": {"robot0": {"delta_pos": [0.5, 0.0, 0.0]}}})
    assert feedback["outcome"] == "rejected"
    assert session.model_actions_used == 0


def test_model_action_budget_auto_finishes(bundle, tmp_path):
    emitter = EventEmitter()
    sink = RecordingSink(tmp_path / "out2")
    emitter.subscribe(sink.on_event)
    s = Session(
        backend=bundle.backend,
        budgets=Budgets(model_actions=2, native_steps=600, wall_seconds=600),
        emitter=emitter,
        sink=sink,
    )
    s.observe()
    for _ in range(2):
        assert s.act({"arms": {"robot0": {}}})["outcome"] == "completed"
    third = s.act({"arms": {"robot0": {}}})
    assert third["outcome"] == "rejected"
    assert third["reason"] == "model_action_budget_exhausted"
    assert s.active is False
    result = _read_result(tmp_path / "out2")
    assert result["stop_reason"] == "model_action_budget_exhausted"
    assert result["budgets"]["model_actions"]["used"] == 2


def test_wall_clock_budget_auto_finishes(bundle, tmp_path):
    emitter = EventEmitter()
    sink = RecordingSink(tmp_path / "out3")
    emitter.subscribe(sink.on_event)
    s = Session(
        backend=bundle.backend,
        budgets=Budgets(model_actions=40, native_steps=600, wall_seconds=0.0),
        emitter=emitter,
        sink=sink,
    )
    s.observe()
    feedback = s.act({"arms": {"robot0": {}}})
    assert feedback["reason"] == "wall_clock_budget_exhausted"
    result = _read_result(tmp_path / "out3")
    assert result["stop_reason"] == "wall_clock_budget_exhausted"


def test_finish_records_result(session, tmp_path):
    session.observe()
    session.act({"arms": {"robot0": {}}})
    session.finish("unit_test_done")
    result = _read_result(tmp_path / "out")
    assert result["stop_reason"] == "finished_by_client"
    assert result["client_reason"] == "unit_test_done"
    assert result["success"] is False  # cube never moved
    assert result["reason"] == "in_progress"
    assert result["artifacts"]  # artifact list present
    st = session.status()
    assert st["active"] is False
    assert st["result"]["stop_reason"] == "finished_by_client"


def test_status_reports_handshake_and_budgets(session):
    st = session.status()
    assert st["handshake"]["protocol_version"] == "pai-control-v1"
    assert st["handshake"]["identity"]["benchmark"] == "mock"
    assert st["budgets"]["model_actions"]["limit"] == 40
    assert st["budgets"]["model_actions"]["used"] == 0
    assert "cube_pos" in st["backend"]


def test_events_are_valid_jsonl(session, tmp_path):
    session.observe()
    session.act({"arms": {"robot0": {}}})
    session.finish()
    events = _read_events(tmp_path / "out")
    types = [e["type"] for e in events]
    assert types[0] == "session_start"
    assert "observation" in types
    assert "act_accepted" in types
    assert types[-1] == "result"
    seqs = [e["seq"] for e in events]
    assert seqs == sorted(seqs) and len(set(seqs)) == len(seqs)


def test_session_forwards_remaining_servo_budget(session, monkeypatch):
    session.observe()
    observed = []

    def bounded(targets, remaining, deadline):
        observed.append((remaining, deadline))
        return session.backend.execute(targets)

    monkeypatch.setattr(session.backend, "execute_bounded", bounded, raising=False)
    for _ in range(2):
        session.act({"arms": {"robot0": {}}})
    assert observed == [(session.budgets.native_steps-i, session.deadline_monotonic) for i in range(2)]
