"""Step 3 e2e_mock tests: --live viewer (HTML/MJPEG/SSE) and HTTP sim bridge."""

from __future__ import annotations

import json
import sys
import urllib.request

import pytest

from driver import llm_agent
from environments.registry import load_episode
from environments.remote_backend import RemoteBackend, SimBridgeServer
from recording.artifacts import RecordingSink
from recording.events import EventEmitter
from recording.frames import frames_to_png
from recording.live_viewer import LiveViewerServer
from session.session import Budgets, Session

pytestmark = pytest.mark.e2e_mock


def test_live_viewer_serves_html_sse_and_mjpeg(tmp_path):
    viewer = LiveViewerServer(port=0)
    url = viewer.start()
    try:
        bundle = load_episode("mock", "mock_pick_place", seed=0)
        emitter = EventEmitter()
        sink = RecordingSink(tmp_path / "live_out")
        emitter.subscribe(sink.on_event)
        emitter.subscribe(viewer.on_event)
        s = Session(
            backend=bundle.backend,
            budgets=Budgets(model_actions=10, native_steps=100, wall_seconds=60.0),
            emitter=emitter,
            sink=sink,
            renderer=frames_to_png,
            on_frames=viewer.on_frames,
        )
        s.observe()
        s.act({"arms": {"robot0": {"delta_pos": [0.01, 0.0, 0.0]}}})

        with urllib.request.urlopen(f"{url}/", timeout=5.0) as r:
            html = r.read().decode("utf-8")
            assert "Physical AI Harness" in html

        with urllib.request.urlopen(f"{url}/health", timeout=5.0) as r:
            health = json.loads(r.read().decode("utf-8"))
            assert health["ok"] is True
            assert "third_person" in health["cameras"]
            assert health["events"] >= 3
            assert "fps" in health and health["frame_seq"] >= 2

        # Direct RGB substep push (real-time video path) bumps frame_seq without PNG decode
        import numpy as np

        viewer.on_rgb_frames(2, {"third_person": np.zeros((120, 160, 3), dtype=np.uint8)})
        with urllib.request.urlopen(f"{url}/health", timeout=5.0) as r:
            health2 = json.loads(r.read().decode("utf-8"))
            assert health2["frame_seq"] > health["frame_seq"]

        with urllib.request.urlopen(f"{url}/events?once=1", timeout=5.0) as r:
            sse = r.read().decode("utf-8")
            assert "session_start" in sse
            assert "act_accepted" in sse

        with urllib.request.urlopen(f"{url}/video/third_person?once=1", timeout=5.0) as r:
            ctype = r.headers.get("Content-Type", "")
            raw = r.read()
            assert "multipart/x-mixed-replace" in ctype
            assert b"\xff\xd8" in raw  # valid JPEG SOI marker

        with urllib.request.urlopen(f"{url}/snapshot/third_person", timeout=5.0) as r:
            assert r.headers.get("Content-Type", "") == "image/jpeg"
            assert r.read().startswith(b"\xff\xd8")

        with urllib.request.urlopen(f"{url}/select?cam=birdview", timeout=5.0) as r:
            assert r.status == 204
        assert viewer.primary_camera() == "birdview"

        s.finish("live_test_ok")
        sink.close()
    finally:
        viewer.stop()


def test_sim_bridge_streams_live_substeps_during_execute(tmp_path):
    import numpy as np

    bundle = load_episode("mock", "mock_pick_place", seed=0)
    orig_exec = bundle.backend.execute
    substep_cb = {"cb": None}

    def _set_cb(cb):
        substep_cb["cb"] = cb

    def _exec_with_substeps(targets):
        if substep_cb["cb"] is not None:
            substep_cb["cb"](1, {"third_person": np.full((32, 32, 3), 120, dtype=np.uint8)})
            substep_cb["cb"](2, {"third_person": np.full((32, 32, 3), 180, dtype=np.uint8)})
        return orig_exec(targets)

    bundle.backend.set_live_frame_callback = _set_cb  # type: ignore[method-assign]
    bundle.backend.execute = _exec_with_substeps  # type: ignore[method-assign]

    bridge = SimBridgeServer(bundle.backend, briefing=bundle.briefing, budgets=bundle.budgets, port=0)
    url = bridge.start()
    viewer = LiveViewerServer(port=0)
    viewer.start()
    try:
        remote = RemoteBackend(url)
        emitter = EventEmitter()
        emitter.subscribe(viewer.on_event)
        s = Session(
            backend=remote,
            budgets=Budgets(model_actions=10, native_steps=100, wall_seconds=60.0),
            emitter=emitter,
            sink=None,
            renderer=frames_to_png,
            on_frames=viewer.on_frames,
            on_live_rgb=viewer.on_rgb_frames,
        )
        s.observe()
        s.act({"arms": {"robot0": {"delta_pos": [0.01, 0.0, 0.0]}}})
        # 1 from observe() + 2 substep frames streamed during execute() + 1 from act()'s _capture()
        import time

        deadline = time.monotonic() + 2.0
        while viewer._frame_seq < 4 and time.monotonic() < deadline:
            time.sleep(0.02)
        assert viewer._frame_seq >= 4, f"expected >=4 live frames, got {viewer._frame_seq}"
        s.finish("bridge_live_ok")
        remote.close()
    finally:
        viewer.stop()
        bridge.stop()


def test_openai_payload_and_key_fallback(monkeypatch):
    from driver.llm_agent import _build_chat_payload

    p_openai = _build_chat_payload("gpt-4.1-mini", "https://api.openai.com/v1", [], [])
    assert "max_completion_tokens" in p_openai and "max_tokens" not in p_openai
    assert p_openai["temperature"] == 0.2

    luna = _build_chat_payload("gpt-6-luna", "https://api.openai.com/v1", [], [], max_tokens=512)
    assert luna["reasoning_effort"] == "none" and "temperature" not in luna
    assert luna["max_completion_tokens"] == 512 and "max_tokens" not in luna

    p_reason = _build_chat_payload("gpt-5.1", "https://api.openai.com/v1", [], [])
    assert "max_completion_tokens" in p_reason and "temperature" not in p_reason


def test_sim_bridge_and_remote_backend_episode(tmp_path, monkeypatch):
    bundle = load_episode("mock", "mock_pick_place", seed=0, depth_images=True)
    received = []

    def bounded(targets, remaining, deadline):
        import time

        received.append((remaining, deadline - time.monotonic()))
        return bundle.backend.execute(targets)

    monkeypatch.setattr(bundle.backend, "execute_bounded", bounded, raising=False)
    bridge = SimBridgeServer(
        bundle.backend,
        briefing=bundle.briefing,
        budgets=bundle.budgets,
        port=0,
    )
    url = bridge.start()
    try:
        remote = RemoteBackend(url)
        emitter = EventEmitter()
        sink = RecordingSink(tmp_path / "remote_out")
        emitter.subscribe(sink.on_event)
        s = Session(
            backend=remote,
            budgets=Budgets(model_actions=10, native_steps=100, wall_seconds=60.0, depth_queries=5),
            emitter=emitter,
            sink=sink,
            renderer=frames_to_png,
            briefing=remote.briefing,
        )
        obs = s.observe()
        assert "third_person" in obs["cameras"]
        assert "third_person_depth" in obs["cameras"]

        depth = s.read_depth("third_person", {"x0": 10, "y0": 10, "x1": 20, "y1": 20})
        assert depth["outcome"] == "completed"
        assert "rel" in depth

        fb = s.act({"arms": {"robot0": {"delta_pos": [0.02, 0.0, 0.0]}}})
        assert fb["outcome"] == "completed"
        assert fb["sim_ms"] >= 0.0
        assert received[0][0] == 100 and 0 < received[0][1] <= 60

        st = s.status()
        assert st["active"] is True
        s.finish("remote_bridge_ok")
        sink.close()

        result = json.loads((tmp_path / "remote_out" / "result.json").read_text(encoding="utf-8"))
        assert result["stop_reason"] == "finished_by_client"
        assert result["telemetry"]["acts"] == 1
    finally:
        bridge.stop()
        bundle.backend.close()


@pytest.mark.asyncio
async def test_live_progress_during_model_wait(tmp_path, unused_tcp_port, monkeypatch):
    out = tmp_path / "streaming"
    url = f"http://127.0.0.1:{unused_tcp_port}"
    args = [sys.executable, "-m", "cli.main", "mcp", "--transport", "stdio", "--env", "mock",
            "--task", "mock_pick_place", "--live", "--live-port", str(unused_tcp_port),
            "--out-dir", str(out)]
    cursor = 0

    async def chat(*args, **kwargs):
        nonlocal cursor
        assert not (out / "result.json").exists()
        with urllib.request.urlopen(f"{url}/health?after={cursor}", timeout=5) as response:
            state = json.load(response)
        assert state["run_name"] == out.name and state["frame_seq"] > 0
        events = state["progress"]
        assert events[0]["seq"] == cursor + 1
        assert events[-1]["type"] == "request_budget"
        if not cursor:
            name, command = "act", {"arms": {"robot0": {"delta_pos": [0.01, 0, 0]}}}
        else:
            assert events[-1]["tokens"] == 123
            assert any(e["type"] == "act_result" for e in events)
            with urllib.request.urlopen(f"{url}/snapshot/third_person", timeout=5) as response:
                assert response.read().startswith(b"\xff\xd8")
            name, command = "finish", {}
        cursor = events[-1]["seq"]
        call = {"id": name, "function": {"name": name, "arguments": json.dumps(command)}}
        return {"usage": {"total_tokens": 123}, "choices": [{"message": {"tool_calls": [call]}}]}

    monkeypatch.setattr(llm_agent, "_chat", chat)
    await llm_agent.run_llm_episode(args, "", "gpt-6-luna", "unused", "move", policy="minimal",
                                    max_turns=2, episode_tokens=250000,
                                    transcript_path=str(out / "transcript.json"))
    rows = [json.loads(line) for line in (out / "progress.jsonl").read_bytes().splitlines()]
    assert rows[-1]["type"] == "complete" and rows[-1]["tokens"] == 246
    assert "unused" not in str(rows) and "base64" not in str(rows)
