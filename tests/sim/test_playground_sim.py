"""Exercise the WSL simulator and viewer with a loopback-only model stub."""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.request import urlopen

import numpy as np
import pytest

from cli.playground import HOST, Playground
from environments.remote_backend import RemoteBackend
from recording.events import EventEmitter
from session.session import Budgets, Session

pytestmark = pytest.mark.sim


@pytest.mark.parametrize("env,key", [("t701", "t701_box_on_box"), ("libero", "libero_90/13")])
def test_playground_custom_command(tmp_path, monkeypatch, env, key):
    received = []
    views = []

    class Stub(BaseHTTPRequestHandler):
        def do_POST(self):
            received.append(self.rfile.read(int(self.headers["Content-Length"])))
            with urlopen(f"http://{HOST}:{app.port}/health", timeout=5) as response:
                views.append(json.load(response))
            call = dict(id="f", type="function", function=dict(name="finish", arguments="{}"))
            body = json.dumps(dict(choices=[dict(message=dict(role="assistant", tool_calls=[call]))],
                                   usage=dict(prompt_tokens=100, completion_tokens=10))).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(body)

    def wait():
        deadline = time.monotonic() + 90
        while app.proc and time.monotonic() < deadline:
            time.sleep(.2)
        assert not app.proc and app.state["phase"] != "error", app.state

    with ThreadingHTTPServer((HOST, 0), Stub) as stub:
        monkeypatch.setenv("PAI_LLM_BASE_URL", f"http://{HOST}:{stub.server_port}")
        monkeypatch.setenv("PAI_LLM_API_KEY", "local-test")
        threading.Thread(target=stub.serve_forever, daemon=True).start()
        app = Playground({key: dict(env=env, count=8)}, tmp_path, 18782 if env == "t701" else 18783)
        try:
            app.start(dict(action="preview", task=key, seed=4, index=2, tracking=env == "t701"))
            wait()
            assert app.state["phase"] == "ready" and (app.folder / "0.png").exists()
            assert not received
            app.start(dict(action="run", scene=app.state["scene"]["id"], model="gpt-6-luna",
                           instruction="Finish without movement"))
            wait()
            assert app.state["phase"] == "finished" and app.state["custom"]
            assert b"Finish without movement" in received[0]
            messages = json.loads(received[0])["messages"]
            assert "Finish without movement" not in messages[0]["content"]
            assert messages[1] == {"role": "user", "content": "Finish without movement"}
            assert views[0]["cameras"] and app.state["result"]["tokens"] == 110
            restored = Playground(app.entries, tmp_path, app.port)
            assert restored.snapshot()["frames"] >= 1
            assert restored.snapshot()["events"][-1]["type"] == "complete"
            assert restored.state["custom"] and restored.state["instruction"] == "Finish without movement"
            assert not restored.snapshot()["connected"]
            assert app.snapshot()["connected"] and app.endpoint not in json.dumps(app.snapshot())
            endpoint = app.endpoint
            client = RemoteBackend(endpoint)
            assert ("joint_tracking" in client.identity) == (env == "t701")
            session = Session(client, Budgets(40, 2000, 180, 24), EventEmitter())
            session.observe()
            arm = next(iter(session.last_observation.proprio["arms"]))

            def position(obs):
                return np.array(obs.proprio["arms"][arm]["ee_pos"])

            before = position(session.last_observation)
            commands = {name: {} for name in session.last_observation.proprio["arms"]}
            commands[arm] = {"delta_pos": [.02, 0, 0]}
            response = session.act({"arms": commands})
            assert response["outcome"] != "rejected", response
            moved = position(session.last_observation)
            assert np.linalg.norm(moved-before) > .0001
            client.close()
            app.start(dict(action="run", scene=app.state["scene"]["id"], model="gpt-6-luna",
                           instruction="Check the new pose", previous=app.state["run"]))
            wait()
            assert b"Check the new pose" in received[-1]
            assert b"Finish without movement" in received[-1]
            messages = json.loads(received[-1])["messages"]
            assert messages[1]["role"] == "user"
            assert json.loads(messages[1]["content"]) == {
                "prior_request_for_reference_only": "Finish without movement",
                "current_request": "Check the new pose",
            }
            assert app.endpoint == endpoint
            np.testing.assert_allclose(position(RemoteBackend(endpoint).observe()), moved, atol=1e-6)
            app.start(dict(action="preview", task=key, seed=4, index=2))
            wait()
            assert app.endpoint != endpoint
            np.testing.assert_allclose(position(RemoteBackend(app.endpoint).observe()), before, atol=1e-6)
        finally:
            app.stop(shutdown=True)
            stub.shutdown()
