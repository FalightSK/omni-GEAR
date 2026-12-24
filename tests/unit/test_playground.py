import json
import threading
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer

import pytest

from cli.playground import HOST, Playground, drive, handler, last_blocker, layout

pytestmark = pytest.mark.unit


def test_archived_scene_cannot_silently_restart_or_accept_stale_command(tmp_path):
    from types import SimpleNamespace

    app = Playground({}, tmp_path, 8781)
    scene = dict(id="old", task="t701_sort_pads", env="t701", cameras=["top"], seed=4, index=0)
    app.state = dict(phase="finished", scene=scene, run="last")
    request = dict(action="run", scene="old", model="gpt-6-luna")
    with pytest.raises(ValueError, match="offline"):
        app.start(request)
    app.worker = SimpleNamespace(poll=lambda: None)
    with pytest.raises(ValueError, match="changed"):
        app.start(request)
    assert not list(tmp_path.iterdir())


def test_tracking_preview_rejects_incompatible_controller_before_launch(tmp_path):
    app = Playground({"one": dict(env="libero", count=2)}, tmp_path, 8781)
    with pytest.raises(ValueError, match="T701"):
        app.start(dict(action="preview", task="one", tracking=True))
    assert app.proc is None and not list(tmp_path.iterdir())


def test_last_blocker_survives_inspection_but_not_new_motion():
    events = [dict(type="adaptive_event", detail="manipulate / destination outside local transfer workspace"),
              dict(type="adaptive_event", detail="track_patches / updated"), dict(type="complete")]
    assert "out of range" in last_blocker(events)
    assert not last_blocker(events + [dict(type="act_result")])


def test_recording_only_exposes_complete_observations_for_current_run(tmp_path):
    scene, run = "a"*16, "b"*16
    entries = {"demo": {"env": "t701", "count": 1}}
    (tmp_path / scene).mkdir()
    (tmp_path / scene / "0.png").write_bytes(b"preview")
    folder = tmp_path / run / "episode/observations"
    folder.mkdir(parents=True)
    for step, cam in [(0, "front"), (0, "top"), (2, "front"), (4, "front"), (4, "top")]:
        (folder / f"step_{step:06d}_{cam}.png").write_bytes(f"{cam}{step}".encode())
    (folder.parent / "progress.jsonl").write_text('{"type":"act_result","seq":1}\n')
    state = dict(phase="finished", run=run, custom=True, scene=dict(
        id=scene, task="demo", env="t701", cameras=["front", "top"]))
    (tmp_path / "latest.json").write_text(json.dumps(state))
    app = Playground(entries, tmp_path, 8781)
    assert app.snapshot()["actions"] == 1 and app.snapshot()["frames"] == 2
    with ThreadingHTTPServer((HOST, 0), None) as server:
        server.RequestHandlerClass = handler(app, server.server_port)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            for path, expected in [(f"{run}/1/1", 200), (f"{run}/2/0", 404),
                                   (f"{run}/0/2", 404), (f"{scene}/0/0", 404)]:
                client = HTTPConnection(HOST, server.server_port, timeout=3)
                client.request("GET", "/frame/" + path)
                response = client.getresponse()
                assert response.status == expected
                if expected == 200:
                    assert response.read() == b"top4"
                client.close()
        finally:
            server.shutdown()


def test_layout_and_instruction_are_bounded():
    entry = {"count": 3}
    assert layout(entry, {"seed": 0, "index": 2}) == (0, 2)
    assert layout(entry, {})[1] in range(3)
    for bad in ({"seed": -1}, {"index": 3}, {"index": True}, {"seed": 2**31}):
        with pytest.raises(ValueError):
            layout(entry, bad)
    scene = dict(task="libero_goal/8", env="libero", seed=3, index=4)
    args = drive(scene, "gpt-6.1-sol", "--model bad", "out", 8781)
    assert args[-1] == "--instruction=--model bad"
    assert "--depth-images" not in args and args[args.index("--init-state-index")+1] == "4"
    with pytest.raises(ValueError):
        drive(scene, "unlisted", "", "out", 8781)


def test_playground_rejects_external_and_unpreviewed_runs(tmp_path):
    app = Playground({}, tmp_path, 8781)
    with ThreadingHTTPServer((HOST, 0), None) as server:
        port = server.server_port
        server.RequestHandlerClass = handler(app, port)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            origin = f"http://{HOST}:{port}"
            for source, data, expected in [
                ("http://other", {"action": "run"}, 403),
                (origin, {"action": "preview", "task": "../bad"}, 400),
                (origin, {"action": "run", "scene": "stale"}, 400),
            ]:
                client = HTTPConnection(HOST, port, timeout=3)
                client.request("POST", "/start", json.dumps(data),
                               {"Content-Type": "application/json", "Origin": source})
                assert client.getresponse().status == expected
                client.close()
            assert app.state["phase"] == "idle" and not list(tmp_path.iterdir())
        finally:
            server.shutdown()
