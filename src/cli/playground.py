"""Loopback playground. One simulator per preview, one bounded driver per command."""
import json
import os
import re
import secrets
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import yaml

from environments.registry import REPO_ROOT
from recording.progress import recent

HOST = "127.0.0.1"
MODELS = ("gpt-6.1-sol", "gpt-6-luna")


def interpreter(env):
    name = {"libero": "libero", "t701": "mujoco_t701"}[env]
    return str(Path.home() / "miniconda3" / "envs" / name / "bin/python")


def catalog():
    from libero.libero import benchmark

    from environments.libero.backend import load_init_states

    entries = {}
    for name, factory in benchmark.get_benchmark_dict().items():
        if name == "libero_100":  # alias for the union of the long and short suites
            continue
        suite = factory()
        for i, task in enumerate(suite.tasks):
            entries[f"{name}/{i}"] = dict(env="libero", label=task.language,
                                          count=len(load_init_states(suite, i)))
    root = REPO_ROOT / "configs/tasks"
    for path in sorted(root.rglob("*.yaml")):
        data = yaml.safe_load(path.read_text(encoding="utf8"))
        if data.get("env") == "t701":
            key = path.relative_to(root).with_suffix("").as_posix()
            count = next((len(data[k]["layouts"]) for k in ("buttons", "signal", "stack") if k in data), 1)
            entries[key] = dict(env="t701", label=key.removeprefix("t701_").replace("_", " "), count=count)
    return entries


def preview(env, task, seed, index, dest, mode=None):
    from concurrent.futures import ThreadPoolExecutor

    with ThreadPoolExecutor(max_workers=1) as owner:
        _serve_scene(owner, env, task, seed, index, dest, mode)


def _serve_scene(owner, env, task, seed, index, dest, mode):
    from PIL import Image

    from environments.registry import load_episode
    from environments.remote_backend import SimBridgeServer

    bundle = owner.submit(load_episode, env, task, seed=int(seed), init_state_index=int(index),
                          depth_images=False, limit_aware=mode == "tracking",
                          closed_loop=mode == "tracking").result()
    backend = bundle.backend
    bridge = None
    try:
        frames = owner.submit(backend.observe).result().frames
        info = dict(instruction=owner.submit(backend.status).result()["language_instruction"], cameras=[])
        for name, frame in frames.items():
            if name.endswith("_depth"):
                continue
            Image.fromarray(frame).save(Path(dest) / f"{len(info['cameras'])}.png")
            info["cameras"].append(name)
        if mode in ("persistent", "tracking"):
            bridge = SimBridgeServer(backend, port=0, persistent=True, briefing=bundle.briefing,
                                     budgets=bundle.budgets, owner=owner)
            info["endpoint"] = bridge.start()
        tmp = Path(dest) / "scene.tmp"
        tmp.write_text(json.dumps(info), encoding="utf8")
        tmp.replace(Path(dest) / "scene.json")
        if bridge:
            sys.stdin.buffer.read(1)  # Parent closes its pipe on reset or exit.
    finally:
        if bridge:
            bridge.stop()
        owner.submit(backend.close).result()


def layout(entry, data):
    seed, index = data.get("seed"), data.get("index")
    if seed is None:
        seed = secrets.randbelow(2**31)
    if index is None:
        index = secrets.randbelow(entry["count"])
    if type(seed) is not int or not 0 <= seed < 2**31:
        raise ValueError("Invalid seed")
    if type(index) is not int or not 0 <= index < entry["count"]:
        raise ValueError("Invalid layout")
    return seed, index


def drive(scene, model, instruction, out, port):
    if (model not in MODELS or not isinstance(instruction, str)
            or len(instruction) > 1500 or "\0" in instruction):
        raise ValueError("Invalid model or command")
    env = scene["env"]
    cmd = [interpreter(env), "-m", "cli.main", "drive", "--env", env, "--task", scene["task"],
           "--init-state-index", str(scene["index"]), "--seed", str(scene["seed"]),
           "--policy", "principles", "--model", model, "--live", "--live-port", str(port),
           "--max-model-actions", "50" if scene["task"] == "t701_box_on_box" else "40",
           "--max-wall-seconds", "180", "--out-dir", str(out)]
    if instruction:
        cmd.append("--instruction=" + instruction)
    return cmd


def last_blocker(events):
    """Identify rejected motions without interpreting the simulator's task predicate."""
    for e in reversed(events):
        if e["type"] == "act_result":
            break
        if e["type"] != "adaptive_event":
            continue
        detail = e.get("detail", "")
        if "outside local transfer workspace" in detail:
            return detail.partition(" / ")[2] + " The direct transfer is out of range."
        if "No clear route" in detail or "probe_hit_robot_arm" in detail:
            return "No clear approach was verified from the current views."
        if "No feasible grasp" in detail or "No graspable inner wall" in detail:
            return "The selected grasp could not be verified. No pickup was attempted at this contact."
        if "Unresolved grasp" in detail:
            return "The controller could not resolve the requested grasp."
    return ""


class Playground:
    def __init__(self, entries, root, port):
        self.entries, self.root, self.port = entries, root, port
        self.lock = threading.Lock()
        self.proc = None
        self.worker = self.endpoint = None
        self.state = {"phase": "idle"}
        self.folder = None
        self.frames = []
        self.restore()

    def restore(self):
        try:
            state = json.loads((self.root / "latest.json").read_bytes())
            scene = state["scene"]
            if (state["phase"] not in ("ready", "finished", "stopped")
                    or not re.fullmatch("[0-9a-f]{16}", scene["id"])
                    or not re.fullmatch("[0-9a-f]{16}", state.get("run", scene["id"]))
                    or scene["task"] not in self.entries
                    or scene["env"] != self.entries[scene["task"]]["env"]):
                return
            folder = self.root / scene["id"]
            if not (folder / "0.png").is_file():
                return
            self.folder, self.state = folder, state
            self.index_frames()
        except (OSError, TypeError, ValueError, KeyError):
            return

    def index_frames(self):
        self.frames = []
        if "run" not in self.state:
            return
        folder = self.root / self.state["run"] / "episode/observations"
        names = self.state["scene"]["cameras"]
        by_name = {p.name: p for p in folder.glob("step_*.png")}
        for name in sorted(by_name):
            match = re.fullmatch(r"step_(\d+)_" + re.escape(names[0]) + r"\.png", name)
            if match:
                paths = [by_name.get(f"step_{match[1]}_{cam}.png") for cam in names]
                if all(paths):
                    self.frames.append(paths)

    def snapshot(self):
        state = dict(self.state, frames=len(self.frames))
        state["connected"] = self.worker is not None and self.worker.poll() is None
        if "run" in state:
            events = recent(self.root / state["run"] / "episode/progress.jsonl", 0)
            state["events"] = events[-50:]
            state["actions"] = sum(e["type"] == "act_result" for e in events)
            state["blocker"] = last_blocker(events)
        return state

    def _disconnect(self):
        if self.worker:
            self.worker.stdin.close()
            try:
                self.worker.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.worker.kill()
                self.worker.wait()
        self.worker = self.endpoint = None

    def stop(self, shutdown=False):
        with self.lock:
            if self.proc and self.proc.poll() is None:
                os.killpg(self.proc.pid, signal.SIGKILL)
                self.state["phase"] = "stopped"
            if shutdown or self.state["phase"] == "stopped":
                self._disconnect()

    def start(self, data):
        with self.lock:
            if self.proc:
                raise ValueError("Wait for the current process to finish")
            scene = self.state.get("scene")
            job = secrets.token_hex(8)
            folder = self.root / job
            if data.get("action") == "preview":
                key = data.get("task")
                if not isinstance(key, str) or key not in self.entries:
                    raise ValueError("Unknown task")
                entry = self.entries[key]
                seed, index = layout(entry, data)
                tracking = data.get("tracking", False)
                if type(tracking) is not bool or (tracking and entry["env"] != "t701"):
                    raise ValueError("Experimental tracking requires T701")
                scene = dict(task=key, env=entry["env"], index=index, seed=seed, id=job, tracking=tracking)
                cmd = [interpreter(entry["env"]), "-m", "cli.playground", entry["env"],
                       key, str(seed), str(index), str(folder), "tracking" if tracking else "persistent"]
                self._disconnect()
                state = dict(phase="loading", scene=scene)
            elif (data.get("action") == "run" and scene and scene.get("cameras")
                  and data.get("scene") == scene["id"]):
                instruction = data.get("instruction", "")
                if not isinstance(instruction, str):
                    raise ValueError("Invalid command")
                instruction = instruction.strip()
                cmd = drive(scene, data.get("model"), instruction, folder / "episode", self.port)
                if not self.worker or self.worker.poll() is not None:
                    raise ValueError("Scene is offline. Reset the layout before running.")
                if data.get("previous") != self.state.get("run"):
                    raise ValueError("Scene changed. Refresh before sending another command.")
                cmd.extend(["--remote-url", self.endpoint])
                if self.state.get("run") and instruction:
                    previous = self.state["instruction"] or scene["instruction"]
                    cmd.append("--previous-request=" + previous[:1500])
                if not (os.getenv("PAI_LLM_API_KEY") or os.getenv("OPENAI_API_KEY")):
                    raise ValueError("No model key configured on the server")
                state = dict(phase="running", scene=scene, custom=bool(instruction), run=job,
                             model=data["model"], instruction=instruction, previous=self.state.get("run"))
            else:
                raise ValueError("Preview this layout first")
            folder.mkdir(parents=True)
            with (folder / "process.log").open("wb") as log:
                pipe = subprocess.PIPE if state["phase"] == "loading" else subprocess.DEVNULL
                proc = subprocess.Popen(cmd, cwd=REPO_ROOT, start_new_session=True, stdout=log,
                                        stdin=pipe,
                                        stderr=subprocess.STDOUT, env=dict(os.environ,
                                        PAI_LLM_EPISODE_TOKENS="100000", PAI_LLM_IMAGE_WINDOW="1",
                                        PAI_LLM_MAX_TOKENS="4096"))
            self.proc, self.state = proc, state
            self.frames = []
            if state["phase"] == "loading":
                self.folder = folder
            threading.Thread(target=self._finish, args=(proc, folder), daemon=True).start()

    def _finish(self, proc, folder):
        ready = folder / "scene.json"
        if proc.stdin is not None:
            deadline = time.monotonic() + 120
            while proc.poll() is None and not ready.exists() and time.monotonic() < deadline:
                time.sleep(.05)
        else:
            proc.wait()
        with self.lock:
            try:
                if self.state["phase"] == "stopped":
                    return
                if self.state["phase"] == "loading":
                    if proc.poll() is not None or not ready.exists():
                        raise ValueError
                    info = json.loads(ready.read_bytes())
                    self.endpoint = info.pop("endpoint")
                    ready.write_text(json.dumps(info), encoding="utf8")
                    self.worker = proc
                    self.state["scene"].update(info)
                    self.state["phase"] = "ready"
                else:
                    metrics = json.loads((folder / "episode/driver_metrics.json").read_bytes())
                    result = json.loads((folder / "episode/result.json").read_bytes())
                    from environments.remote_backend import RemoteBackend

                    remote = RemoteBackend(self.endpoint, timeout=5)
                    if remote.ended() or remote.native_step_remaining() == 0:
                        self._disconnect()
                    self.state.update(phase="finished", result={
                        "native": result["success"],
                        "stop": metrics.get("driver_stop_reason") or result.get("stop_reason"),
                        "actions": result.get("budgets", {}).get("model_actions", {}).get("used"),
                        "tokens": metrics["total_tokens"],
                    })
            except (OSError, ValueError, KeyError, RuntimeError):
                self._disconnect()
                self.state.update(phase="error", error=f"Check outputs/playground/{folder.name}/process.log")
            finally:
                self.proc = None
                if proc.stdin is not None and self.worker is not proc:
                    proc.stdin.close()
                    if proc.poll() is None:
                        proc.kill()
                    proc.wait()
                self.index_frames()
                if self.state["phase"] != "error" and self.state["scene"].get("cameras"):
                    temp = folder / "latest.tmp"
                    temp.write_text(json.dumps(self.state), encoding="utf8")
                    temp.replace(self.root / "latest.json")


def handler(app, port):
    host = f"{HOST}:{port}"

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def reply(self, data, mime="application/json", status=200):
            raw = data if isinstance(data, bytes) else json.dumps(data).encode()
            self.send_response(status)
            self.send_header("Content-Type", mime)
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            if self.headers.get("Host") != host:
                return self.send_error(403)
            if self.path == "/":
                from cli.playground_ui import HTML
                return self.reply(HTML.encode(), "text/html; charset=utf-8")
            if self.path == "/tasks":
                return self.reply(app.entries)
            image = None
            with app.lock:
                if self.path == "/state":
                    state = app.snapshot()
                scene = app.state.get("scene", {})
                for i in range(len(scene.get("cameras", []))):
                    if self.path == f"/scene/{scene['id']}/{i}":
                        image = app.folder / f"{i}.png"
                frame = re.fullmatch(r"/frame/([a-f0-9]{16})/(\d{1,5})/(\d{1,2})", self.path)
                if frame and frame[1] == app.state.get("run"):
                    try:
                        image = app.frames[int(frame[2])][int(frame[3])]
                    except IndexError:
                        pass
            if self.path == "/state":
                return self.reply(state)
            if image and image.is_file():
                return self.reply(image.read_bytes(), "image/png")
            self.send_error(404)

        def do_POST(self):
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 8192:
                    raise ValueError("Invalid request length")
                # Consume the bounded body before closing so Windows delivers the 403.
                self.connection.settimeout(5)
                body = self.rfile.read(size)
                if (self.headers.get("Host") != host or self.headers.get("Origin") != "http://" + host
                        or self.headers.get("Content-Type") != "application/json"):
                    return self.send_error(403)
                data = json.loads(body)
                if not isinstance(data, dict):
                    raise ValueError("Expected an object")
                if self.path == "/stop":
                    app.stop()
                elif self.path == "/start":
                    app.start(data)
                else:
                    return self.send_error(404)
                self.reply({"ok": True})
            except (ValueError, OSError) as exc:
                self.reply({"error": str(exc)}, status=400)

    return Handler


def serve(args):
    if not 1024 <= args.port < 65535:
        raise SystemExit("Choose a port from 1024 through 65534")
    if sys.platform == "win32":
        wsl = ["wsl", "-d", "Ubuntu", "--"]
        home = subprocess.check_output([*wsl, "printenv", "HOME"], text=True).strip()
        return subprocess.call([*wsl, "env", "PYTHONPATH=src", home + "/miniconda3/envs/libero/bin/python",
                                "-m", "cli.main", "serve", "--port", str(args.port)], cwd=REPO_ROOT)
    os.environ.update(PYTHONPATH=str(REPO_ROOT / "src"), MUJOCO_GL="egl")
    os.environ.setdefault("LIBERO_CONFIG_PATH", str(Path.home() / ".libero"))
    app = Playground(catalog(), REPO_ROOT / "outputs/playground", args.port + 1)
    with ThreadingHTTPServer((HOST, args.port), handler(app, args.port)) as server:
        print(f"Playground http://{HOST}:{args.port}/", flush=True)
        try:
            server.serve_forever()
        finally:
            app.stop(shutdown=True)
    return 0


if __name__ == "__main__":
    preview(*sys.argv[1:])
